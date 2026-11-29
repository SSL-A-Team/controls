//! Per-maneuver calculations: trajectory planners, limit defaults and the
//! heading-target lag. The caller owns the maneuver state and decides when to
//! plan.

use super::command::{
    AccelerationCommand, HeadingLineCommand, HeadingPivotCommand, LineSpec, ManeuverCommand,
    PivotLimits, PointLineCommand, PointPivotCommand, PositionCommand, VelocityCommand,
};
use super::output_stage::feasible_linear_accel_for_move;
use super::params::{FEASIBLE_ACCEL_MARGIN, MIN_PLANNED_ACCEL_LINEAR};
use crate::accel_trajectory::{AccelFrame, AccelTrajectory};
use crate::bangbang_trajectory::{BangBangTraj3D, TrajectoryParams};
use crate::linear_trajectory::{LinearParams, LinearTrajectory};
use crate::pivot_trajectory::{PivotParams, PivotTrajectory};
use crate::robot_model::RobotModel;
use crate::trajectory::TrackedTrajectory;
use crate::{ControlsError, Vector2f, Vector4f, Vector6f};
use core::f32::consts::PI;
use libm::{fabsf, remainderf};

/// Use `value` unless it is zero, then `default`.
pub fn or_default(value: f32, default: f32) -> f32 {
    if value != 0.0 { value } else { default }
}

/// Whether the maneuver for `cmd` can only run with active vision. While vision
/// is inactive and such a maneuver is commanded, it is held and the wheels
/// braked.
pub fn requires_vision(cmd: &ManeuverCommand) -> bool {
    matches!(
        cmd,
        ManeuverCommand::GlobalPosition(_)
            | ManeuverCommand::HeadingLine(_)
            | ManeuverCommand::PointLine(_)
    )
}

/// How a maneuver drives its trajectory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrackingMode {
    /// Position feedback + feed-forward on the trajectory.
    ClosedLoop,
    /// The trajectory's velocity and acceleration only.
    OpenLoop,
    /// Velocity ramp, open loop plus angular rate feedback.
    Velocity,
}

/// Tracking mode of the maneuver for `cmd` (`None` for `Off` / `EStopBrake`).
pub fn tracking_mode(cmd: &ManeuverCommand) -> Option<TrackingMode> {
    use ManeuverCommand as M;
    match cmd {
        M::Off | M::EStopBrake => None,
        M::GlobalVelocity(_) | M::LocalVelocity(_) => Some(TrackingMode::Velocity),
        M::GlobalAccelerationOpenLoop(_) | M::LocalAccelerationOpenLoop(_) => {
            Some(TrackingMode::OpenLoop)
        }
        M::GlobalPosition(_)
        | M::GlobalAcceleration(_)
        | M::LocalAcceleration(_)
        | M::HeadingPivot(_)
        | M::PointPivot(_)
        | M::HeadingLine(_)
        | M::PointLine(_) => Some(TrackingMode::ClosedLoop),
    }
}

/// Build [`PivotParams`] from a pivot command's limits, falling back to the
/// per-field defaults when a limit is left at zero.
pub fn build_pivot_params(l: &PivotLimits) -> PivotParams {
    let d = PivotParams::default();
    PivotParams {
        max_vel_angular: or_default(l.max_vel_angular, d.max_vel_angular),
        max_accel_angular: or_default(l.max_accel_angular, d.max_accel_angular),
        orbit_radius: or_default(l.orbit_radius, d.orbit_radius),
        inset_angle: l.inset_angle,
        compute_inset_angle: l.compute_inset_angle,
        direction: l.direction,
    }
}

/// Build [`LinearParams`] from a line command's limits, falling back to the
/// per-field defaults when a limit is left at zero.
pub fn build_linear_params(l: &LineSpec) -> LinearParams {
    let d = LinearParams::default();
    LinearParams {
        max_vel_colinear: or_default(l.max_vel_colinear, d.max_vel_colinear),
        max_vel_perp: or_default(l.max_vel_perp, d.max_vel_perp),
        max_vel_angular: or_default(l.max_vel_angular, d.max_vel_angular),
        max_accel_colinear: or_default(l.max_accel_colinear, d.max_accel_colinear),
        max_accel_perp: or_default(l.max_accel_perp, d.max_accel_perp),
        max_accel_angular: or_default(l.max_accel_angular, d.max_accel_angular),
        colinear_start_thresh_linear: or_default(
            l.colinear_start_thresh,
            d.colinear_start_thresh_linear,
        ),
    }
}

/// Orientation-target PT1: target changes below `JUMP_RAD` are low-passed with time
/// constant `T_S`, larger ones pass through. Without it, every small change of a
/// streamed heading target replans a fresh angular bang-bang at full acceleration.
#[derive(Clone, Copy, Debug)]
pub struct OrientTargetLag {
    out: f32,
    last_in: f32,
    last_target: f32,
}

impl OrientTargetLag {
    const T_S: f32 = 0.1;
    const JUMP_RAD: f32 = 0.05;
    /// Settled within this the output snaps to the target, so replanning stops.
    const SNAP_RAD: f32 = 1e-4;

    pub fn new(target: f32) -> Self {
        Self { out: target, last_in: target, last_target: target }
    }

    /// Filter `target` (any angle); the output is continuous (multi-turn).
    pub fn process(&mut self, target: f32, dt: f32) -> f32 {
        let target = self.last_target + remainderf(target - self.last_target, 2.0 * PI);
        if fabsf(target - self.last_target) > Self::JUMP_RAD {
            self.out = target;
            self.last_in = target;
        } else {
            // Tustin PT1 (K = 1).
            let a = (2.0 * Self::T_S - dt) / (2.0 * Self::T_S + dt);
            let b = dt / (2.0 * Self::T_S + dt);
            self.out = b * (target + self.last_in) + a * self.out;
            self.last_in = target;
            if fabsf(target - self.out) < Self::SNAP_RAD {
                self.out = target;
            }
        }
        self.last_target = target;
        self.out
    }
}

/// Position command with its heading replaced by the filtered heading
/// (`OrientTargetLag` output), wrapped to [-pi, pi].
pub fn filtered_position_command(c: &PositionCommand, theta_filtered: f32) -> PositionCommand {
    let mut c_filt = *c;
    c_filt.theta = remainderf(theta_filtered, 2.0 * PI);
    c_filt
}

/// Bang-bang limits for a position command: the command's limits (zero
/// selects the default), with the linear acceleration capped at what the
/// motors can deliver along the move (`FEASIBLE_ACCEL_MARGIN` of the feasible
/// acceleration over the headings passed, at least `MIN_PLANNED_ACCEL_LINEAR`).
/// Keeps the trajectory trackable instead of running away and being chased by
/// the position feedback (overspeed), while forward moves keep full capability.
///
/// `state` is the global estimate, `current_limits` the per-wheel feed-forward
/// current limits.
pub fn position_traj_params(
    c: &PositionCommand,
    model: &RobotModel,
    current_limits: &Vector4f,
    state: &Vector6f,
) -> TrajectoryParams {
    let d = TrajectoryParams::default();
    let mut traj_params = TrajectoryParams {
        max_vel_linear: or_default(c.max_vel_linear, d.max_vel_linear),
        max_vel_angular: or_default(c.max_vel_angular, d.max_vel_angular),
        max_accel_linear: or_default(c.max_accel_linear, d.max_accel_linear),
        max_accel_angular: or_default(c.max_accel_angular, d.max_accel_angular),
    };
    let target_pos = c.pos();
    let delta_xy = Vector2f::new(target_pos.x - state[0], target_pos.y - state[1]);
    if delta_xy.norm() > 0.005 {
        let feasible =
            feasible_linear_accel_for_move(model, current_limits, delta_xy, state[2], target_pos.z);
        let limit = (FEASIBLE_ACCEL_MARGIN * feasible).max(MIN_PLANNED_ACCEL_LINEAR);
        traj_params.max_accel_linear = traj_params.max_accel_linear.min(limit);
    }
    traj_params
}

/// Bang-bang trajectory from `seed` to the command's pose.
pub fn plan_position(
    seed: Vector6f,
    c: &PositionCommand,
    params: TrajectoryParams,
) -> Result<TrackedTrajectory, ControlsError> {
    Ok(TrackedTrajectory::BangBang(BangBangTraj3D::from_target_pos(seed, c.pos(), params)?))
}

/// Ramp limits for a velocity command: [max_vel_linear, max_vel_angular,
/// max_accel_linear, max_accel_angular], zero selecting the default.
pub fn velocity_limits(c: &VelocityCommand) -> [f32; 4] {
    let p = TrajectoryParams::default();
    [
        p.max_vel_linear,
        p.max_vel_angular,
        or_default(c.max_accel_linear, p.max_accel_linear),
        or_default(c.max_accel_angular, p.max_accel_angular),
    ]
}

/// Constant-acceleration trajectory from `seed`.
pub fn plan_acceleration(seed: Vector6f, c: &AccelerationCommand, frame: AccelFrame) -> TrackedTrajectory {
    TrackedTrajectory::Accel(AccelTrajectory::new(seed, c.accel(), frame))
}

pub fn plan_heading_pivot(seed: Vector6f, c: &HeadingPivotCommand) -> Result<TrackedTrajectory, ControlsError> {
    let params = build_pivot_params(&c.limits);
    Ok(TrackedTrajectory::Pivot(PivotTrajectory::from_target_heading(seed, c.theta, params)?))
}

pub fn plan_point_pivot(seed: Vector6f, c: &PointPivotCommand) -> Result<TrackedTrajectory, ControlsError> {
    let params = build_pivot_params(&c.limits);
    Ok(TrackedTrajectory::Pivot(PivotTrajectory::from_target_point(
        seed, c.target_x, c.target_y, params,
    )?))
}

pub fn plan_heading_line(seed: Vector6f, c: &HeadingLineCommand) -> Result<TrackedTrajectory, ControlsError> {
    let l = &c.line;
    Ok(TrackedTrajectory::Linear(LinearTrajectory::from_line(
        seed,
        c.theta,
        Vector2f::new(l.start_x, l.start_y),
        Vector2f::new(l.dir_x, l.dir_y),
        l.line_velocity,
        build_linear_params(l),
    )?))
}

pub fn plan_point_line(seed: Vector6f, c: &PointLineCommand) -> Result<TrackedTrajectory, ControlsError> {
    let l = &c.line;
    Ok(TrackedTrajectory::Linear(LinearTrajectory::from_point(
        seed,
        c.target_x,
        c.target_y,
        Vector2f::new(l.start_x, l.start_y),
        Vector2f::new(l.dir_x, l.dir_y),
        l.line_velocity,
        build_linear_params(l),
    )?))
}

/// The commanded acceleration of the acceleration maneuvers, in their frame.
pub fn acceleration_frame(cmd: &ManeuverCommand) -> Option<(AccelerationCommand, AccelFrame)> {
    match cmd {
        ManeuverCommand::GlobalAcceleration(c) => Some((*c, AccelFrame::Global)),
        ManeuverCommand::LocalAcceleration(c) => Some((*c, AccelFrame::Local)),
        ManeuverCommand::GlobalAccelerationOpenLoop(c) => Some((*c, AccelFrame::Global)),
        ManeuverCommand::LocalAccelerationOpenLoop(c) => Some((*c, AccelFrame::Body)),
        _ => None,
    }
}

/// Velocity target of the velocity maneuvers, in their frame.
pub fn velocity_frame(cmd: &ManeuverCommand) -> Option<(VelocityCommand, crate::velocity_ramp::VelocityFrame)> {
    use crate::velocity_ramp::VelocityFrame;
    match cmd {
        ManeuverCommand::GlobalVelocity(c) => Some((*c, VelocityFrame::Global)),
        ManeuverCommand::LocalVelocity(c) => Some((*c, VelocityFrame::Local)),
        _ => None,
    }
}
