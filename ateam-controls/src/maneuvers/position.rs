use crate::controller::context::ControlContext;
use crate::controller::{WheelSetpoints, tracking};
use crate::trajectory::TrackedTrajectory;
use crate::trajectory::position::{
    BangBangTraj3D, DEFAULT_XY_TRAJ_SYNC_ANGLE_PRECISION, TrajectoryParams,
};
use crate::{ControlsError, Vector3f};
use core::f32::consts::PI;
use libm::{fabsf, hypotf, remainderf};

/// Maximum centripetal acceleration (m/s^2) for position moves: the angular
/// trajectory's velocity limit is min(MAX_CENTRIPETAL_ACC / |v_xy|, max angular
/// velocity), with v_xy the trajectory's linear velocity, re-evaluated every tick.
pub const MAX_CENTRIPETAL_ACC: f32 = 2.94;
/// Heading target smoothing: low-pass time constant of the heading target (s), and the
/// per-tick target change above which the target is applied without filtering (rad).
pub const HEADING_TARGET_TAU_S: f32 = 0.1;
pub const HEADING_TARGET_JUMP_RAD: f32 = 0.05;

/// Position maneuver parameters.
#[derive(Clone, Copy, Debug)]
pub struct PositionParams {
    /// Centripetal acceleration limit (m/s^2).
    pub max_centripetal_acc: f32,
    /// Bang-bang trajectory X/Y time sync angle precision (rad).
    pub xy_sync_angle_precision: f32,
    /// Heading target low-pass time constant (s).
    pub heading_target_tau_s: f32,
    /// Heading target change per tick that bypasses the filter (rad).
    pub heading_target_jump_rad: f32,
}

impl Default for PositionParams {
    fn default() -> Self {
        Self {
            max_centripetal_acc: MAX_CENTRIPETAL_ACC,
            xy_sync_angle_precision: DEFAULT_XY_TRAJ_SYNC_ANGLE_PRECISION,
            heading_target_tau_s: HEADING_TARGET_TAU_S,
            heading_target_jump_rad: HEADING_TARGET_JUMP_RAD,
        }
    }
}

/// Orientation-target PT1 (K = 1, time constant `tau_s`, Tustin). The target is taken
/// as the multi-turn angle nearest the estimated heading. When it moves by more than
/// `jump_rad` from the previous tick's target the filter is set to it, otherwise the
/// change is low-passed.
struct OrientTargetLag {
    out: f32,
    last_in: f32,
    last_target: f32,
    /// Continuous (multi-turn) estimated heading.
    heading: f32,
}

impl OrientTargetLag {
    fn new(target: f32, heading: f32) -> Self {
        let target = heading + remainderf(target - heading, 2.0 * PI);
        Self {
            out: target,
            last_in: target,
            last_target: target,
            heading,
        }
    }

    /// Filter `target` (any angle) given the estimated `heading`; the output is
    /// multi-turn.
    fn process(&mut self, target: f32, heading: f32, dt: f32, tau_s: f32, jump_rad: f32) -> f32 {
        self.heading += remainderf(heading - self.heading, 2.0 * PI);
        let target = self.heading + remainderf(target - self.heading, 2.0 * PI);
        if fabsf(target - self.last_target) > jump_rad {
            self.out = target;
            self.last_in = target;
        } else {
            let a = (2.0 * tau_s - dt) / (2.0 * tau_s + dt);
            let b = dt / (2.0 * tau_s + dt);
            self.out = b * (target + self.last_in) + a * self.out;
            self.last_in = target;
        }
        self.last_target = target;
        self.out
    }
}

/// Angular velocity limit for a linear speed `v_xy`: centripetal acceleration
/// v_xy * w stays within `max_centripetal_acc`.
fn angular_vel_limit(v_xy: f32, max_vel_angular: f32, max_centripetal_acc: f32) -> f32 {
    (max_centripetal_acc / v_xy).min(max_vel_angular)
}

/// Moves to a field pose along a bang-bang trajectory, replanned every tick toward the
/// (heading-filtered) target.
pub struct PositionManeuver {
    orient_lag: Option<OrientTargetLag>,
}

impl PositionManeuver {
    pub fn new() -> Self {
        Self { orient_lag: None }
    }

    /// `target`: field pose [x, y, theta] (m, rad). The trajectory limits are `limits`,
    /// with the linear speed under the hard limit, the angular velocity under the
    /// centripetal limit and the X/Y sync precision from `ctx.params.position`.
    /// `replan`: the command changed since the last tick.
    pub fn update(
        &mut self,
        ctx: &mut ControlContext,
        replan: bool,
        target: Vector3f,
        limits: TrajectoryParams,
    ) -> Result<WheelSetpoints, ControlsError> {
        let traj_params = TrajectoryParams {
            max_vel_linear: tracking::cap_linear_speed(ctx, limits.max_vel_linear),
            xy_sync_angle_precision: ctx.params.position.xy_sync_angle_precision,
            ..limits
        };
        let max_centripetal_acc = ctx.params.position.max_centripetal_acc;
        let dt = ctx.dt;
        let heading = ctx.estimate.state.z;
        let theta = match self.orient_lag.as_mut() {
            Some(lag) => lag.process(
                target.z,
                heading,
                dt,
                ctx.params.position.heading_target_tau_s,
                ctx.params.position.heading_target_jump_rad,
            ),
            None => {
                let lag = OrientTargetLag::new(target.z, heading);
                let theta = lag.out;
                self.orient_lag = Some(lag);
                theta
            }
        };
        let target_pos = Vector3f::new(target.x, target.y, theta);

        // Trajectory replanned every tick from its own state toward the (filtered)
        // target, with the angular velocity limit lowered for the centripetal
        // acceleration at the current linear trajectory velocity.
        if !ctx.tracking.open_loop
            && let Some(TrackedTrajectory::BangBang(t)) = ctx.tracking.trajectory.as_mut()
        {
            let mut params = traj_params;
            params.max_vel_angular = angular_vel_limit(
                hypotf(t.state[3], t.state[4]),
                traj_params.max_vel_angular,
                max_centripetal_acc,
            );
            *t = BangBangTraj3D::from_target_pos(t.state, target_pos, params)?;
        }

        let setpoints = tracking::track(ctx, replan, traj_params.max_accel_angular, |seed| {
            let mut params = traj_params;
            params.max_vel_angular = angular_vel_limit(
                hypotf(seed[3], seed[4]),
                traj_params.max_vel_angular,
                max_centripetal_acc,
            );
            let traj = BangBangTraj3D::from_target_pos(seed, target_pos, params)?;
            Ok(TrackedTrajectory::BangBang(traj))
        })?;
        Ok(tracking::wheel_setpoints(ctx, setpoints))
    }
}

impl Default for PositionManeuver {
    fn default() -> Self {
        Self::new()
    }
}
