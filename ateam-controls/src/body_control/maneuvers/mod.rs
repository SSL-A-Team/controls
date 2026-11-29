//! Maneuvers: turn a [`ManeuverCommand`] into body setpoints using the
//! trajectory tracking helpers of [`ControlContext`].

mod acceleration;
mod line;
mod pivot;
mod position;
mod velocity;

use super::command::{LineSpec, ManeuverCommand, PivotLimits};
use super::context::{ControlContext, ManeuverSetpoints};
use crate::linear_trajectory::LinearParams;
use crate::pivot_trajectory::PivotParams;
use crate::ControlsError;
use core::mem::{discriminant, Discriminant};

pub use acceleration::{
    GlobalAccelerationManeuver, GlobalAccelerationOpenLoopManeuver, LocalAccelerationManeuver,
    LocalAccelerationOpenLoopManeuver,
};
pub use line::{HeadingLineManeuver, PointLineManeuver};
pub use pivot::{HeadingPivotManeuver, PointPivotManeuver};
pub use position::GlobalPositionManeuver;
pub use velocity::{GlobalVelocityManeuver, LocalVelocityManeuver};

/// Use `value` unless it is zero, then `default`.
fn or_default(value: f32, default: f32) -> f32 {
    if value != 0.0 { value } else { default }
}

/// Build [`PivotParams`] from a pivot command's limits, falling back to the
/// per-field defaults when a limit is left at zero.
pub(crate) fn build_pivot_params(l: &PivotLimits) -> PivotParams {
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
pub(crate) fn build_linear_params(l: &LineSpec) -> LinearParams {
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

pub trait MotionManeuver {
    /// Maneuver can only run with active vision. While vision is inactive and
    /// this maneuver is commanded, the body controller holds it and active-brakes.
    const REQUIRES_VISION: bool = false;

    fn update(
        &mut self,
        cmd: ManeuverCommand,
        ctx: &mut ControlContext,
    ) -> Result<ManeuverSetpoints, ControlsError>;

    fn reset(&mut self) {}
}

/// Whether the maneuver for `cmd` requires active vision (`REQUIRES_VISION`).
/// Decided from the command so it holds even before the maneuver is constructed.
pub fn requires_vision(cmd: &ManeuverCommand) -> bool {
    match cmd {
        ManeuverCommand::Off | ManeuverCommand::EStopBrake => false,
        ManeuverCommand::GlobalPosition(_) => GlobalPositionManeuver::REQUIRES_VISION,
        ManeuverCommand::GlobalVelocity(_) => GlobalVelocityManeuver::REQUIRES_VISION,
        ManeuverCommand::LocalVelocity(_) => LocalVelocityManeuver::REQUIRES_VISION,
        ManeuverCommand::GlobalAcceleration(_) => GlobalAccelerationManeuver::REQUIRES_VISION,
        ManeuverCommand::LocalAcceleration(_) => LocalAccelerationManeuver::REQUIRES_VISION,
        ManeuverCommand::GlobalAccelerationOpenLoop(_) => {
            GlobalAccelerationOpenLoopManeuver::REQUIRES_VISION
        }
        ManeuverCommand::LocalAccelerationOpenLoop(_) => {
            LocalAccelerationOpenLoopManeuver::REQUIRES_VISION
        }
        ManeuverCommand::HeadingPivot(_) => HeadingPivotManeuver::REQUIRES_VISION,
        ManeuverCommand::PointPivot(_) => PointPivotManeuver::REQUIRES_VISION,
        ManeuverCommand::HeadingLine(_) => HeadingLineManeuver::REQUIRES_VISION,
        ManeuverCommand::PointLine(_) => PointLineManeuver::REQUIRES_VISION,
    }
}

enum ActiveManeuver {
    Off,
    GlobalPosition(GlobalPositionManeuver),
    GlobalVelocity(GlobalVelocityManeuver),
    LocalVelocity(LocalVelocityManeuver),
    GlobalAcceleration(GlobalAccelerationManeuver),
    LocalAcceleration(LocalAccelerationManeuver),
    GlobalAccelerationOpenLoop(GlobalAccelerationOpenLoopManeuver),
    LocalAccelerationOpenLoop(LocalAccelerationOpenLoopManeuver),
    HeadingPivot(HeadingPivotManeuver),
    PointPivot(PointPivotManeuver),
    HeadingLine(HeadingLineManeuver),
    PointLine(PointLineManeuver),
}

impl ActiveManeuver {
    fn from_maneuver_command(cmd: &ManeuverCommand) -> Self {
        match cmd {
            ManeuverCommand::GlobalPosition(_) => {
                Self::GlobalPosition(GlobalPositionManeuver::new())
            }
            ManeuverCommand::GlobalVelocity(_) => Self::GlobalVelocity(GlobalVelocityManeuver),
            ManeuverCommand::LocalVelocity(_) => Self::LocalVelocity(LocalVelocityManeuver),
            ManeuverCommand::GlobalAcceleration(_) => {
                Self::GlobalAcceleration(GlobalAccelerationManeuver)
            }
            ManeuverCommand::LocalAcceleration(_) => {
                Self::LocalAcceleration(LocalAccelerationManeuver)
            }
            ManeuverCommand::GlobalAccelerationOpenLoop(_) => {
                Self::GlobalAccelerationOpenLoop(GlobalAccelerationOpenLoopManeuver)
            }
            ManeuverCommand::LocalAccelerationOpenLoop(_) => {
                Self::LocalAccelerationOpenLoop(LocalAccelerationOpenLoopManeuver)
            }
            ManeuverCommand::HeadingPivot(_) => Self::HeadingPivot(HeadingPivotManeuver),
            ManeuverCommand::PointPivot(_) => Self::PointPivot(PointPivotManeuver),
            ManeuverCommand::HeadingLine(_) => Self::HeadingLine(HeadingLineManeuver),
            ManeuverCommand::PointLine(_) => Self::PointLine(PointLineManeuver),
            ManeuverCommand::Off | ManeuverCommand::EStopBrake => Self::Off,
        }
    }

    fn reset(&mut self) {
        match self {
            Self::Off => {}
            Self::GlobalPosition(s) => s.reset(),
            Self::GlobalVelocity(s) => s.reset(),
            Self::LocalVelocity(s) => s.reset(),
            Self::GlobalAcceleration(s) => s.reset(),
            Self::LocalAcceleration(s) => s.reset(),
            Self::GlobalAccelerationOpenLoop(s) => s.reset(),
            Self::LocalAccelerationOpenLoop(s) => s.reset(),
            Self::HeadingPivot(s) => s.reset(),
            Self::PointPivot(s) => s.reset(),
            Self::HeadingLine(s) => s.reset(),
            Self::PointLine(s) => s.reset(),
        }
    }

    fn update(
        &mut self,
        cmd: ManeuverCommand,
        ctx: &mut ControlContext,
    ) -> Result<ManeuverSetpoints, ControlsError> {
        match self {
            Self::Off => Ok(ManeuverSetpoints::zero()),
            Self::GlobalPosition(s) => s.update(cmd, ctx),
            Self::GlobalVelocity(s) => s.update(cmd, ctx),
            Self::LocalVelocity(s) => s.update(cmd, ctx),
            Self::GlobalAcceleration(s) => s.update(cmd, ctx),
            Self::LocalAcceleration(s) => s.update(cmd, ctx),
            Self::GlobalAccelerationOpenLoop(s) => s.update(cmd, ctx),
            Self::LocalAccelerationOpenLoop(s) => s.update(cmd, ctx),
            Self::HeadingPivot(s) => s.update(cmd, ctx),
            Self::PointPivot(s) => s.update(cmd, ctx),
            Self::HeadingLine(s) => s.update(cmd, ctx),
            Self::PointLine(s) => s.update(cmd, ctx),
        }
    }
}

/// Runs the maneuver for the current command, (re)starting it when the
/// command's variant changes.
pub struct ManeuverManager {
    active: ActiveManeuver,
    prev_kind: Discriminant<ManeuverCommand>,
}

impl ManeuverManager {
    pub fn new() -> Self {
        Self {
            active: ActiveManeuver::Off,
            prev_kind: discriminant(&ManeuverCommand::Off),
        }
    }

    pub fn reset(&mut self) {
        self.active.reset();
        self.active = ActiveManeuver::Off;
        self.prev_kind = discriminant(&ManeuverCommand::Off);
    }

    pub fn tick(
        &mut self,
        cmd: ManeuverCommand,
        ctx: &mut ControlContext,
    ) -> Result<ManeuverSetpoints, ControlsError> {
        let kind = discriminant(&cmd);
        if kind != self.prev_kind {
            // The trajectory is kept across maneuver changes: the new maneuver's
            // command differs from the stored one, so run_traj_track replans
            // seeded from the current trajectory state (continuous handoff).
            self.prev_kind = kind;
            self.active.reset();
            self.active = ActiveManeuver::from_maneuver_command(&cmd);
        }
        self.active.update(cmd, ctx)
    }
}

impl Default for ManeuverManager {
    fn default() -> Self {
        Self::new()
    }
}
