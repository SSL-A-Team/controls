use super::{or_default, MotionManeuver};
use crate::bangbang_trajectory::TrajectoryParams;
use crate::body_control::command::{ManeuverCommand, VelocityCommand};
use crate::body_control::context::{ControlContext, ManeuverSetpoints};
use crate::velocity_ramp::VelocityFrame;
use crate::ControlsError;

/// Ramps to a global-frame velocity: velocity and acceleration feed-forward only,
/// no position feedback (see `ControlContext::run_vel_track`).
pub struct GlobalVelocityManeuver;

/// Ramps to a robot-frame velocity: velocity and acceleration feed-forward only,
/// no position feedback (see `ControlContext::run_vel_track`).
pub struct LocalVelocityManeuver;

fn run(
    cmd: ManeuverCommand,
    c: &VelocityCommand,
    frame: VelocityFrame,
    ctx: &mut ControlContext,
) -> Result<ManeuverSetpoints, ControlsError> {
    let p = TrajectoryParams::default();
    ctx.run_vel_track(
        cmd,
        frame,
        c.vel(),
        p.max_vel_linear,
        p.max_vel_angular,
        or_default(c.max_accel_linear, p.max_accel_linear),
        or_default(c.max_accel_angular, p.max_accel_angular),
    )
}

impl MotionManeuver for GlobalVelocityManeuver {
    fn update(&mut self, cmd: ManeuverCommand, ctx: &mut ControlContext) -> Result<ManeuverSetpoints, ControlsError> {
        let ManeuverCommand::GlobalVelocity(c) = cmd else {
            return Ok(ManeuverSetpoints::zero());
        };
        run(cmd, &c, VelocityFrame::Global, ctx)
    }
}

impl MotionManeuver for LocalVelocityManeuver {
    fn update(&mut self, cmd: ManeuverCommand, ctx: &mut ControlContext) -> Result<ManeuverSetpoints, ControlsError> {
        let ManeuverCommand::LocalVelocity(c) = cmd else {
            return Ok(ManeuverSetpoints::zero());
        };
        run(cmd, &c, VelocityFrame::Local, ctx)
    }
}
