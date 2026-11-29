use super::MotionManeuver;
use crate::accel_trajectory::{AccelFrame, AccelTrajectory};
use crate::body_control::command::ManeuverCommand;
use crate::body_control::context::{ControlContext, ManeuverSetpoints};
use crate::trajectory::TrackedTrajectory;
use crate::ControlsError;

/// Integrates the commanded global-frame acceleration into the trajectory and tracks it
/// closed loop (position feedback + feed-forward), like the velocity and position maneuvers.
pub struct GlobalAccelerationManeuver;

/// Integrates the commanded robot-frame acceleration into the trajectory and tracks it
/// closed loop (position feedback + feed-forward), like the velocity and position maneuvers.
pub struct LocalAccelerationManeuver;

/// Integrates the commanded global-frame acceleration into the trajectory and commands
/// its velocity and acceleration directly, with no position feedback.
pub struct GlobalAccelerationOpenLoopManeuver;

/// Integrates the commanded robot-frame acceleration into the trajectory and commands
/// its velocity and acceleration directly, with no position feedback. The command is
/// rotated by the state-estimate heading each tick (`AccelFrame::Body`), so it
/// stays in the robot's frame even if the robot yaws away from the trajectory.
pub struct LocalAccelerationOpenLoopManeuver;

fn accel_traj(frame: AccelFrame, accel: crate::Vector3f) -> impl FnOnce(crate::Vector6f) -> Result<TrackedTrajectory, ControlsError> {
    move |seed| Ok(TrackedTrajectory::Accel(AccelTrajectory::new(seed, accel, frame)))
}

impl MotionManeuver for GlobalAccelerationManeuver {
    fn update(&mut self, cmd: ManeuverCommand, ctx: &mut ControlContext) -> Result<ManeuverSetpoints, ControlsError> {
        let ManeuverCommand::GlobalAcceleration(c) = cmd else {
            return Ok(ManeuverSetpoints::zero());
        };
        ctx.run_traj_track(cmd, accel_traj(AccelFrame::Global, c.accel()))
    }
}

impl MotionManeuver for LocalAccelerationManeuver {
    fn update(&mut self, cmd: ManeuverCommand, ctx: &mut ControlContext) -> Result<ManeuverSetpoints, ControlsError> {
        let ManeuverCommand::LocalAcceleration(c) = cmd else {
            return Ok(ManeuverSetpoints::zero());
        };
        ctx.run_traj_track(cmd, accel_traj(AccelFrame::Local, c.accel()))
    }
}

impl MotionManeuver for GlobalAccelerationOpenLoopManeuver {
    fn update(&mut self, cmd: ManeuverCommand, ctx: &mut ControlContext) -> Result<ManeuverSetpoints, ControlsError> {
        let ManeuverCommand::GlobalAccelerationOpenLoop(c) = cmd else {
            return Ok(ManeuverSetpoints::zero());
        };
        ctx.run_traj_open_loop(cmd, accel_traj(AccelFrame::Global, c.accel()))
    }
}

impl MotionManeuver for LocalAccelerationOpenLoopManeuver {
    fn update(&mut self, cmd: ManeuverCommand, ctx: &mut ControlContext) -> Result<ManeuverSetpoints, ControlsError> {
        let ManeuverCommand::LocalAccelerationOpenLoop(c) = cmd else {
            return Ok(ManeuverSetpoints::zero());
        };
        ctx.run_traj_open_loop(cmd, accel_traj(AccelFrame::Body, c.accel()))
    }
}
