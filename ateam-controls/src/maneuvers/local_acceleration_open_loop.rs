use crate::controller::context::ControlContext;
use crate::controller::{WheelOutput, tracking};
use crate::maneuvers::{Maneuver, command_key, id};
use crate::trajectory::TrackedTrajectory;
use crate::trajectory::acceleration::{AccelFrame, AccelTrajectory};
use crate::{ControlsError, Vector3f};

/// Integrates the commanded robot-frame acceleration into the trajectory and commands
/// its velocity and acceleration directly, with no position feedback. The command is
/// rotated by the state-estimate heading each tick (`AccelFrame::Body`), so it
/// stays in the robot's frame even if the robot yaws away from the trajectory.
pub struct LocalAccelerationOpenLoopManeuver;

impl LocalAccelerationOpenLoopManeuver {
    pub fn new() -> Self {
        Self
    }

    /// `accel`: commanded acceleration [x, y, w] (m/s^2, rad/s^2).
    pub fn update(
        &mut self,
        ctx: &mut ControlContext,
        accel: Vector3f,
    ) -> Result<WheelOutput, ControlsError> {
        let key = command_key(id::LOCAL_ACCELERATION_OPEN_LOOP, accel.as_slice());
        let setpoints = tracking::track_open_loop(ctx, &key, |seed| {
            Ok(TrackedTrajectory::Accel(AccelTrajectory::new(
                seed,
                accel,
                AccelFrame::Body,
            )))
        })?;
        Ok(tracking::wheel_setpoints(ctx, setpoints))
    }
}

impl Default for LocalAccelerationOpenLoopManeuver {
    fn default() -> Self {
        Self::new()
    }
}

impl Maneuver for LocalAccelerationOpenLoopManeuver {}
