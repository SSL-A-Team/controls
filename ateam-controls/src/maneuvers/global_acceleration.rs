use crate::controller::context::{ControlContext, ManeuverSetpoints, TrackedTrajectory};
use crate::maneuvers::{Maneuver, command_key, id};
use crate::trajectory::acceleration::{AccelFrame, AccelTrajectory};
use crate::{ControlsError, Vector3f};

/// Integrates the commanded global-frame acceleration into the trajectory and tracks it
/// closed loop (position PID + feedforward), like the velocity and position maneuvers.
pub struct GlobalAccelerationManeuver;

impl GlobalAccelerationManeuver {
    pub fn new() -> Self {
        Self
    }

    /// `accel`: commanded acceleration [x, y, w] (m/s^2, rad/s^2).
    pub fn update(
        &mut self,
        ctx: &mut ControlContext,
        accel: Vector3f,
    ) -> Result<ManeuverSetpoints, ControlsError> {
        let key = command_key(id::GLOBAL_ACCELERATION, accel.as_slice());
        ctx.run_traj_track(&key, libm::fabsf(accel.z), |seed| {
            Ok(TrackedTrajectory::Accel(AccelTrajectory::new(
                seed,
                accel,
                AccelFrame::Global,
            )))
        })
    }
}

impl Default for GlobalAccelerationManeuver {
    fn default() -> Self {
        Self::new()
    }
}

impl Maneuver for GlobalAccelerationManeuver {}
