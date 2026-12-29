use crate::controller::context::ControlContext;
use crate::controller::{WheelSetpoints, tracking};
use crate::trajectory::TrackedTrajectory;
use crate::trajectory::acceleration::{AccelFrame, AccelTrajectory};
use crate::{ControlsError, Vector3f};

/// Integrates a commanded acceleration into the trajectory. Closed loop, it tracks the
/// trajectory with position feedback and feed-forward like the position maneuver; open
/// loop, it commands the trajectory's velocity and acceleration directly.
#[derive(Default)]
pub struct AccelerationManeuver;

impl AccelerationManeuver {
    pub fn new() -> Self {
        Self
    }

    /// `accel`: commanded acceleration [x, y, w] (m/s^2, rad/s^2) in `frame`
    /// (`AccelFrame::Body` follows the estimated heading, for open loop). `replan`: the
    /// command changed since the last tick.
    pub fn update(
        &mut self,
        ctx: &mut ControlContext,
        replan: bool,
        frame: AccelFrame,
        closed_loop: bool,
        accel: Vector3f,
    ) -> Result<WheelSetpoints, ControlsError> {
        let make = |seed| {
            Ok(TrackedTrajectory::Accel(AccelTrajectory::new(
                seed, accel, frame,
            )))
        };
        let setpoints = if closed_loop {
            tracking::track(ctx, replan, libm::fabsf(accel.z), make)?
        } else {
            tracking::track_open_loop(ctx, replan, make)?
        };
        Ok(tracking::wheel_setpoints(ctx, setpoints))
    }
}
