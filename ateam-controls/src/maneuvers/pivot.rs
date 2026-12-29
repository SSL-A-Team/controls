use crate::ControlsError;
use crate::controller::context::ControlContext;
use crate::controller::{WheelSetpoints, tracking};
use crate::maneuvers::HeadingTarget;
use crate::trajectory::TrackedTrajectory;
use crate::trajectory::pivot::{PivotParams, PivotTrajectory};

/// Pivots around a point in front of the robot until it reaches a heading or faces a
/// point.
#[derive(Default)]
pub struct PivotManeuver;

impl PivotManeuver {
    pub fn new() -> Self {
        Self
    }

    /// `heading`: the heading to end at, or the field point to face. `replan`: the command
    /// changed since the last tick.
    pub fn update(
        &mut self,
        ctx: &mut ControlContext,
        replan: bool,
        heading: HeadingTarget,
        params: PivotParams,
    ) -> Result<WheelSetpoints, ControlsError> {
        let setpoints = tracking::track(ctx, replan, params.max_accel_angular, |seed| {
            let traj = match heading {
                HeadingTarget::Heading(theta) => {
                    PivotTrajectory::from_target_heading(seed, theta, params)?
                }
                HeadingTarget::FacePoint(p) => {
                    PivotTrajectory::from_target_point(seed, p.x, p.y, params)?
                }
            };
            Ok(TrackedTrajectory::Pivot(traj))
        })?;
        Ok(tracking::wheel_setpoints(ctx, setpoints))
    }
}
