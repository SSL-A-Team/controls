use super::{build_pivot_params, MotionManeuver};
use crate::body_control::command::ManeuverCommand;
use crate::body_control::context::{ControlContext, ManeuverSetpoints};
use crate::pivot_trajectory::PivotTrajectory;
use crate::trajectory::TrackedTrajectory;
use crate::ControlsError;

/// Orbits the ball to a global heading.
pub struct HeadingPivotManeuver;

/// Orbits the ball to face a global point.
pub struct PointPivotManeuver;

impl MotionManeuver for HeadingPivotManeuver {
    fn update(&mut self, cmd: ManeuverCommand, ctx: &mut ControlContext) -> Result<ManeuverSetpoints, ControlsError> {
        let ManeuverCommand::HeadingPivot(c) = cmd else {
            return Ok(ManeuverSetpoints::zero());
        };
        let params = build_pivot_params(&c.limits);
        ctx.run_traj_track(cmd, |seed| {
            let traj = PivotTrajectory::from_target_heading(seed, c.theta, params)?;
            Ok(TrackedTrajectory::Pivot(traj))
        })
    }
}

impl MotionManeuver for PointPivotManeuver {
    fn update(&mut self, cmd: ManeuverCommand, ctx: &mut ControlContext) -> Result<ManeuverSetpoints, ControlsError> {
        let ManeuverCommand::PointPivot(c) = cmd else {
            return Ok(ManeuverSetpoints::zero());
        };
        let params = build_pivot_params(&c.limits);
        ctx.run_traj_track(cmd, |seed| {
            let traj = PivotTrajectory::from_target_point(seed, c.target_x, c.target_y, params)?;
            Ok(TrackedTrajectory::Pivot(traj))
        })
    }
}
