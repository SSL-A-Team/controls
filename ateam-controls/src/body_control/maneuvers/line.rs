use super::{build_linear_params, MotionManeuver};
use crate::body_control::command::ManeuverCommand;
use crate::body_control::context::{ControlContext, ManeuverSetpoints};
use crate::linear_trajectory::LinearTrajectory;
use crate::trajectory::TrackedTrajectory;
use crate::{ControlsError, Vector2f};

/// Follows a line holding a global heading.
pub struct HeadingLineManeuver;

/// Follows a line facing a global point.
pub struct PointLineManeuver;

impl MotionManeuver for HeadingLineManeuver {
    const REQUIRES_VISION: bool = true;

    fn update(&mut self, cmd: ManeuverCommand, ctx: &mut ControlContext) -> Result<ManeuverSetpoints, ControlsError> {
        let ManeuverCommand::HeadingLine(c) = cmd else {
            return Ok(ManeuverSetpoints::zero());
        };
        let l = c.line;
        let params = build_linear_params(&l);
        let start_point = Vector2f::new(l.start_x, l.start_y);
        let line_dir = Vector2f::new(l.dir_x, l.dir_y);
        ctx.run_traj_track(cmd, |seed| {
            let traj = LinearTrajectory::from_line(
                seed,
                c.theta,
                start_point,
                line_dir,
                l.line_velocity,
                params,
            )?;
            Ok(TrackedTrajectory::Linear(traj))
        })
    }
}

impl MotionManeuver for PointLineManeuver {
    const REQUIRES_VISION: bool = true;

    fn update(&mut self, cmd: ManeuverCommand, ctx: &mut ControlContext) -> Result<ManeuverSetpoints, ControlsError> {
        let ManeuverCommand::PointLine(c) = cmd else {
            return Ok(ManeuverSetpoints::zero());
        };
        let l = c.line;
        let params = build_linear_params(&l);
        let start_point = Vector2f::new(l.start_x, l.start_y);
        let line_dir = Vector2f::new(l.dir_x, l.dir_y);
        ctx.run_traj_track(cmd, |seed| {
            let traj = LinearTrajectory::from_point(
                seed,
                c.target_x,
                c.target_y,
                start_point,
                line_dir,
                l.line_velocity,
                params,
            )?;
            Ok(TrackedTrajectory::Linear(traj))
        })
    }
}
