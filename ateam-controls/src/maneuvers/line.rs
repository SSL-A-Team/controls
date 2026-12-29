use crate::controller::context::ControlContext;
use crate::controller::{WheelSetpoints, tracking};
use crate::maneuvers::HeadingTarget;
use crate::trajectory::TrackedTrajectory;
use crate::trajectory::line::{LinearParams, LinearTrajectory};
use crate::{ControlsError, Vector2f};

/// Moves along a line at a target velocity, holding a heading or facing a point.
#[derive(Default)]
pub struct LineManeuver;

impl LineManeuver {
    pub fn new() -> Self {
        Self
    }

    /// `start`: a field point (m) the line passes through, `dir`: line direction
    /// (normalized here), `line_velocity`: target velocity along the line (m/s). The
    /// linear limits and the line velocity are capped at the hard linear speed limit.
    /// `replan`: the command changed since the last tick.
    #[allow(clippy::too_many_arguments)]
    pub fn update(
        &mut self,
        ctx: &mut ControlContext,
        replan: bool,
        start: Vector2f,
        dir: Vector2f,
        line_velocity: f32,
        heading: HeadingTarget,
        limits: LinearParams,
    ) -> Result<WheelSetpoints, ControlsError> {
        let params = LinearParams {
            max_vel_colinear: tracking::cap_linear_speed(ctx, limits.max_vel_colinear),
            max_vel_perp: tracking::cap_linear_speed(ctx, limits.max_vel_perp),
            ..limits
        };
        let line_velocity = tracking::cap_linear_speed(ctx, line_velocity);
        let setpoints = tracking::track(ctx, replan, params.max_accel_angular, |seed| {
            let traj = match heading {
                HeadingTarget::Heading(theta) => {
                    LinearTrajectory::from_line(seed, theta, start, dir, line_velocity, params)?
                }
                HeadingTarget::FacePoint(p) => {
                    LinearTrajectory::from_point(seed, p.x, p.y, start, dir, line_velocity, params)?
                }
            };
            Ok(TrackedTrajectory::Linear(traj))
        })?;
        Ok(tracking::wheel_setpoints(ctx, setpoints))
    }
}
