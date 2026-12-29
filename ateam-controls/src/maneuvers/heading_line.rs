use crate::controller::context::ControlContext;
use crate::controller::{WheelOutput, tracking};
use crate::maneuvers::{Maneuver, build_linear_params, command_key, id};
use crate::trajectory::TrackedTrajectory;
use crate::trajectory::line::LinearTrajectory;
use crate::{ControlsError, Vector2f};

/// Moves along a line at a target velocity holding a heading.
pub struct HeadingLineManeuver;

impl HeadingLineManeuver {
    pub fn new() -> Self {
        Self
    }

    /// `global_theta`: target heading (rad).
    /// `start`: a field point (m) the line passes through, `dir`: line direction (normalized
    /// here), `line_velocity`: target velocity along the line (m/s). Limits of 0 use the
    /// defaults; `colinear_start_thresh` is the perpendicular distance (m) to begin the
    /// colinear acceleration.
    pub fn update(
        &mut self,
        ctx: &mut ControlContext,
        start: Vector2f,
        dir: Vector2f,
        line_velocity: f32,
        global_theta: f32,
        max_vel_colinear: f32,
        max_vel_perp: f32,
        max_vel_angular: f32,
        max_accel_colinear: f32,
        max_accel_perp: f32,
        max_accel_angular: f32,
        colinear_start_thresh: f32,
    ) -> Result<WheelOutput, ControlsError> {
        let key = command_key(
            id::HEADING_LINE,
            &[
                start.x,
                start.y,
                dir.x,
                dir.y,
                line_velocity,
                global_theta,
                max_vel_colinear,
                max_vel_perp,
                max_vel_angular,
                max_accel_colinear,
                max_accel_perp,
                max_accel_angular,
                colinear_start_thresh,
            ],
        );
        let mut params = build_linear_params(
            max_vel_colinear,
            max_vel_perp,
            max_vel_angular,
            max_accel_colinear,
            max_accel_perp,
            max_accel_angular,
            colinear_start_thresh,
        );
        params.max_vel_colinear = tracking::cap_linear_speed(ctx, params.max_vel_colinear);
        params.max_vel_perp = tracking::cap_linear_speed(ctx, params.max_vel_perp);
        let line_velocity = tracking::cap_linear_speed(ctx, line_velocity);

        let setpoints = tracking::track(ctx, &key, params.max_accel_angular, |seed| {
            let traj =
                LinearTrajectory::from_line(seed, global_theta, start, dir, line_velocity, params)?;
            Ok(TrackedTrajectory::Linear(traj))
        })?;
        Ok(tracking::wheel_setpoints(ctx, setpoints))
    }
}

impl Default for HeadingLineManeuver {
    fn default() -> Self {
        Self::new()
    }
}

impl Maneuver for HeadingLineManeuver {
    const REQUIRES_VISION: bool = true;
}
