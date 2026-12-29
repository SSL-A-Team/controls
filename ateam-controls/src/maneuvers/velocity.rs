use crate::controller::context::ControlContext;
use crate::controller::{WheelSetpoints, tracking};
use crate::trajectory::position::{DEFAULT_MAX_VEL_ANGULAR, DEFAULT_MAX_VEL_LINEAR};
use crate::trajectory::velocity::VelocityFrame;
use crate::{ControlsError, Vector3f};

/// Ramps to a velocity in the field or robot frame: velocity and acceleration
/// feed-forward only, no position feedback (see `tracking::track_velocity`).
#[derive(Default)]
pub struct VelocityManeuver;

impl VelocityManeuver {
    pub fn new() -> Self {
        Self
    }

    /// `velocity`: target velocity [x, y, w] (m/s, rad/s) in `frame`, reached at
    /// `max_accel_linear` (m/s^2) and `max_accel_angular` (rad/s^2). `replan`: the
    /// command changed since the last tick.
    pub fn update(
        &mut self,
        ctx: &mut ControlContext,
        replan: bool,
        frame: VelocityFrame,
        velocity: Vector3f,
        max_accel_linear: f32,
        max_accel_angular: f32,
    ) -> Result<WheelSetpoints, ControlsError> {
        let max_vel_linear = tracking::cap_linear_speed(ctx, DEFAULT_MAX_VEL_LINEAR);
        let setpoints = tracking::track_velocity(
            ctx,
            replan,
            frame,
            velocity,
            max_vel_linear,
            DEFAULT_MAX_VEL_ANGULAR,
            max_accel_linear,
            max_accel_angular,
        )?;
        Ok(tracking::wheel_setpoints(ctx, setpoints))
    }
}
