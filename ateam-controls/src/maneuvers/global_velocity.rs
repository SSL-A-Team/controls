use crate::controller::context::{ControlContext, ManeuverSetpoints};
use crate::maneuvers::{Maneuver, command_key, id, or_default};
use crate::trajectory::position::TrajectoryParams;
use crate::trajectory::velocity::VelocityFrame;
use crate::{ControlsError, Vector3f};

/// Ramps to a field-frame velocity.
pub struct GlobalVelocityManeuver;

impl GlobalVelocityManeuver {
    pub fn new() -> Self {
        Self
    }

    /// `velocity`: target velocity [x, y, w] (m/s, rad/s) in the field frame. Acceleration
    /// limits of 0 use the defaults.
    pub fn update(
        &mut self,
        ctx: &mut ControlContext,
        velocity: Vector3f,
        max_linear_acc: f32,
        max_angular_acc: f32,
    ) -> Result<ManeuverSetpoints, ControlsError> {
        // Velocity ramp: velocity and acceleration feed-forward only,
        // no position feedback (see ControlContext::run_vel_track).
        let p = TrajectoryParams::default();
        let key = command_key(
            id::GLOBAL_VELOCITY,
            &[
                velocity.x,
                velocity.y,
                velocity.z,
                max_linear_acc,
                max_angular_acc,
            ],
        );
        ctx.run_vel_track(
            &key,
            VelocityFrame::Global,
            velocity,
            ctx.cap_linear_speed(p.max_vel_linear),
            p.max_vel_angular,
            or_default(max_linear_acc, p.max_accel_linear),
            or_default(max_angular_acc, p.max_accel_angular),
        )
    }
}

impl Default for GlobalVelocityManeuver {
    fn default() -> Self {
        Self::new()
    }
}

impl Maneuver for GlobalVelocityManeuver {}
