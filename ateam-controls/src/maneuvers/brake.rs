use crate::Vector4f;
use crate::controller::context::ControlContext;
use crate::controller::pid::PidController;
use crate::controller::{MotorMode, WheelSetpoints};
use libm::fabsf;
use nalgebra::SMatrix;

/// Braking current per wheel speed (A/(rad/s)): saturates at the max current around
/// 100 rad/s, the top of the play-speed range.
pub const BRAKE_KP: f32 = 0.01;
/// Wheel speed (rad/s) below which the braking current scales to zero, to avoid
/// fighting encoder quantization noise near rest.
pub const BRAKE_ANTI_JITTER_RADS: f32 = 5.0;
/// Per-wheel braking current clamp (A), below the feed-forward current clamp.
pub const BRAKE_MAX_CURRENT_A: f32 = 1.0;
/// Wheel speed (rad/s) below which all wheels count as at rest, and the consecutive
/// ticks they must stay there for a brake to rest to finish.
pub const BRAKE_REST_WHEEL_VEL: f32 = 50.0;
pub const BRAKE_REST_TICKS: u32 = 1;

/// Active brake parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BrakeParams {
    /// Braking current per wheel speed (A/(rad/s)).
    pub kp: f32,
    /// Speed below which the current scales to zero (rad/s).
    pub anti_jitter_rads: f32,
    /// Per-wheel current clamp (A).
    pub max_current_a: f32,
    /// At rest: wheel speed (rad/s) and ticks below it.
    pub rest_wheel_vel_radps: f32,
    pub rest_ticks: u32,
}

impl Default for BrakeParams {
    fn default() -> Self {
        Self {
            kp: BRAKE_KP,
            anti_jitter_rads: BRAKE_ANTI_JITTER_RADS,
            max_current_a: BRAKE_MAX_CURRENT_A,
            rest_wheel_vel_radps: BRAKE_REST_WHEEL_VEL,
            rest_ticks: BRAKE_REST_TICKS,
        }
    }
}

/// Active brake: holds 0 wheel velocity (velocity + current mode) with a P controller
/// on the measured wheel speeds as the current. Uses no estimator state, so it stays
/// effective when the estimate diverges.
///
/// Per-wheel braking current (A): I = clamp(-kp * w, +-max_current), scaled to zero below
/// the anti-jitter speed (PidController anti-jitter) to avoid fighting encoder
/// quantization noise near rest. Also counts the ticks the wheels have been at rest.
pub struct BrakeManeuver {
    pid: PidController<4>,
    /// Parameters the controller was built with (rebuilt when they change).
    params: BrakeParams,
    rest_ticks: u32,
}

impl BrakeManeuver {
    pub fn new(params: &BrakeParams) -> Self {
        Self {
            pid: Self::pid(params),
            params: *params,
            rest_ticks: 0,
        }
    }

    fn pid(params: &BrakeParams) -> PidController<4> {
        let kp = params.kp;
        // Gain rows: [Kp, Ki, Kd, Ki_err_min, Ki_err_max]
        let gains = SMatrix::<f32, 4, 5>::from_row_slice(&[
            kp, 0.0, 0.0, 0.0, 0.0, kp, 0.0, 0.0, 0.0, 0.0, kp, 0.0, 0.0, 0.0, 0.0, kp, 0.0, 0.0,
            0.0, 0.0,
        ]);
        let anti_jitter = Some(Vector4f::from_element(params.anti_jitter_rads));
        let max = params.max_current_a;
        let mut pid = PidController::from_gains_matrix_with_anti_jitter(&gains, anti_jitter);
        pid.set_output_limits(Some((
            Vector4f::from_element(-max),
            Vector4f::from_element(max),
        )));
        pid
    }

    pub fn update(&mut self, ctx: &mut ControlContext) -> WheelSetpoints {
        // Gain changes apply while braking (the P controller has no state to keep).
        if ctx.params.brake != self.params {
            self.params = ctx.params.brake;
            self.pid = Self::pid(&self.params);
        }
        let wheel_vel = ctx.estimate.wheel_vel;
        let at_rest = wheel_vel
            .iter()
            .all(|w| fabsf(*w) < ctx.params.brake.rest_wheel_vel_radps);
        self.rest_ticks = if at_rest {
            self.rest_ticks.saturating_add(1)
        } else {
            0
        };
        let current = self.pid.calculate(&Vector4f::zeros(), &wheel_vel, ctx.dt);
        WheelSetpoints {
            mode: MotorMode::VelocityCurrent,
            vel: Vector4f::zeros(),
            current,
        }
    }

    /// The wheels have stayed below `rest_wheel_vel_radps` for `rest_ticks` ticks.
    pub fn at_rest(&self, params: &BrakeParams) -> bool {
        self.rest_ticks >= params.rest_ticks
    }
}
