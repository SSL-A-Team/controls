use crate::Vector4f;
use crate::controller::context::ControlContext;
use crate::controller::params::ControlParams;
use crate::controller::pid::PidController;
use crate::controller::{MotorMode, WheelOutput};
use libm::fabsf;
use nalgebra::SMatrix;

/// Active brake: holds 0 wheel velocity (velocity + current mode) with a P controller
/// on the measured wheel speeds as the current. Uses no estimator state, so it stays
/// effective when the estimate diverges.
///
/// Per-wheel braking current (A): I = clamp(-kp * w, +-max_current), scaled to zero below
/// the anti-jitter speed (PidController anti-jitter) to avoid fighting encoder
/// quantization noise near rest. Also counts the ticks the wheels have been at rest.
pub struct BrakeManeuver {
    pid: PidController<4>,
    rest_ticks: u32,
}

impl BrakeManeuver {
    /// Gains from `params` (`brake_kp`, `brake_anti_jitter_rads`, `brake_max_current_a`).
    pub fn new(params: &ControlParams) -> Self {
        let kp = params.brake_kp;
        // Gain rows: [Kp, Ki, Kd, Ki_err_min, Ki_err_max]
        let gains = SMatrix::<f32, 4, 5>::from_row_slice(&[
            kp, 0.0, 0.0, 0.0, 0.0, kp, 0.0, 0.0, 0.0, 0.0, kp, 0.0, 0.0, 0.0, 0.0, kp, 0.0, 0.0,
            0.0, 0.0,
        ]);
        let anti_jitter = Some(Vector4f::from_element(params.brake_anti_jitter_rads));
        let max = params.brake_max_current_a;
        let mut pid = PidController::from_gains_matrix_with_anti_jitter(&gains, anti_jitter);
        pid.set_output_limits(Some((
            Vector4f::from_element(-max),
            Vector4f::from_element(max),
        )));
        Self { pid, rest_ticks: 0 }
    }

    pub fn update(&mut self, ctx: &mut ControlContext) -> WheelOutput {
        let wheel_vel = ctx.estimate.wheel_vel;
        let at_rest = wheel_vel
            .iter()
            .all(|w| fabsf(*w) < ctx.params.rest_wheel_vel_radps);
        self.rest_ticks = if at_rest {
            self.rest_ticks.saturating_add(1)
        } else {
            0
        };
        let current = self.pid.calculate(&Vector4f::zeros(), &wheel_vel, ctx.dt);
        (MotorMode::VelocityCurrent, Vector4f::zeros(), current)
    }

    /// The wheels have stayed below `rest_wheel_vel_radps` for `rest_ticks` ticks.
    pub fn at_rest(&self, params: &ControlParams) -> bool {
        self.rest_ticks >= params.rest_ticks
    }
}
