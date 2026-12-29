//! Encoder (wheel velocity response) model on the local XY velocity: per axis a
//! first-order lag with gain K and a speed-dependent time constant
//! T_eff = T * |u| + 1 ms. The velocity command is pre-compensated by inverting the
//! model one control step ahead, and the model is then stepped with the
//! compensated command.

use crate::Vector2f;
use libm::fabsf;

/// Encoder model per local axis [x, y]: gain K and time constant per unit speed T
/// (s / (m/s)). Untuned starting point.
pub const ENC_MODEL_K: [f32; 2] = [1.0, 0.95];
pub const ENC_MODEL_T: [f32; 2] = [0.05, 0.095];

/// Encoder model parameters, per local axis [x, y].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EncoderModelParams {
    /// Gain.
    pub k: [f32; 2],
    /// Time constant per unit speed (s / (m/s)).
    pub t: [f32; 2],
}

impl Default for EncoderModelParams {
    fn default() -> Self {
        Self {
            k: ENC_MODEL_K,
            t: ENC_MODEL_T,
        }
    }
}

const INVERSION_STEPS: usize = 10;
const T_MIN_S: f32 = 0.001;

#[derive(Clone, Copy)]
pub struct EncoderModel {
    k: [f32; 2],
    t: [f32; 2],
    dt: f32,
    /// Modeled measured velocity per axis (m/s).
    state: [f32; 2],
}

impl EncoderModel {
    pub fn new(dt: f32, params: EncoderModelParams) -> Self {
        Self {
            k: params.k,
            t: params.t,
            dt,
            state: [0.0; 2],
        }
    }

    /// Apply new parameters, keeping the modeled velocity.
    pub fn set_params(&mut self, params: EncoderModelParams) {
        self.k = params.k;
        self.t = params.t;
    }

    pub fn reset(&mut self) {
        self.state = [0.0; 2];
    }

    /// Advance the model one step with the applied command `input`.
    pub fn step(&mut self, input: &Vector2f) {
        for i in 0..2 {
            let t_eff = self.t[i] * fabsf(input[i]) + T_MIN_S;
            let k_over_t = self.k[i] / t_eff;
            let one_over_t = 1.0 / t_eff;
            let v_dot = k_over_t * input[i] - one_over_t * self.state[i];
            self.state[i] += v_dot * self.dt;
        }
    }

    /// Command for which the model reaches `desired` after one step (fixed-point
    /// iteration; the time constant is evaluated at `desired`).
    pub fn invert(&self, desired: &Vector2f) -> Vector2f {
        let mut out = Vector2f::zeros();
        for i in 0..2 {
            let t_eff = self.t[i] * fabsf(desired[i]) + T_MIN_S;
            let k_over_t = self.k[i] / t_eff;
            let one_over_t = 1.0 / t_eff;
            let mut opt = desired[i];
            for _ in 0..INVERSION_STEPS {
                let v_dot = k_over_t * opt - one_over_t * self.state[i];
                let future = self.state[i] + v_dot * self.dt;
                opt += desired[i] - future;
            }
            out[i] = opt;
        }
        out
    }
}
