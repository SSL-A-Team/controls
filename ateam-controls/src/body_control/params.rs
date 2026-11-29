//! Body controller parameters: the runtime-tunable [`ControllerParams`] and the
//! fixed controller constants.

use crate::ControlsError;

//////////////////////////////////
//  trajectory tracking control  //
//////////////////////////////////

// Trajectory tracking feedback. Position error is fed into the velocity setpoint (the
// wheel velocity loops do the correcting); the wheel torque path carries only the
// trajectory acceleration feed-forward. Inside the anti-jitter threshold both the
// feedback and the acceleration feed-forward are scaled linearly to zero.

/// Linear (XY) position feedback: `v_xy += clamp(k * pos_err_xy, max)` (vector clamp).
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinearPositionFeedback {
    /// Gain (1/s).
    pub k: f32,
    /// Output magnitude limit (m/s).
    pub max: f32,
    /// Error (m) below which feedback and acceleration feed-forward fade to zero.
    pub anti_jitter: f32,
}

/// Angular position feedback:
/// `w += clamp(k * theta_err, max) + k_vel * (w_traj - w_est)`.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AngularPositionFeedback {
    /// Orientation gain (1/s).
    pub k: f32,
    /// Orientation feedback limit (rad/s).
    pub max: f32,
    /// Error (rad) below which feedback and acceleration feed-forward fade to zero.
    pub anti_jitter: f32,
    /// Angular rate gain (dimensionless).
    pub k_vel: f32,
}

/// Wheel velocity loop on the motor controllers. Not used by the body controller
/// itself; the firmware forwards it to the motors.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelVelocityLoop {
    /// Proportional gain (mA/(rad/s)).
    pub kp: f32,
    /// Integral gain (mA/rad).
    pub ki: f32,
    /// Speed error (rad/s) below which the loop output fades to zero.
    pub anti_jitter: f32,
    /// Total (feed-forward + loop) wheel current limit (A).
    pub max_current: f32,
}

/// Trajectory-vs-estimate errors above which closed-loop tracking is considered
/// diverged, triggering divergence recovery (active brake, then reset).
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DivergenceThresholds {
    pub pos_linear: f32,  // m
    pub pos_angular: f32,  // rad
    pub vel_linear: f32,  // m/s
    pub vel_angular: f32,  // rad/s
}

/// Runtime-tunable body controller parameters.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ControllerParams {
    pub pos_fb_linear: LinearPositionFeedback,
    pub pos_fb_angular: AngularPositionFeedback,
    pub wheel_vel_loop: WheelVelocityLoop,
    /// Maximum feed-forward wheel current (A), before thermal derating.
    pub wheel_ff_current_limit: f32,
    /// Wheel slip feed-forward ((rad/s)/A), see [`DEFAULT_WHEEL_SLIP_COMP`].
    pub wheel_slip_comp: f32,
    pub divergence: DivergenceThresholds,
}

impl Default for ControllerParams {
    fn default() -> Self {
        Self {
            pos_fb_linear: DEFAULT_POS_FB_LINEAR,
            pos_fb_angular: DEFAULT_POS_FB_ANGULAR,
            wheel_vel_loop: DEFAULT_WHEEL_VEL_LOOP,
            wheel_ff_current_limit: DEFAULT_WHEEL_FF_CURRENT_LIMIT_A,
            wheel_slip_comp: DEFAULT_WHEEL_SLIP_COMP,
            divergence: DEFAULT_DIVERGENCE_THRESHOLDS,
        }
    }
}

fn finite_non_negative(values: &[f32]) -> bool {
    values.iter().all(|x| x.is_finite() && *x >= 0.0)
}

impl ControllerParams {
    /// Check every field, returning `InvalidInput` if any is out of range. All
    /// values must be finite and non-negative; `wheel_slip_comp` must be at most
    /// [`MAX_WHEEL_SLIP_COMP`] and `wheel_vel_loop.max_current` at most
    /// [`MAX_WHEEL_CURRENT_A`].
    pub fn validate(&self) -> Result<(), ControlsError> {
        let l = &self.pos_fb_linear;
        let a = &self.pos_fb_angular;
        let w = &self.wheel_vel_loop;
        let d = &self.divergence;
        let ok = finite_non_negative(&[l.k, l.max, l.anti_jitter])
            && finite_non_negative(&[a.k, a.max, a.anti_jitter, a.k_vel])
            && finite_non_negative(&[w.kp, w.ki, w.anti_jitter, w.max_current])
            && w.max_current <= MAX_WHEEL_CURRENT_A
            && finite_non_negative(&[self.wheel_ff_current_limit, self.wheel_slip_comp])
            && self.wheel_slip_comp <= MAX_WHEEL_SLIP_COMP
            && finite_non_negative(&[d.pos_linear, d.pos_angular, d.vel_linear, d.vel_angular]);
        if ok { Ok(()) } else { Err(ControlsError::InvalidInput) }
    }
}

/// Default [`LinearPositionFeedback`].
// MAX lowered from 2.0 m/s while bringing up (a 0.3 m vision jump otherwise
// commands 2 m/s; see controls/analysis/feedback_sim.py).
pub const DEFAULT_POS_FB_LINEAR: LinearPositionFeedback =
    LinearPositionFeedback { k: 8.0, max: 0.3, anti_jitter: 0.01 };

/// Default [`AngularPositionFeedback`].
// MAX lowered from 8 rad/s while bringing up. K_VEL = 2 (0.5 performed the
// same once the motor commutation bug was fixed).
pub const DEFAULT_POS_FB_ANGULAR: AngularPositionFeedback =
    AngularPositionFeedback { k: 8.0, max: 2.0, anti_jitter: 0.01, k_vel: 2.0 };

/// Default [`WheelVelocityLoop`]. P-only (KI = 0).
/// MAX_CURRENT caps the total (feed-forward + loop) wheel current on the motor; the
/// motor's I2T budget keeps the long-term average at its continuous rating.
///
/// KP is in mA/(rad/s). Measured on robot 2 with 1 kHz captures after fixing the
/// motor's speed scaling and stale-commutation bugs (which had caused the earlier
/// 50-67 Hz ringing): no instability up to 400; >20 Hz current noise 0.03 A at 100,
/// ~0.1 A at 200, ~0.15 A at 300. Heading tracking on 0.2 m + 90 deg moves: 3.0 deg
/// RMS at 100, 1.4 at 200, 0.9-1.35 at 300. Hold accuracy (3-6 mm) is independent of KP.
/// KP 400 (Nov 12, wheel velocity loop enabled): vs 200, streamed-target position
/// tracking 7.8 -> 5.3 mm / 0.80 -> 0.58 deg RMS and heading holds without stiction
/// stalls; 600 only added current noise. >20 Hz current noise ~0.28 A RMS (encoder
/// speed quantization x KP), thermally negligible.
/// MAX_CURRENT 4.0 A: 0.5 A of loop authority above the feed-forward limit; 4.5 A
/// mostly added wheel slip.
pub const DEFAULT_WHEEL_VEL_LOOP: WheelVelocityLoop =
    WheelVelocityLoop { kp: 400.0, ki: 0.0, anti_jitter: 1.5, max_current: 4.0 };

/// Largest accepted wheel current limit (A): the wheel firmware clamps at 6.3 A.
pub const MAX_WHEEL_CURRENT_A: f32 = 6.3;

/// Maximum feed-forward wheel current (A). The body acceleration output is
/// scaled uniformly so no wheel's feed-forward current exceeds this.
// DF45M024053-A2: 2.36 A rated, 7 A peak; the wheel firmware clamps at 6.3 A and
// enforces I2T, and thermal.rs derates the feed-forward first on sustained use.
// Robot 2, 0.2 m position moves at 3 m/s^2 (wheel velocity loop on): 2.7 A ->
// 3.5 A cut time-to-target forward 0.83-1.35 -> 0.70-0.79 s, sideways 1.16-1.22 ->
// 0.88-0.92 s, diagonal ~1.4 -> ~1.1 s. Above ~3.5 A per wheel the encoders show
// growing slip (null-space residual p95 0.15 -> 0.30 m/s at 4 A) for little gain.
pub const DEFAULT_WHEEL_FF_CURRENT_LIMIT_A: f32 = 3.5;

/// Wheel slip feed-forward ((rad/s)/A): each wheel's velocity setpoint is raised by
/// this times the linear (force, not torque) part of its feed-forward current.
// Robot 2 on carpet: wheel speed exceeds the vision/KF body speed by ~1.1 rad/s at
// 1 A, 1.6 at 2 A, 2.4 at 3.2 A (both signs). Without compensation the body lagged
// 13-20 mm behind 0.2 m trajectories (error ~ slip / POS_FB_LINEAR K). 0.2 m moves:
// 0 -> 1.2 cut XY track RMS forward 10 -> 7 mm, sideways 13.8 -> 7.1 mm, replan
// test 9.4 -> 6.5 mm, and arrival 0.05-0.1 s sooner; 1.6 was similar. Rotation:
// excess wheel speed ~0 at any current (fit -0.1), so torque current is excluded.
pub const DEFAULT_WHEEL_SLIP_COMP: f32 = 1.2;

/// Largest accepted wheel slip feed-forward ((rad/s)/A).
pub const MAX_WHEEL_SLIP_COMP: f32 = 3.0;

/// Default [`DivergenceThresholds`].
pub const DEFAULT_DIVERGENCE_THRESHOLDS: DivergenceThresholds = DivergenceThresholds {
    pos_linear: 1.0,
    pos_angular: 1.57,
    vel_linear: 5.0,
    vel_angular: 10.0,
};

/// Maximum wheel current change per second for the feed-forward torque output
/// (0.5 A per 1 ms control tick).
pub const WHEEL_CURRENT_SLOPE_LIMIT_A_PER_S: f32 = 500.0;

/// Low-pass cutoff (Hz) on the commanded velocity fed to the friction model only.
/// The Coulomb ramp (`robot_model::FRICTION_*_RAMP`) is a steep gain on that velocity,
/// which contains gyro/position feedback noise; unfiltered it put ~0.1 A of 8-60 Hz ripple
/// on the wheel current targets.
pub const FRICTION_VEL_LPF_HZ: f32 = 15.0;

/// First-order low-pass corner (Hz) on the measured yaw rate used by the angular
/// rate feedback ([`AngularPositionFeedback::k_vel`]). The yaw-rate estimate is close
/// to raw gyro and carries ~0.02-0.03 rad/s of 8-60 Hz content while driving
/// (sensor/roller vibration plus a lightly damped ~15 Hz rate-loop mode); with
/// K_VEL = 2 it went doubled into the angular command, the wheel velocity setpoints
/// (x2.7) and the angular friction compensation.
/// Robot 2, 1 kHz captures driving +/-0.15 m at 0.3 m/s: 40 Hz cuts the wheel
/// velocity setpoint content to 0.081 (8-20 Hz) / 0.040 (>20 Hz) rad/s from 0.115 /
/// 0.067 with unchanged hold damping and heading tracking. 15 Hz cut more but its
/// lag let holds ring (gyro std 0.04 vs 0.006 rad/s); lowering K_VEL to 1 made the
/// heading loop oscillate at 2-8 Hz.
pub const YAW_RATE_FB_LPF_HZ: f32 = 40.0;

/// Lookahead (s) over which the XY trajectory feed-forward acceleration is averaged,
/// (v(t + T) - v(t)) / T on the current bang-bang trajectory. With a target that
/// moves every packet (joystick position mode, path following), per-tick replanning
/// made the instantaneous acceleration chatter at +/- the limit.
pub const FF_ACCEL_LOOKAHEAD_S: f32 = 0.02;

/// XY tracking error (m) beyond which the position trajectory restarts from the
/// estimate. Deriving it as POS_MAX / POS_K (where the position feedback saturates)
/// gives 3.75 cm with the lowered linear MAX, which
/// restarted the trajectory (a visible snap) during ordinary joystick moves.
pub const TRAJ_RESET_ERROR_XY: f32 = 0.10;

/// Fraction of the feasible acceleration planners may use (rest is feedback headroom).
/// 0.9 with the identified efficiency (0.75): same time-to-target as 0.8 with the
/// optimistic 0.85, with ~25% less tracking error.
pub const FEASIBLE_ACCEL_MARGIN: f32 = 0.9;
/// Floor for the planned linear acceleration (m/s^2) so a fully derated robot still moves.
pub const MIN_PLANNED_ACCEL_LINEAR: f32 = 0.3;

/// Maximum magnitude of the body-level acceleration output [linear (m/s²), angular (rad/s²)].
/// The feed-forward output acceleration (local frame, friction and efficiency
/// applied) is clamped per axis to these limits before conversion to wheel torques.
/// Prevents runaway current commands from large errors.
pub const BODY_ACCEL_CLAMP_LINEAR: f32 = 20.0; // m/s²
pub const BODY_ACCEL_CLAMP_ANGULAR: f32 = 100.0; // rad/s²

/// Maximum magnitude of the body-level velocity output [linear (m/s), angular (rad/s)].
/// Clamped before conversion to wheel velocity setpoints.
pub const BODY_VEL_CLAMP_LINEAR: f32 = 10.0; // m/s
pub const BODY_VEL_CLAMP_ANGULAR: f32 = 5.0 * core::f32::consts::TAU; // rad/s (5 RPS), approx. 31.5 rad/s

/// IMU gyroscope full-scale ceiling (2000 deg/s range).
/// BODY_VEL_CLAMP_ANGULAR must stay below this — the KF cannot observe angular
/// velocities beyond this limit, so the state estimate would saturate and drift.
const IMU_GYRO_MAX_RAD_S: f32 = 2000.0 * core::f32::consts::PI / 180.0;
const _: () = assert!(
    BODY_VEL_CLAMP_ANGULAR <= IMU_GYRO_MAX_RAD_S,
    "BODY_VEL_CLAMP_ANGULAR exceeds IMU gyroscope maximum (2000 deg/s)"
);

/// Maximum linear speed (m/s) applied during SSL stop state.
/// Set below the 1.5 m/s rule limit to provide a safety buffer.
/// Applied after control policy output so feedback loops cannot overshoot.
pub const STOP_STATE_LINEAR_SPEED_LIMIT: f32 = 1.25; // m/s (SSL rule limit: 1.5 m/s)

/// Active brake controller parameters (halt and emergency-stop states).
/// Uses raw encoder velocity only — no KF state — so it is robust against
/// state estimator divergence.
///
/// Per-wheel braking current (A): I = clamp(-BRAKE_KP * ω, ±BRAKE_MAX_CURRENT_A)
///
/// Kp derivation: BRAKE_MAX_CURRENT_A / ω_expected_max, targeting current
/// saturation at the top of the expected play-speed range. With 1.0 A and
/// ~100 rad/s typical motor-shaft speed at play speed: Kp ≈ 0.01 A/(rad/s).
///
/// BRAKE_ANTI_JITTER_RADS: output is linearly scaled to zero below this
/// threshold (via PidController anti-jitter) to avoid fighting encoder
/// quantization noise near rest.
///
/// BRAKE_MAX_CURRENT_A must stay below the firmware's wheel current safety clamp (5 A).
pub const BRAKE_KP: f32 = 0.01; // A / (rad/s)
pub const BRAKE_ANTI_JITTER_RADS: f32 = 5.0; // rad/s
pub const BRAKE_MAX_CURRENT_A: f32 = 1.0; // A

/// Trajectory divergence recovery: per-wheel speed (rad/s) below which all
/// wheels are considered stopped, and the number of consecutive ticks they must
/// stay below it for active braking to be "finished" (1 kHz, 1 tick = 1 ms).
/// Once stopped, the controller resets and resumes from the fresh state estimate.
pub const TRACKING_DIVERGENCE_RECOVERY_REST_WHEEL_VEL: f32 = 50.0; // rad/s
pub const TRACKING_DIVERGENCE_RECOVERY_REST_TICKS: u32 = 1;
