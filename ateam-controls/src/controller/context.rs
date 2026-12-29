//! The controller state. Plain data grouped by stage; the stages that change it are
//! free functions (`controller::control_update`, `controller::tracking`, the maneuvers).
//! The only methods are construction, resets and the parameter getters and setters.

use crate::controller::encoder_model::{EncoderModel, EncoderModelParams};
use crate::controller::tracking::{TrackingDebug, TrackingParams};
use crate::controller::{MotorMode, OutputDebug};
use crate::maneuvers::brake::BrakeParams;
use crate::maneuvers::global_position::GlobalPositionParams;
use crate::maneuvers::{COMMAND_KEY_LEN, ManeuverParams};
use crate::robot_model::{RobotModel, RobotPhysicalParams};
use crate::state_estimation::{
    BufferedEKF, BufferedEKFParams, Odometer, OdometerParams, StateEstimator, VisionFilter,
    VisionFilterParams,
};
use crate::state_estimation::{
    DEFAULT_EKF_BUFF_LEN, DEFAULT_VISION_BUFF_LEN, EKF_MEAS_LEN, EKF_STATE_LEN,
    IMU_ACCEL_LPF_CUTOFF_HZ, IMU_ACCEL_SAMPLE_RATE_HZ,
};
use crate::trajectory::TrackedTrajectory;
use crate::trajectory::position::DEFAULT_MAX_VEL_LINEAR;
use crate::{Vector2f, Vector3f, Vector4f, Vector6f, sqrtf};
use nalgebra::{SMatrix, SVector};

/// Longest command timeout settable over the radio (s).
const MAX_COMMAND_TIMEOUT_S: f32 = 5.0;

/// Limits enforced on every maneuver that plans and tracks with `controller::tracking`:
/// in trajectory planning and again in the output stage (which includes the feedback).
/// Set by the caller every tick.
#[derive(Copy, Clone, Default)]
pub struct HardLimits {
    /// Linear speed limit (m/s), e.g. the SSL stop state limit.
    pub linear_speed: Option<f32>,
}

/// State estimate of the current tick (and the measured wheel velocities).
#[derive(Copy, Clone, Default)]
pub struct StateEstimate {
    /// Global position and velocity [x, y, theta, vx, vy, w].
    pub state: Vector6f,
    /// Velocity in the robot's local frame [vx, vy, w].
    pub vel_local: Vector3f,
    /// IMU input the estimator used, accelerometer bias removed: [accel_x, accel_y, gyro_w].
    pub imu_input: Vector3f,
    /// EKF buffer-horizon state: global position, then velocity in the robot's local frame.
    pub buffered: Vector6f,
    /// Measured wheel velocities (rad/s).
    pub wheel_vel: Vector4f,
}

/// Trajectory tracking state (`controller::tracking`).
#[derive(Default)]
pub struct TrackingState {
    /// Active trajectory. t=0 is always "now" (advanced every tracked tick).
    pub trajectory: Option<TrackedTrajectory>,
    /// Key of the last command a trajectory was planned for (see `maneuvers::command_key`).
    pub prev_cmd: Option<[f32; COMMAND_KEY_LEN]>,
    /// The trajectory is driven open loop: its state is not corrected toward the estimate,
    /// so it is excluded from divergence detection and not used to seed closed-loop tracking.
    pub open_loop: bool,
    /// Previous tick's reference XY position (global), checked against the estimate for
    /// the trajectory restart.
    pub last_ref_pos_xy: Option<Vector2f>,
    /// Previous tick's reference angular velocity, for the angular reference acceleration.
    pub last_ref_vel_w: Option<f32>,
    /// XY acceleration of the trajectory at the end of the previous tick, used as this
    /// tick's reference XY acceleration.
    pub next_ref_accel_xy: Option<Vector2f>,
    /// Stage values of the current tick (test instrumentation).
    pub debug: TrackingDebug,
}

/// Output stage state and the outputs of the current tick.
pub struct OutputState {
    /// Encoder model the local XY velocity command is pre-compensated with.
    pub enc_model: EncoderModel,
    /// Slope-limited feed-forward wheel current (A), the slope limiter's state.
    pub ff_current: Vector4f,
    /// Body velocity output (local frame, after the limits).
    pub body_vel: Vector3f,
    /// Body acceleration output (local frame).
    pub body_accel: Vector3f,
    /// Local-frame body acceleration the slope-limited wheel torques produce.
    pub accel_u_local: Vector3f,
    /// The body velocity output was clamped this tick.
    pub vel_clamped: bool,
    /// A feed-forward wheel current was clamped this tick.
    pub ff_clamped: bool,
    /// Motor mode and wheel setpoints of the tick (velocity rad/s, current A).
    pub mode: MotorMode,
    pub wheel_vel: Vector4f,
    pub wheel_current: Vector4f,
    /// Stage values of the current tick (test instrumentation).
    pub debug: OutputDebug,
}

/// Controller parameters settable at runtime (the radio parameters), grouped by the
/// module that uses them; each module holds its defaults.
#[derive(Clone, Copy, Debug)]
pub struct ControlParams {
    pub tracking: TrackingParams,
    pub encoder_model: EncoderModelParams,
    pub brake: BrakeParams,
    pub global_position: GlobalPositionParams,
    pub maneuver: ManeuverParams,
    /// IMU X/Y acceleration low-pass cutoff (Hz), applied by the IMU driver.
    pub imu_accel_lpf_cutoff_hz: f32,
}

impl Default for ControlParams {
    fn default() -> Self {
        Self {
            tracking: TrackingParams::default(),
            encoder_model: EncoderModelParams::default(),
            brake: BrakeParams::default(),
            global_position: GlobalPositionParams::default(),
            maneuver: ManeuverParams::default(),
            imu_accel_lpf_cutoff_hz: IMU_ACCEL_LPF_CUTOFF_HZ,
        }
    }
}

pub struct ControlContext {
    /// Control period (s).
    pub dt: f32,
    pub params: ControlParams,
    pub robot_model: RobotModel,
    pub state_estimator: StateEstimator<DEFAULT_EKF_BUFF_LEN, DEFAULT_VISION_BUFF_LEN>,
    pub hard_limits: HardLimits,
    pub estimate: StateEstimate,
    pub tracking: TrackingState,
    pub output: OutputState,
    /// Stage bypass mask (`stage_bypass::*`), settable only in `stage-test` builds.
    pub stage_bypass: u32,
}

impl ControlContext {
    pub fn new(dt: f32) -> Self {
        let params = ControlParams::default();
        Self {
            dt,
            robot_model: RobotModel::new(RobotPhysicalParams::default())
                .expect("Failed to create RobotModel, check that parameters are valid"),
            state_estimator:
                StateEstimator::<DEFAULT_EKF_BUFF_LEN, DEFAULT_VISION_BUFF_LEN>::default(),
            hard_limits: HardLimits::default(),
            estimate: StateEstimate::default(),
            tracking: TrackingState::default(),
            output: OutputState {
                enc_model: EncoderModel::new(dt, params.encoder_model),
                ff_current: Vector4f::zeros(),
                body_vel: Vector3f::zeros(),
                body_accel: Vector3f::zeros(),
                accel_u_local: Vector3f::zeros(),
                vel_clamped: false,
                ff_clamped: false,
                mode: MotorMode::Off,
                wheel_vel: Vector4f::zeros(),
                wheel_current: Vector4f::zeros(),
                debug: OutputDebug::default(),
            },
            stage_bypass: 0,
            params,
        }
    }

    /// Reset the estimator, the trajectory and the output stage.
    pub fn reset(&mut self) {
        self.state_estimator
            .init(SVector::<f32, 3>::zeros(), SVector::<f32, 3>::zeros());
        self.reset_trajectory();
        self.reset_output();
    }

    /// Clear the trajectory, command history and previous reference without touching
    /// the estimator, so the next tracked maneuver plans from the current estimate.
    pub fn reset_trajectory(&mut self) {
        self.tracking = TrackingState::default();
    }

    /// Reset the output stage state (slope limiter, encoder model, outputs).
    pub fn reset_output(&mut self) {
        let p = &self.params;
        let o = &mut self.output;
        o.enc_model = EncoderModel::new(self.dt, p.encoder_model);
        o.ff_current = Vector4f::zeros();
        o.body_vel = Vector3f::zeros();
        o.body_accel = Vector3f::zeros();
        o.accel_u_local = Vector3f::zeros();
        o.vel_clamped = false;
        o.ff_clamped = false;
    }

    /// Whether stage `bit` is bypassed. Always false outside `stage-test` builds.
    #[inline(always)]
    pub fn bypassed(&self, bit: u32) -> bool {
        cfg!(feature = "stage-test") && (self.stage_bypass & bit) != 0
    }

    // -----------------------------------------------------------------------
    // Parameters. Each group has a getter and a setter taking the same values. A
    // setter validates the values and returns false (values unchanged) when they are
    // invalid. Reset the controller after a write.
    // -----------------------------------------------------------------------

    /// [alpha (rad), beta (rad), wheel distance (m), wheel radius (m)]
    pub fn phys_wheel(&self) -> [f32; 4] {
        let p = self.robot_model.get_params();
        [p.alpha_rad, p.beta_rad, p.l_m, p.r_m]
    }

    pub fn set_phys_wheel(&mut self, v: [f32; 4]) -> bool {
        let mut p = self.robot_model.get_params();
        [p.alpha_rad, p.beta_rad, p.l_m, p.r_m] = v;
        self.robot_model.update_params(p).is_ok()
    }

    /// [mass (kg), moment of inertia about z (kg m^2)]
    pub fn phys_inertia(&self) -> [f32; 2] {
        let p = self.robot_model.get_params();
        [p.mass_kg, p.iz_kgm2]
    }

    pub fn set_phys_inertia(&mut self, v: [f32; 2]) -> bool {
        let mut p = self.robot_model.get_params();
        [p.mass_kg, p.iz_kgm2] = v;
        self.robot_model.update_params(p).is_ok()
    }

    /// Motor torque constant (N m / A).
    pub fn phys_motor_torque_constant(&self) -> f32 {
        self.robot_model.get_params().motor_torque_constant_nmpa
    }

    pub fn set_phys_motor_torque_constant(&mut self, v: f32) -> bool {
        let mut p = self.robot_model.get_params();
        p.motor_torque_constant_nmpa = v;
        self.robot_model.update_params(p).is_ok()
    }

    /// [Coulomb xy (N), Coulomb w (N m), viscous xy (N s/m), viscous w (N m s/rad)]
    pub fn friction_model(&self) -> [f32; 4] {
        let p = self.robot_model.get_params();
        [
            p.coulomb_xy_n,
            p.coulomb_w_nm,
            p.viscous_xy_nspm,
            p.viscous_w_nmsprad,
        ]
    }

    pub fn set_friction_model(&mut self, v: [f32; 4]) -> bool {
        let mut p = self.robot_model.get_params();
        [
            p.coulomb_xy_n,
            p.coulomb_w_nm,
            p.viscous_xy_nspm,
            p.viscous_w_nmsprad,
        ] = v;
        self.robot_model.update_params(p).is_ok()
    }

    /// Output efficiency [xy, w].
    pub fn efficiency(&self) -> [f32; 2] {
        let p = self.robot_model.get_params();
        [p.efficiency_xy, p.efficiency_w]
    }

    pub fn set_efficiency(&mut self, v: [f32; 2]) -> bool {
        let mut p = self.robot_model.get_params();
        [p.efficiency_xy, p.efficiency_w] = v;
        self.robot_model.update_params(p).is_ok()
    }

    /// EKF process noise std [position linear, position angular, velocity linear].
    pub fn ekf_process_std(&self) -> [f32; 3] {
        // Q diag = [pos_lin, pos_lin, pos_ang, vel_lin, vel_lin] (variances)
        let q = self.state_estimator.ekf.get_params().q;
        [sqrtf(q[(0, 0)]), sqrtf(q[(2, 2)]), sqrtf(q[(3, 3)])]
    }

    pub fn set_ekf_process_std(&mut self, v: [f32; 3]) -> bool {
        if !positive(&v) {
            return false;
        }
        let mut ekf = self.state_estimator.ekf.get_params();
        ekf.q = SMatrix::<f32, EKF_STATE_LEN, EKF_STATE_LEN>::from_diagonal(&SVector::<
            f32,
            EKF_STATE_LEN,
        >::from([
            v[0] * v[0],
            v[0] * v[0],
            v[1] * v[1],
            v[2] * v[2],
            v[2] * v[2],
        ]));
        self.rebuild_state_estimator(ekf, self.vision_params(), self.odometer_params())
    }

    /// EKF measurement noise std [vision linear, vision angular, zero-velocity update].
    pub fn ekf_measurement_std(&self) -> [f32; 3] {
        // R diag = [vision_lin, vision_lin, vision_ang] (variances)
        let ekf = self.state_estimator.ekf.get_params();
        [
            sqrtf(ekf.r[(0, 0)]),
            sqrtf(ekf.r[(2, 2)]),
            sqrtf(ekf.zupt_var),
        ]
    }

    pub fn set_ekf_measurement_std(&mut self, v: [f32; 3]) -> bool {
        if !positive(&v) {
            return false;
        }
        let mut ekf = self.state_estimator.ekf.get_params();
        ekf.r =
            SMatrix::<f32, EKF_MEAS_LEN, EKF_MEAS_LEN>::from_diagonal(
                &SVector::<f32, EKF_MEAS_LEN>::from([v[0] * v[0], v[0] * v[0], v[1] * v[1]]),
            );
        ekf.zupt_var = v[2] * v[2];
        self.rebuild_state_estimator(ekf, self.vision_params(), self.odometer_params())
    }

    /// [EKF delay (s, whole control ticks), correction coefficient]
    pub fn ekf_delay(&self) -> [f32; 2] {
        let ekf = self.state_estimator.ekf.get_params();
        [ekf.ekf_delay_us as f32 * 1e-6, ekf.corr_coef]
    }

    pub fn set_ekf_delay(&mut self, v: [f32; 2]) -> bool {
        if !positive(&v) {
            return false;
        }
        let mut ekf = self.state_estimator.ekf.get_params();
        let ticks = libm::roundf(v[0] * 1e6 / ekf.dt_us as f32) as u32;
        ekf.ekf_delay_us = ticks * ekf.dt_us;
        ekf.corr_coef = v[1];
        self.rebuild_state_estimator(ekf, self.vision_params(), self.odometer_params())
    }

    /// [accelerometer low-pass cutoff (Hz), bias learning max gyro rate (rad/s),
    /// bias learning time constant (s)]
    pub fn imu_accel(&self) -> [f32; 3] {
        let se = self.state_estimator.params;
        [
            self.params.imu_accel_lpf_cutoff_hz,
            se.accel_bias_max_gyro_radps,
            se.accel_bias_tau_s,
        ]
    }

    pub fn set_imu_accel(&mut self, v: [f32; 3]) -> bool {
        if !positive(&v) || v[0] >= 0.5 * IMU_ACCEL_SAMPLE_RATE_HZ {
            return false;
        }
        self.params.imu_accel_lpf_cutoff_hz = v[0];
        self.state_estimator.params.accel_bias_max_gyro_radps = v[1];
        self.state_estimator.params.accel_bias_tau_s = v[2];
        true
    }

    /// [vision min latency (s), vision max age (s)]
    pub fn vision_timing(&self) -> [f32; 2] {
        let vision = self.vision_params();
        [
            vision.min_latency_us as f32 * 1e-6,
            vision.max_age_acceptance_us as f32 * 1e-6,
        ]
    }

    pub fn set_vision_timing(&mut self, v: [f32; 2]) -> bool {
        if !non_negative(&v) {
            return false;
        }
        // the gate radius slack is kept, its base follows the max age
        let mut vision = self.vision_params();
        let slack = vision_accept_radius_slack(&vision);
        vision.min_latency_us = us(v[0]);
        vision.max_age_acceptance_us = us(v[1]);
        vision.accept_radius_base_m = DEFAULT_MAX_VEL_LINEAR * v[1] + slack;
        self.rebuild_state_estimator(
            self.state_estimator.ekf.get_params(),
            vision,
            self.odometer_params(),
        )
    }

    /// [seed samples, accept std (m), accept radius slack (m), accept radius rate (m/s),
    /// inactive threshold (s)]
    pub fn vision_gate(&self) -> [f32; 5] {
        let vision = self.vision_params();
        [
            vision.seed_samples as f32,
            sqrtf(vision.accept_variance_m2),
            vision_accept_radius_slack(&vision),
            vision.accept_radius_rate_mps,
            vision.inactive_threshold_us as f32 * 1e-6,
        ]
    }

    pub fn set_vision_gate(&mut self, v: [f32; 5]) -> bool {
        if !non_negative(&v) || v[0] < 1.0 {
            return false;
        }
        let mut vision = self.vision_params();
        vision.seed_samples = (libm::roundf(v[0]) as usize).min(DEFAULT_VISION_BUFF_LEN);
        vision.accept_variance_m2 = v[1] * v[1];
        vision.accept_radius_base_m =
            DEFAULT_MAX_VEL_LINEAR * vision.max_age_acceptance_us as f32 * 1e-6 + v[2];
        vision.accept_radius_rate_mps = v[3];
        vision.inactive_threshold_us = us(v[4]);
        self.rebuild_state_estimator(
            self.state_estimator.ekf.get_params(),
            vision,
            self.odometer_params(),
        )
    }

    /// Encoder standstill thresholds [linear (m/s), angular (rad/s)].
    pub fn enc_standstill(&self) -> [f32; 2] {
        [
            self.state_estimator.params.encoder_standstill_mps,
            self.odometer_params().encoder_standstill_w_radps,
        ]
    }

    pub fn set_enc_standstill(&mut self, v: [f32; 2]) -> bool {
        if !non_negative(&v) {
            return false;
        }
        self.state_estimator.params.encoder_standstill_mps = v[0];
        let mut odometer = self.odometer_params();
        odometer.encoder_standstill_w_radps = v[1];
        self.state_estimator.odometer = Odometer::new(odometer);
        true
    }

    /// Encoder model [K x, K y, T x, T y].
    pub fn enc_model(&self) -> [f32; 4] {
        let p = &self.params;
        [
            p.encoder_model.k[0],
            p.encoder_model.k[1],
            p.encoder_model.t[0],
            p.encoder_model.t[1],
        ]
    }

    pub fn set_enc_model(&mut self, v: [f32; 4]) -> bool {
        if !positive(&v[0..2]) || !non_negative(&v[2..4]) {
            return false;
        }
        self.params.encoder_model.k = [v[0], v[1]];
        self.params.encoder_model.t = [v[2], v[3]];
        true
    }

    /// Position feedback [K xy, K w, MAX xy, MAX w, ANTI_JITTER xy, ANTI_JITTER w, VEL_K w].
    pub fn fb_pos(&self) -> [f32; 7] {
        let (xy, w) = (
            self.params.tracking.pos_fb_xy,
            self.params.tracking.pos_fb_w,
        );
        [xy[0], w[0], xy[1], w[1], xy[2], w[2], w[3]]
    }

    pub fn set_fb_pos(&mut self, v: [f32; 7]) -> bool {
        if !non_negative(&v) {
            return false;
        }
        self.params.tracking.pos_fb_xy = Vector3f::new(v[0], v[2], v[4]);
        self.params.tracking.pos_fb_w = Vector4f::new(v[1], v[3], v[5], v[6]);
        true
    }

    /// Feed-forward wheel current slope limit (A/s).
    pub fn ff_wheel_current_slope_limit(&self) -> f32 {
        self.params.tracking.wheel_current_slope_limit_a_per_s
    }

    pub fn set_ff_wheel_current_slope_limit(&mut self, v: f32) -> bool {
        positive(&[v]) && {
            self.params.tracking.wheel_current_slope_limit_a_per_s = v;
            true
        }
    }

    /// Centripetal acceleration limit for position moves (m/s^2).
    pub fn max_centripetal_acc(&self) -> f32 {
        self.params.global_position.max_centripetal_acc
    }

    pub fn set_max_centripetal_acc(&mut self, v: f32) -> bool {
        positive(&[v]) && {
            self.params.global_position.max_centripetal_acc = v;
            true
        }
    }

    /// Bang-bang X/Y time sync angle precision (rad).
    pub fn traj_xy_sync(&self) -> f32 {
        self.params.global_position.xy_sync_angle_precision
    }

    pub fn set_traj_xy_sync(&mut self, v: f32) -> bool {
        non_negative(&[v]) && {
            self.params.global_position.xy_sync_angle_precision = v;
            true
        }
    }

    /// Heading target filter [time constant (s), jump that bypasses it (rad)].
    pub fn heading_target_filter(&self) -> [f32; 2] {
        [
            self.params.global_position.heading_target_tau_s,
            self.params.global_position.heading_target_jump_rad,
        ]
    }

    pub fn set_heading_target_filter(&mut self, v: [f32; 2]) -> bool {
        if !positive(&v[0..1]) || !non_negative(&v[1..2]) {
            return false;
        }
        self.params.global_position.heading_target_tau_s = v[0];
        self.params.global_position.heading_target_jump_rad = v[1];
        true
    }

    /// Body velocity limits [linear clamp (m/s), angular clamp (rad/s), stop state
    /// linear speed (m/s)].
    pub fn body_vel_limit(&self) -> [f32; 3] {
        let p = &self.params;
        [
            p.tracking.body_vel_clamp_linear,
            p.tracking.body_vel_clamp_angular,
            p.tracking.stop_state_linear_speed_limit,
        ]
    }

    pub fn set_body_vel_limit(&mut self, v: [f32; 3]) -> bool {
        if !positive(&v) {
            return false;
        }
        self.params.tracking.body_vel_clamp_linear = v[0];
        self.params.tracking.body_vel_clamp_angular = v[1];
        self.params.tracking.stop_state_linear_speed_limit = v[2];
        true
    }

    /// Active brake [Kp (A/(rad/s)), anti-jitter (rad/s), max current (A)].
    pub fn active_brake(&self) -> [f32; 3] {
        let p = &self.params;
        [p.brake.kp, p.brake.anti_jitter_rads, p.brake.max_current_a]
    }

    pub fn set_active_brake(&mut self, v: [f32; 3]) -> bool {
        if !non_negative(&v) {
            return false;
        }
        self.params.brake.kp = v[0];
        self.params.brake.anti_jitter_rads = v[1];
        self.params.brake.max_current_a = v[2];
        true
    }

    /// Tracking divergence thresholds [pos linear (m), pos angular (rad), vel linear
    /// (m/s), vel angular (rad/s)].
    pub fn tracking_divergence_threshold(&self) -> [f32; 4] {
        self.params.tracking.divergence_thresh.into()
    }

    pub fn set_tracking_divergence_threshold(&mut self, v: [f32; 4]) -> bool {
        positive(&v) && {
            self.params.tracking.divergence_thresh = Vector4f::from(v);
            true
        }
    }

    /// Brake to rest: [wheel speed at rest (rad/s), ticks at rest]
    pub fn brake_rest(&self) -> [f32; 2] {
        [
            self.params.brake.rest_wheel_vel_radps,
            self.params.brake.rest_ticks as f32,
        ]
    }

    pub fn set_brake_rest(&mut self, v: [f32; 2]) -> bool {
        if !non_negative(&v) || v[1] < 1.0 {
            return false;
        }
        self.params.brake.rest_wheel_vel_radps = v[0];
        self.params.brake.rest_ticks = libm::roundf(v[1]) as u32;
        true
    }

    /// Time without a command before the robot brakes to rest and turns its motors off (s).
    pub fn command_timeout(&self) -> f32 {
        self.params.maneuver.command_timeout_s
    }

    pub fn set_command_timeout(&mut self, v: f32) -> bool {
        // bounded: this is the lockout when the radio link is lost
        positive(&[v]) && v <= MAX_COMMAND_TIMEOUT_S && {
            self.params.maneuver.command_timeout_s = v;
            true
        }
    }

    /// Stage bypass mask (`stage_bypass::*`, `stage-test` builds).
    #[cfg(feature = "stage-test")]
    pub fn set_stage_bypass(&mut self, v: f32) -> bool {
        (0.0..=255.0).contains(&v) && {
            self.stage_bypass = v as u32;
            log_warn!("STAGE TEST: bypass mask {=u32:#x}", self.stage_bypass);
            true
        }
    }

    fn vision_params(&self) -> VisionFilterParams {
        self.state_estimator.vision_filter.get_params()
    }

    fn odometer_params(&self) -> OdometerParams {
        self.state_estimator.odometer.get_params()
    }

    /// Replace the state estimator with one built from these parameters if they are
    /// consistent (the EKF delay is a whole number of ticks, fits the buffer and covers
    /// the vision max age). Returns false (estimator unchanged) otherwise.
    fn rebuild_state_estimator(
        &mut self,
        ekf: BufferedEKFParams,
        vision: VisionFilterParams,
        odometer: OdometerParams,
    ) -> bool {
        let delay_ticks = ekf.ekf_delay_us.checked_div(ekf.dt_us).unwrap_or(0);
        let valid = ekf.dt_us > 0
            && ekf.ekf_delay_us.is_multiple_of(ekf.dt_us)
            && delay_ticks >= 1
            && (delay_ticks as usize) < DEFAULT_EKF_BUFF_LEN - 1
            && ekf.corr_coef > 0.0
            && ekf.ekf_delay_us as u64 >= vision.max_age_acceptance_us;
        if !valid {
            log_warn!("rejected an inconsistent state estimator configuration");
            return false;
        }
        let estimator_params = self.state_estimator.params;
        let mut state_estimator = StateEstimator::new(
            BufferedEKF::new(ekf, SVector::<f32, 3>::zeros(), SVector::<f32, 3>::zeros()),
            VisionFilter::new(vision),
            Odometer::new(odometer),
        );
        state_estimator.params = estimator_params;
        self.state_estimator = state_estimator;
        true
    }
}

/// Stage bypass bits for on-robot stage isolation tests. Only settable in
/// `stage-test` builds (see `ControlContext::stage_bypass`); always clear otherwise.
pub mod stage_bypass {
    /// Wheel speed setpoint straight from the commanded velocity (no encoder model).
    pub const ENC_MODEL: u32 = 1 << 0;
    /// No acceleration feed-forward current.
    pub const ACCEL_FF: u32 = 1 << 1;
    /// No friction feed-forward current.
    pub const FRICTION_FF: u32 = 1 << 2;
    /// No half-period rotation compensation of the outputs.
    pub const ROT_COMP: u32 = 1 << 3;
    /// No XY position feedback.
    pub const XY_FB: u32 = 1 << 4;
    /// No angular position or rate feedback.
    pub const W_FB: u32 = 1 << 5;
    /// Anti-jitter scales held at 1.
    pub const ANTI_JITTER: u32 = 1 << 6;
    /// No wheel current slope limit.
    pub const SLOPE_LIMIT: u32 = 1 << 7;
}

fn positive(v: &[f32]) -> bool {
    v.iter().all(|x| x.is_finite() && *x > 0.0)
}

fn non_negative(v: &[f32]) -> bool {
    v.iter().all(|x| x.is_finite() && *x >= 0.0)
}

fn us(s: f32) -> u64 {
    libm::roundf(s * 1e6) as u64
}

/// Vision gate radius slack: the part of the base radius above max linear velocity
/// times the max vision age.
fn vision_accept_radius_slack(vision: &VisionFilterParams) -> f32 {
    vision.accept_radius_base_m
        - DEFAULT_MAX_VEL_LINEAR * vision.max_age_acceptance_us as f32 * 1e-6
}
