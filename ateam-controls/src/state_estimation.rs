#![allow(unused)]
use core::f32::consts::PI;
use libm::{cosf, fabsf, roundf, sinf};
use nalgebra::{Rotation2, SMatrix, SVector};

use crate::ControlsError;
use crate::controller::DEFAULT_CONTROL_DT_US;
use crate::trajectory::position::DEFAULT_MAX_VEL_LINEAR;

/// -3 dB cutoff of the firmware low-pass filter on the X and Y accelerations,
/// rejecting motor and wheel vibration before the state estimator uses them.
pub const IMU_ACCEL_LPF_CUTOFF_HZ: f32 = 40.0;
/// Sample rate (Hz) of the firmware accel low-pass filter: the IMU output data
/// rate (the control board checks its IMU configuration against it).
pub const IMU_ACCEL_SAMPLE_RATE_HZ: f32 = 1600.0;
/// IMU gyroscope full-scale range (2000 deg/s).
pub const IMU_GYRO_MAX_RAD_S: f32 = 2000.0 * core::f32::consts::PI / 180.0;

// Defines how far back in time the EKF should run within the buffered EKF
pub const DEFAULT_EKF_BUFF_LEN: usize = 192;
pub const EKF_STATE_LEN: usize = 5;
pub const EKF_INPUT_LEN: usize = 3;
pub const EKF_MEAS_LEN: usize = 3;
// Vision is ~0.2 mm / 0.09 deg std at rest on our field; these also absorb motion blur
// and timing jitter. Real-time estimate vs vision while moving (Nov 13, robot 2):
// 50 mm / 0.1 rad 7.6 mm, 10 mm / 0.03 rad 5.4 mm, 3 mm / 0.01 rad 5.3 mm / 0.36 deg;
// no change in command jitter. Kept at 10 mm for noisier multi-camera vision.
const DEFAULT_EKF_VISION_VAR_M: f32 = 0.01 * 0.01;
const DEFAULT_EKF_VISION_VAR_RAD: f32 = 0.01 * 0.01;
// Defines the measurement covariance matrix for the EKF
pub const DEFAULT_EKF_R: SMatrix<f32, EKF_MEAS_LEN, EKF_MEAS_LEN> =
    SMatrix::<f32, EKF_MEAS_LEN, EKF_MEAS_LEN>::new(
        DEFAULT_EKF_VISION_VAR_M,
        0.,
        0.,
        0.,
        DEFAULT_EKF_VISION_VAR_M,
        0.,
        0.,
        0.,
        DEFAULT_EKF_VISION_VAR_RAD,
    );
const EKF_PROC_VAR_M: f32 = 0.001 * 0.001; // m
const EKF_PROC_VAR_RAD: f32 = 0.001 * 0.001; // rad
const EKF_PROC_VAR_MPS: f32 = 0.005 * 0.005; // m/s
// Defines the process covariance matrix for the EKF
pub const DEFAULT_EKF_Q: SMatrix<f32, EKF_STATE_LEN, EKF_STATE_LEN> =
    SMatrix::<f32, EKF_STATE_LEN, EKF_STATE_LEN>::new(
        EKF_PROC_VAR_M,
        0.,
        0.,
        0.,
        0.,
        0.,
        EKF_PROC_VAR_M,
        0.,
        0.,
        0.,
        0.,
        0.,
        EKF_PROC_VAR_RAD,
        0.,
        0.,
        0.,
        0.,
        0.,
        EKF_PROC_VAR_MPS,
        0.,
        0.,
        0.,
        0.,
        0.,
        EKF_PROC_VAR_MPS,
    );
pub const DEFAULT_EKF_CORR_COEF: f32 = 1.0;

pub const DEFAULT_VISION_BUFF_LEN: usize = 256;
// DEFAULT_VISION_ACCEPT_VARIANCE_M2 and DEFAULT_VISION_SEED_SAMPLES control the
// startup stability check: the robot must receive SEED_SAMPLES consecutive
// vision measurements whose positional standard deviation is below the
// threshold before the KF is seeded, implicitly requiring the robot to be
// near-stationary at boot.
pub const DEFAULT_VISION_ACCEPT_VARIANCE_M2: f32 = 0.03 * 0.03; // 3 cm standard deviation
pub const DEFAULT_VISION_SEED_SAMPLES: usize = 20;
// Experimentally measured minimum latency from the time of camera capture to
// the time the robot receives the vision measurement. Used to determine the
// clock skew between the robot and the vision host. This is then used to place
// the vision measurement at the correct instant in the EKF buffer and throw out
// old measurements.
// Includes the camera pipeline before SSL-Vision stamps t_capture: t_capture -> PC
// is only 8-12 ms (+ up to 17 ms for the 60 Hz bridge, + radio), yet the image is
// older. Measured by aligning vision heading, at its EKF placement time, with gyro-
// and encoder-integrated heading during fast rotation (Nov 13, robot 2): 15 ms put
// vision 42 ms late, 87 ms 32 ms early, 97 ms 42 ms early -> 56 ms.
pub const DEFAULT_VISION_MIN_LATENCY_US: u64 = 56_000; // 56 ms
// Applied ages then run ~60-120 ms (30 fps vision, 60 Hz commands)
pub const DEFAULT_VISION_MAX_AGE_ACCEPTANCE_US: u64 = 130_000; // 130 ms
// Timeout to consider vision as "inactive". This may stop the robot if the
// active control mode requires absolute vision positioning.
pub const DEFAULT_VISION_INACTIVE_THRESHOLD_US: u64 = 500_000; // 500 ms
// TODO: Tighten slack with testing
pub const DEFAULT_VISION_STATE_ESTIMATE_ERROR_SLACK_M: f32 = 0.5; // 0.5 m
// DEFAULT_VISION_ACCEPT_RADIUS_BASE_M is derived from the worst-case error between a valid
// vision measurement and the state estimate's dead-reckoned position:
// base_radius = v_max * t_latency + slack
pub const DEFAULT_VISION_ACCEPT_RADIUS_BASE_M: f32 =
    DEFAULT_MAX_VEL_LINEAR * (DEFAULT_VISION_MAX_AGE_ACCEPTANCE_US as f32) * 1e-6
        + DEFAULT_VISION_STATE_ESTIMATE_ERROR_SLACK_M;
// DEFAULT_VISION_ACCEPT_RADIUS_RATE_MPS is the expansion rate for accepting a
// vision measurement as valid after initialization or after vision loss
pub const DEFAULT_VISION_ACCEPT_RADIUS_RATE_MPS: f32 = 2.0; // 2 m/s
// Robot angular velocity threshold measured from encoders to consider the robot at standstill, gyro measurement is used otherwise
pub const DEFAULT_ENCODER_STANDSTILL_RADPS: f32 = 0.01; // 0.01 rad/s
// Robot linear speed threshold measured from encoders to consider the robot at standstill,
// which applies a zero-velocity update (ZUPT) to the EKF
pub const DEFAULT_ENCODER_STANDSTILL_MPS: f32 = 0.005; // 5 mm/s
// Variance of the EKF zero-velocity pseudo-measurement on [vx, vy]
pub const DEFAULT_EKF_ZUPT_VAR_MPS2: f32 = 0.002 * 0.002; // (m/s)^2
// Time constant of the accelerometer [x, y] bias estimate, learned at standstill
pub const DEFAULT_ACCEL_BIAS_TAU_S: f32 = 1.0; // s
// Gyro rate above which the accelerometer bias is not learned (an off-center IMU sees centripetal acceleration)
pub const DEFAULT_ACCEL_BIAS_MAX_GYRO_RADPS: f32 = 0.05; // rad/s

#[derive(Clone, Copy)]
pub struct VisionSample {
    /// x_m, y_m, w_rad
    pub meas: SVector<f32, 3>,
    pub t_capture_host_us: u64,
}

impl Default for VisionSample {
    fn default() -> Self {
        Self {
            meas: SVector::<f32, 3>::zeros(),
            t_capture_host_us: 0,
        }
    }
}

/// Origin of a position measurement fed to the EKF
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum MeasSource {
    Vision,
    Odometry,
}

#[derive(Clone, Copy)]
struct StateFrame {
    /// Dead reckoned state
    x_reck: SVector<f32, EKF_STATE_LEN>,
    /// IMU control input
    u: SVector<f32, EKF_INPUT_LEN>,
    /// Position measurement (vision or odometry)
    z: Option<SVector<f32, EKF_MEAS_LEN>>,
    /// Age of the measurement when it was inserted in microseconds
    z_insert_age: u32,
    /// Origin of the measurement
    z_src: MeasSource,
    /// Robot was at standstill (encoders) during this frame: apply a zero-velocity update
    standstill: bool,
}

impl Default for StateFrame {
    fn default() -> Self {
        StateFrame {
            x_reck: SMatrix::zeros(),
            u: SMatrix::zeros(),
            z: None,
            z_insert_age: 0,
            z_src: MeasSource::Vision,
            standstill: false,
        }
    }
}

#[derive(Clone, Copy)]
pub struct BufferedEKFParams {
    pub dt_us: u32,
    pub ekf_delay_us: u32,
    /// Observation covariance R
    pub r: SMatrix<f32, EKF_MEAS_LEN, EKF_MEAS_LEN>,
    /// Process covariance Q
    pub q: SMatrix<f32, EKF_STATE_LEN, EKF_STATE_LEN>,
    pub corr_coef: f32,
    /// Variance of the zero-velocity pseudo-measurement on [vx, vy] at standstill
    pub zupt_var: f32,
}

impl Default for BufferedEKFParams {
    fn default() -> Self {
        Self {
            dt_us: DEFAULT_CONTROL_DT_US,
            ekf_delay_us: DEFAULT_VISION_MAX_AGE_ACCEPTANCE_US as u32,
            r: DEFAULT_EKF_R,
            q: DEFAULT_EKF_Q,
            corr_coef: DEFAULT_EKF_CORR_COEF,
            zupt_var: DEFAULT_EKF_ZUPT_VAR_MPS2,
        }
    }
}

pub struct BufferedEKF<const L: usize> {
    params: BufferedEKFParams,
    buff: [StateFrame; L],
    idx_ekf: usize,
    idx_reck: usize,
    ekf_delay_frames: usize,
    dt_s: f32,
    /// EKF state
    x_ekf: SVector<f32, EKF_STATE_LEN>,
    /// EKF state estimate covariance
    p_ekf: SMatrix<f32, EKF_STATE_LEN, EKF_STATE_LEN>,
    /// Observation jacobian H
    h: SMatrix<f32, EKF_MEAS_LEN, EKF_STATE_LEN>,
    /// Gain for dead reckoning error correction
    corr_gain: f32,
}

impl<const L: usize> BufferedEKF<L> {
    /// # Arguments
    ///
    /// * `dt_us` - Update period in microseconds. ```tick()``` must be
    ///   called at this interval.
    /// * `ekf_delay_us` - How far in the past to run the EKF, in microseconds.
    ///   Must be a whole multiple of `dt_us`.
    /// * `r` - EKF observation (measurement) covariance matrix `R`.
    /// * `q` - EKF process covariance matrix `Q`.
    /// * `corr_coef` - Sets the dead-reckoning correction time constant as a
    ///   multiple of `ekf_delay_us` (`tau = corr_coef * ekf_delay_us`):
    ///   * `1` - time constant equals the full EKF delay; the dead-reckoned
    ///     state is ~63% corrected after one delay period, and effectively
    ///     fully corrected after ~3 time constants.
    ///   * `> 1` - longer time constant: slower correction, smoother
    ///     dead reckoning.
    ///   * `< 1` - shorter time constant: faster correction, snappier
    ///     convergence.
    ///
    /// # Panics
    ///
    /// Panics if `ekf_delay_us` is not a whole multiple of `dt_us`, if the
    /// resulting delay in frames does not fit in the buffer (`>= L`), or if
    /// `corr_coef` is not greater than `0`.
    pub fn new(
        params: BufferedEKFParams,
        init_pos: SVector<f32, 3>,
        init_vel: SVector<f32, 3>,
    ) -> Self {
        assert!(
            params.ekf_delay_us.is_multiple_of(params.dt_us),
            "EKF delay in microseconds must be a multiple of update period in microseconds"
        );
        assert!(
            params.corr_coef > 0.,
            "Correction coefficient must be greater than 0"
        );
        // The buffer needs to have at least one frame in between the current
        // frame and the ekf (horizon) frame so that it's available in the
        // reckon_predict() step
        let ekf_delay_frames = (params.ekf_delay_us / params.dt_us) as usize;
        assert!(
            ekf_delay_frames < (L - 1),
            "The specified buffer size is too small for the specified EKF delay"
        );
        let dt_s = (params.dt_us as f32) * 1e-6;
        let h = SMatrix::<f32, EKF_MEAS_LEN, EKF_STATE_LEN>::identity();
        let corr_gain = (params.dt_us as f32) / ((params.ekf_delay_us as f32) * params.corr_coef);
        let mut estimator = BufferedEKF {
            params,
            buff: [StateFrame::default(); L],
            idx_ekf: 0,
            idx_reck: 0,
            ekf_delay_frames,
            dt_s,
            x_ekf: SMatrix::zeros(),
            p_ekf: SMatrix::zeros(),
            h,
            corr_gain,
        };
        estimator.init(init_pos, init_vel);

        estimator
    }

    pub fn init(&mut self, init_pos: SVector<f32, 3>, init_vel: SVector<f32, 3>) {
        // Set the entire buffer to 0
        self.buff = [StateFrame::default(); L]; // reset buffer
        // Initialize buffer indices
        self.idx_ekf = 0;
        self.idx_reck = self.ekf_delay_frames;
        // Initialize the state estimate covariance
        self.p_ekf =
            SMatrix::<f32, EKF_STATE_LEN, EKF_STATE_LEN>::from_diagonal(&SVector::<
                f32,
                EKF_STATE_LEN,
            >::from([
                1000.,
                1000.,
                PI * PI,
                25.,
                25.,
            ]));
        // Initialize the EKF state
        self.x_ekf = SVector::<f32, EKF_STATE_LEN>::zeros();
        self.x_ekf.fixed_rows_mut::<3>(0).copy_from(&init_pos); // px, py, pw
        self.x_ekf
            .fixed_rows_mut::<2>(3)
            .copy_from(&init_vel.fixed_rows::<2>(0)); // vx, vy
        // Initialize position and velocity in the current buffer window
        for i in self.idx_ekf..(self.idx_reck + 1) {
            // update dead reckon state
            self.buff[i]
                .x_reck
                .fixed_rows_mut::<3>(0)
                .copy_from(&init_pos); // px, py, pw
            self.buff[i]
                .x_reck
                .fixed_rows_mut::<2>(3)
                .copy_from(&init_vel.fixed_rows::<2>(0)); // vx, vy
            // update input
            self.buff[i]
                .u
                .fixed_rows_mut::<1>(2)
                .copy_from(&init_vel.fixed_rows::<1>(2)); // vw goes into KF input u
        }
    }

    #[allow(clippy::result_unit_err)]
    pub fn tick(
        &mut self,
        u: SVector<f32, EKF_INPUT_LEN>,
        z: Option<SVector<f32, EKF_MEAS_LEN>>,
        z_delay_us: u32, // Microseconds elapsed since the frame that provided this measurement was taken
        z_src: MeasSource,
        standstill: bool, // Robot is at standstill now (applies a zero-velocity update at this frame)
    ) -> Result<(), ()> {
        // Progress buffer indices
        self.idx_ekf = Self::move_idx(self.idx_ekf, 1, true);
        self.idx_reck = Self::move_idx(self.idx_reck, 1, true);
        // Reset the new frame
        self.buff[self.idx_reck] = StateFrame::default();
        self.buff[self.idx_reck].standstill = standstill;

        if let Some(meas) = z {
            self.insert_meas(meas, z_delay_us, z_src);
        }
        self.reckon_predict(u);
        self.ekf_predict();
        self.ekf_update()?;
        self.reckon_correct();
        Ok(())
    }

    pub fn get_pos(&self) -> SVector<f32, 3> {
        // px, py, pw come from dead reckoned state
        let mut pos: SVector<f32, 3> = self.buff[self.idx_reck].x_reck.fixed_rows::<3>(0).into();
        pos[2] = Self::wrap_turns(pos[2]);

        pos
    }

    pub fn get_vel(&self) -> SVector<f32, 3> {
        let frame_reck = &self.buff[self.idx_reck];
        let mut vel = self.get_vel_local();
        // vx, vy rotate local to global
        let vel_xy = Self::rotate_xy(&vel.fixed_rows::<2>(0).into(), frame_reck.x_reck.z);
        vel.fixed_rows_mut::<2>(0).copy_from(&vel_xy);

        vel
    }

    /// Dead-reckoned velocity in the robot's local frame: [vx, vy, vw].
    pub fn get_vel_local(&self) -> SVector<f32, 3> {
        let frame_reck = &self.buff[self.idx_reck];
        let mut vel = SVector::<f32, 3>::zeros();
        // vx, vy come from dead reckoned state (local frame)
        vel.fixed_rows_mut::<2>(0)
            .copy_from(&frame_reck.x_reck.fixed_rows::<2>(3));
        // vw comes from input
        vel[2] = frame_reck.u[2];

        vel
    }

    pub fn get_pos_buff(&self) -> SVector<f32, 3> {
        // px, py, pw come from dead reckoned state
        let mut pos: SVector<f32, 3> = self.x_ekf.fixed_rows::<3>(0).into();
        pos[2] = Self::wrap_turns(pos[2]);

        pos
    }

    pub fn get_vel_buff(&self) -> SVector<f32, 3> {
        let mut vel = self.get_vel_buff_local();
        // vx, vy rotate local to global
        let vel_xy = Self::rotate_xy(&vel.fixed_rows::<2>(0).into(), self.x_ekf.z);
        vel.fixed_rows_mut::<2>(0).copy_from(&vel_xy);

        vel
    }

    /// EKF (buffer horizon) velocity in the robot's local frame: [vx, vy, vw].
    pub fn get_vel_buff_local(&self) -> SVector<f32, 3> {
        let mut vel = SVector::<f32, 3>::zeros();
        // vx, vy come from the EKF state (local frame)
        vel.fixed_rows_mut::<2>(0)
            .copy_from(&self.x_ekf.fixed_rows::<2>(3));
        // vw comes from input
        vel[2] = self.buff[self.idx_ekf].u[2];

        vel
    }

    pub fn get_params(&self) -> BufferedEKFParams {
        self.params
    }

    /// Whether `params` are valid for a buffer of `L` frames: the delay is a whole
    /// number (at least one) of control periods that fits the buffer, and the
    /// correction coefficient is positive.
    pub fn params_valid(params: &BufferedEKFParams) -> bool {
        let delay_frames = params.ekf_delay_us.checked_div(params.dt_us).unwrap_or(0);
        params.dt_us > 0
            && params.ekf_delay_us.is_multiple_of(params.dt_us)
            && delay_frames >= 1
            && (delay_frames as usize) < L - 1
            && params.corr_coef > 0.0
    }

    /// Apply new parameters in place. Noise covariances and the correction coefficient
    /// take effect on the next tick. A changed delay or control period changes the buffer
    /// layout: the buffer is re-seeded from the current estimate (position and velocity
    /// are kept; their covariance restarts). Invalid parameters are rejected
    /// (`InvalidInput`) and nothing changes.
    pub fn set_params(&mut self, params: BufferedEKFParams) -> Result<(), ControlsError> {
        if !Self::params_valid(&params) {
            return Err(ControlsError::InvalidInput);
        }
        let relayout =
            params.ekf_delay_us != self.params.ekf_delay_us || params.dt_us != self.params.dt_us;
        // `init` takes the velocity in the robot frame.
        let (pos, vel) = (self.get_pos(), self.get_vel_local());
        self.params = params;
        self.ekf_delay_frames = (params.ekf_delay_us / params.dt_us) as usize;
        self.dt_s = params.dt_us as f32 * 1e-6;
        self.corr_gain = params.dt_us as f32 / (params.ekf_delay_us as f32 * params.corr_coef);
        if relayout {
            self.init(pos, vel);
        }
        Ok(())
    }

    /// Get the measurement that was applied to the EKF at this instant
    /// Returns:
    ///     None - no measurement was applied
    ///     Some(meas, insert_age, used, src) - the measurement, it's age on
    ///       insert in microseconds, whether it was actually used, and its
    ///       origin
    pub fn applied_measurement(
        &self,
    ) -> Option<(SVector<f32, EKF_MEAS_LEN>, u32, bool, MeasSource)> {
        let frame = &self.buff[self.idx_ekf];
        frame.z.map(|z| {
            (
                z,
                frame.z_insert_age,
                self.meas_should_be_used(frame.z_insert_age),
                frame.z_src,
            )
        })
    }

    fn meas_should_be_used(&self, z_insert_age_us: u32) -> bool {
        z_insert_age_us < self.params.ekf_delay_us
    }

    /// Insert the vision measurement at the correct frame in the past
    fn insert_meas(&mut self, z: SVector<f32, EKF_MEAS_LEN>, z_delay_us: u32, z_src: MeasSource) {
        // How many frames have past since the time-of-capture
        let frames_past = ((z_delay_us + self.params.dt_us / 2) / self.params.dt_us) as usize; // Delay gets rounded to nearest frame
        // clamp it so that it always gets inserted at most on the EKF horizon in the past
        let frames_past = frames_past.min(self.ekf_delay_frames);
        // Get the index in the buffer
        let vision_idx = Self::move_idx(self.idx_reck, frames_past, false);
        // Update that frame with the measurement and its received age
        self.buff[vision_idx].z = Some(z);
        self.buff[vision_idx].z_insert_age = z_delay_us;
        self.buff[vision_idx].z_src = z_src;
    }

    fn reckon_predict(&mut self, u: SVector<f32, EKF_INPUT_LEN>) {
        let idx_prev = Self::move_idx(self.idx_reck, 1, false);
        let x = self.buff[idx_prev].x_reck;
        let x1 = Self::f_xu(x, u, self.dt_s, None);

        self.buff[self.idx_reck].x_reck.copy_from(&x1);
        self.buff[self.idx_reck].u.copy_from(&u);
    }

    fn reckon_correct(&mut self) {
        // Calculate the error between the EKF frame and the reckon frame in the past
        let err = self.buff[self.idx_ekf].x_reck - self.x_ekf;
        // Calculate the correction to apply via the correction gain
        let corr = -self.corr_gain * err;
        // Apply to all frames from now to the EKF frame, working backwards in time
        for i in 0..self.ekf_delay_frames {
            self.buff[Self::move_idx(self.idx_reck, i, false)].x_reck += corr;
        }
    }

    fn ekf_predict(&mut self) {
        let x = self.x_ekf;
        let p = self.p_ekf;
        let u = self.buff[self.idx_ekf].u;
        // F (jacobian evaluated at x, u)
        let mut f = SMatrix::<f32, EKF_STATE_LEN, EKF_STATE_LEN>::zeros();

        // Run state prediction and jacobian evaluation
        let x1 = Self::f_xu(x, u, self.dt_s, Some(&mut f));
        // Update the state covariance
        let p1 = f * p * f.transpose() + self.params.q;

        self.x_ekf.copy_from(&x1);
        self.p_ekf.copy_from(&p1);
    }

    fn ekf_update(&mut self) -> Result<(), ()> {
        let frame = self.buff[self.idx_ekf];
        // Only apply a measurement if it is as recent as the ekf horizon
        let z = frame
            .z
            .filter(|_| self.meas_should_be_used(frame.z_insert_age));
        if let Some(mut z) = z {
            // Unwrap measurement theta
            z[(2, 0)] = Self::unwrap_turns(z[(2, 0)], self.x_ekf[(2, 0)]);
            // Calculate residual
            let y = z - self.x_ekf.xyz();
            // Calculate residual covariance
            let s = self.h * self.p_ekf * self.h.transpose() + self.params.r;
            // Invert the residual covariance
            let s_inv = s.try_inverse().ok_or(())?;
            // Calculate kalman gain
            let k = self.p_ekf * self.h.transpose() * s_inv;
            // Update EKF state
            self.x_ekf += k * y;
            self.p_ekf = (SMatrix::<f32, EKF_STATE_LEN, EKF_STATE_LEN>::identity() - k * self.h)
                * self.p_ekf;
        }

        if frame.standstill {
            self.zupt_update()?;
        }

        Ok(())
    }

    /// Zero-velocity update: at standstill the local [vx, vy] is observed as 0,
    /// removing IMU-integrated velocity drift/bias.
    fn zupt_update(&mut self) -> Result<(), ()> {
        let mut h = SMatrix::<f32, 2, EKF_STATE_LEN>::zeros();
        h[(0, 3)] = 1.0;
        h[(1, 4)] = 1.0;
        let y = -(h * self.x_ekf);
        let s = h * self.p_ekf * h.transpose()
            + SMatrix::<f32, 2, 2>::identity() * self.params.zupt_var;
        let s_inv = s.try_inverse().ok_or(())?;
        let k = self.p_ekf * h.transpose() * s_inv;
        self.x_ekf += k * y;
        self.p_ekf =
            (SMatrix::<f32, EKF_STATE_LEN, EKF_STATE_LEN>::identity() - k * h) * self.p_ekf;
        Ok(())
    }

    fn f_xu(
        x: SVector<f32, EKF_STATE_LEN>,
        u: SVector<f32, EKF_INPUT_LEN>,
        dt: f32,
        jacobian_out: Option<&mut SMatrix<f32, EKF_STATE_LEN, EKF_STATE_LEN>>,
    ) -> SVector<f32, EKF_STATE_LEN> {
        // State vars
        let px = x[(0, 0)]; // global x
        let py = x[(1, 0)]; // global y
        let pw = x[(2, 0)]; // global theta
        let vx = x[(3, 0)]; // local x vel
        let vy = x[(4, 0)]; // local y vel

        // Input vars
        let acc_ax = u[(0, 0)];
        let acc_ay = u[(1, 0)];
        let gyr_vw = u[(2, 0)];

        // Prepare input measurements
        let vw = gyr_vw; // theta velocity taken directly from gyro
        let ax = acc_ax + vy * vw; // account for coriolis/transport term for the rotating local frame
        let ay = acc_ay - vx * vw; // account for coriolis/transport term for the rotating local frame

        // Prepare subexpressions
        let a = pw + 0.5 * dt * vw; // use midpoint theta between current and next frame
        let cosa = cosf(a);
        let sina = sinf(a);
        let dt2 = dt * dt;

        // Compute the jacobian at provided x, u
        if let Some(jac) = jacobian_out {
            let mut f = SMatrix::<f32, EKF_STATE_LEN, EKF_STATE_LEN>::identity();

            f[(0, 2)] =
                -ay * cosa * 0.5 * dt2 - vx * sina * dt - vy * cosa * dt - ax * sina * 0.5 * dt2;
            f[(0, 3)] = cosa * dt + vw * sina * 0.5 * dt2;
            f[(0, 4)] = vw * cosa * 0.5 * dt2 - sina * dt;

            f[(1, 2)] =
                vx * cosa * dt - ay * sina * 0.5 * dt2 - vy * sina * dt + ax * cosa * 0.5 * dt2;
            f[(1, 3)] = sina * dt - vw * cosa * 0.5 * dt2;
            f[(1, 4)] = cosa * dt + vw * sina * 0.5 * dt2;

            f[(3, 4)] = vw * dt;

            f[(4, 3)] = -vw * dt;

            (*jac).copy_from(&f);
        }

        // State update integration
        SVector::<f32, EKF_STATE_LEN>::from([
            px + (cosa * vx - sina * vy) * dt + 0.5 * (cosa * ax - sina * ay) * dt2, // local vel and acc are rotated
            py + (sina * vx + cosa * vy) * dt + 0.5 * (sina * ax + cosa * ay) * dt2, // local vel and acc are rotated
            pw + dt * vw,
            vx + dt * ax,
            vy + dt * ay,
        ])
    }

    fn unwrap_turns(
        a: f32,     // Angle to be unwrapped
        a_ref: f32, // Reference angle to wrap closest to
    ) -> f32 {
        a + roundf((a_ref - a) / (2. * PI)) * 2. * PI
    }

    fn wrap_turns(a: f32) -> f32 {
        let mut a_wrap = (a + PI) % (2. * PI);
        if a_wrap.is_sign_negative() {
            a_wrap += 2. * PI;
        }
        a_wrap - PI
    }

    fn move_idx(
        i: usize,      // base index
        di: usize,     // change in index
        forward: bool, // move forward in the buffer (+time)
    ) -> usize {
        if forward {
            (i + di) % L
        } else {
            (i + L - di) % L
        }
    }

    fn rotate_xy(xy: &SVector<f32, 2>, a: f32) -> SVector<f32, 2> {
        let cosa = cosf(a);
        let sina = sinf(a);
        SVector::<f32, 2>::new(xy.x * cosa - xy.y * sina, xy.x * sina + xy.y * cosa)
    }
}

impl<const L: usize> Default for BufferedEKF<L> {
    fn default() -> Self {
        Self::new(
            BufferedEKFParams::default(),
            SVector::<f32, 3>::zeros(),
            SVector::<f32, 3>::zeros(),
        )
    }
}

pub enum VisionSampleReject {
    MalformedTimestamp,
    OutOfOrder,
    Seeding,
    VarianceThreshold,
    DistanceThreshold,
    AgeThreshold(
        // Measurement values (px, py, pw)
        SVector<f32, EKF_MEAS_LEN>,
        // Measurement age in microseconds
        u64,
    ),
}

pub enum VisionSampleAccept {
    TeleportState,
    UpdateState,
}

pub enum VisionSampleAction {
    None,
    Reject(VisionSampleReject),
    Accept(
        VisionSampleAccept,
        // Measurement values (px, py, pw)
        SVector<f32, EKF_MEAS_LEN>,
        // Measurement age in microseconds
        u64,
    ),
}

#[derive(Clone, Copy)]
struct SeedState {
    seed_samples_ct: usize,
    sum: SVector<f32, 2>,
    sum2: SVector<f32, 2>,
}

impl Default for SeedState {
    fn default() -> Self {
        Self {
            seed_samples_ct: 0,
            sum: SVector::<f32, 2>::zeros(),
            sum2: SVector::<f32, 2>::zeros(),
        }
    }
}

enum VisionFilterState {
    Seeding(SeedState),
    SignalActive,
}

#[derive(Clone, Copy)]
pub struct VisionFilterParams {
    pub dt_us: u32,
    pub accept_radius_base_m: f32,
    pub accept_radius_rate_mps: f32,
    pub accept_variance_m2: f32,
    pub seed_samples: usize,
    pub min_latency_us: u64,
    pub max_age_acceptance_us: u64,
    pub inactive_threshold_us: u64,
}

impl Default for VisionFilterParams {
    fn default() -> Self {
        Self {
            dt_us: DEFAULT_CONTROL_DT_US,
            accept_radius_base_m: DEFAULT_VISION_ACCEPT_RADIUS_BASE_M,
            accept_radius_rate_mps: DEFAULT_VISION_ACCEPT_RADIUS_RATE_MPS,
            accept_variance_m2: DEFAULT_VISION_ACCEPT_VARIANCE_M2,
            seed_samples: DEFAULT_VISION_SEED_SAMPLES,
            min_latency_us: DEFAULT_VISION_MIN_LATENCY_US,
            max_age_acceptance_us: DEFAULT_VISION_MAX_AGE_ACCEPTANCE_US,
            inactive_threshold_us: DEFAULT_VISION_INACTIVE_THRESHOLD_US,
        }
    }
}

pub struct VisionFilter<const L: usize> {
    params: VisionFilterParams,
    state: VisionFilterState,
    /// time delta between calls to ```tick()``` in seconds
    dt_s: f32,
    /// Buffer holding each recent sample's measured clock skew
    meas_skew_buff: [u64; L],
    /// Buffer index of the next open slot in the buffer
    buff_idx: usize,
    /// Flag to indicate that the buffer is full of recent valid samples
    buff_full: bool,
    /// Last sample rx absolute robot time in microseconds
    t_last_sample_us: u64,
    /// Last sample capture absolute vision host time in microseconds
    t_last_sample_host_us: u64,
    /// Last sample accept absolute robot time in microseconds
    t_last_accept_us: u64,
    /// Maximum radius from current state for transition to active signal. Grows with time.
    accept_radius_m: f32,
}

impl<const L: usize> VisionFilter<L> {
    pub fn new(params: VisionFilterParams) -> VisionFilter<L> {
        VisionFilter {
            params,
            state: VisionFilterState::Seeding(SeedState::default()),
            dt_s: params.dt_us as f32 * 1e-6,
            meas_skew_buff: [0; L],
            buff_idx: 0,
            buff_full: false,
            t_last_sample_us: 0,
            t_last_sample_host_us: 0,
            t_last_accept_us: 0,
            accept_radius_m: params.accept_radius_base_m,
        }
    }

    pub fn reset(&mut self) {
        self.reset_buff();
        self.reset_state();
        self.reset_times_and_radius();
    }

    pub fn signal_active(&self) -> bool {
        matches!(self.state, VisionFilterState::SignalActive)
    }

    /// # Arguments
    /// * `t_us` - current absolute robot time in microseconds
    /// * `pos_est` - current position estimate
    /// * `sample` - optional vision sample to feed into the vision filter
    pub fn tick(
        &mut self,
        t_us: u64,
        pos_est: &SVector<f32, 3>,
        sample: Option<&VisionSample>,
    ) -> VisionSampleAction {
        // Default action and accept type
        let mut action = VisionSampleAction::None;

        // Reset on inactivity
        self.check_inactive(t_us);

        // Increase acceptance radius if currently seeding
        if matches!(self.state, VisionFilterState::Seeding(_)) {
            self.accept_radius_m += self.params.accept_radius_rate_mps * self.dt_s;
        }

        // Handle a new sample
        if let Some(new_sample) = sample {
            // Ensure this sample came in order and return early if out of order, throwing this sample out
            if !self.sample_in_order(new_sample) {
                action = VisionSampleAction::Reject(VisionSampleReject::OutOfOrder);
                return action;
            }

            // Update last sample times
            self.t_last_sample_us = t_us;
            self.t_last_sample_host_us = new_sample.t_capture_host_us;

            // Calculate measured clock skew
            // meas_skew = skew - min_latency - jitter_latency
            if (t_us > new_sample.t_capture_host_us) {
                action = VisionSampleAction::Reject(VisionSampleReject::MalformedTimestamp);
                return action;
            }
            let meas_skew = new_sample.t_capture_host_us - t_us;

            // Insert into buffer, update flag when index wraps back to the
            // beginning of the buffer
            self.meas_skew_buff[self.buff_idx] = meas_skew;
            let next_idx = Self::move_idx(self.buff_idx, 1, true);
            if !self.buff_full && next_idx < self.buff_idx {
                self.buff_full = true;
            }
            self.buff_idx = next_idx;

            // Update a currently seeding state
            // note: this action will get overwritten in the signal_active
            // state update below if the seed just completed
            action = self.update_seed_state(new_sample, pos_est);
            let seed_completed = matches!(
                action,
                VisionSampleAction::Accept(VisionSampleAccept::TeleportState, _, _)
            );

            // Update an active signal state, or finish a just-completed seed.
            // The signal only becomes active once the seed sample also passes
            // the age check below.
            if seed_completed || self.signal_active() {
                let sample_age_us = self.estimate_sample_age(t_us, new_sample);
                if sample_age_us < self.params.max_age_acceptance_us {
                    // distance check
                    let dist_m = Self::sample_distance(new_sample, pos_est);
                    // special case if the seed just completed and the sample should be accepted with teleport
                    let accept_type = if seed_completed {
                        VisionSampleAccept::TeleportState
                    } else {
                        VisionSampleAccept::UpdateState
                    };

                    if seed_completed || dist_m < self.accept_radius_m {
                        if seed_completed {
                            // set signal active and shrink acceptance radius back to the base
                            self.state = VisionFilterState::SignalActive;
                            self.accept_radius_m = self.params.accept_radius_base_m;
                        }
                        action =
                            VisionSampleAction::Accept(accept_type, new_sample.meas, sample_age_us);
                        self.t_last_accept_us = t_us;
                    } else {
                        action = VisionSampleAction::Reject(VisionSampleReject::DistanceThreshold);
                    }
                } else {
                    action = VisionSampleAction::Reject(VisionSampleReject::AgeThreshold(
                        new_sample.meas,
                        sample_age_us,
                    ));
                }
            }
        }

        action
    }

    pub fn get_params(&self) -> VisionFilterParams {
        self.params
    }

    /// Apply new parameters in place; they take effect on the next tick. The current
    /// acceptance radius is raised to a larger base radius right away (a smaller one
    /// applies from the next accepted measurement). Seeding and lock are kept.
    pub fn set_params(&mut self, params: VisionFilterParams) {
        self.params = params;
        self.dt_s = params.dt_us as f32 * 1e-6;
        self.accept_radius_m = self.accept_radius_m.max(params.accept_radius_base_m);
    }

    fn reset_buff(&mut self) {
        self.meas_skew_buff = [0; L];
        self.buff_idx = 0;
        self.buff_full = false;
    }

    fn reset_state(&mut self) {
        self.state = VisionFilterState::Seeding(SeedState::default());
    }

    fn reset_times_and_radius(&mut self) {
        self.t_last_sample_us = 0;
        self.t_last_sample_host_us = 0;
        self.t_last_accept_us = 0;
        self.accept_radius_m = self.params.accept_radius_base_m;
    }

    fn check_inactive(&mut self, t_us: u64) {
        match self.state {
            VisionFilterState::Seeding(seed_state) => {
                // Check if inactivity should reset filter state
                if seed_state.seed_samples_ct > 0
                    && (t_us - self.t_last_sample_us) > self.params.inactive_threshold_us
                {
                    self.reset();
                }
            }
            VisionFilterState::SignalActive => {
                // Check if inactivity should reset filter state
                if (t_us - self.t_last_accept_us) > self.params.inactive_threshold_us {
                    self.reset();
                }
            }
        }
    }

    fn sample_in_order(&self, sample: &VisionSample) -> bool {
        if let VisionFilterState::Seeding(seed_state) = self.state
            && seed_state.seed_samples_ct == 0
        {
            // This is the first sample since filter init/reset
            return true;
        }
        // Check if the timestamp on this sample is greater than the last one
        sample.t_capture_host_us > self.t_last_sample_host_us
    }

    fn update_seed_state(
        &mut self,
        sample: &VisionSample,
        pos_est: &SVector<f32, 3>,
    ) -> VisionSampleAction {
        let mut action = VisionSampleAction::None;

        if let VisionFilterState::Seeding(seed_state) = &mut self.state {
            // State metric updates
            seed_state.sum += sample.meas.xy();
            seed_state.sum2 += sample.meas.xy().component_mul(&sample.meas.xy());
            seed_state.seed_samples_ct += 1;

            // If seed count threshold is hit, check if the sample can be accepted
            if (seed_state.seed_samples_ct >= self.params.seed_samples) {
                // Distance check
                let dist_m = Self::sample_distance(sample, pos_est);
                if dist_m < self.accept_radius_m {
                    // Variance check
                    let n = SVector::<f32, 2>::new(
                        seed_state.seed_samples_ct as f32,
                        seed_state.seed_samples_ct as f32,
                    );
                    let e_x = seed_state.sum.component_div(&n);
                    let e_x2 = seed_state.sum2.component_div(&n);
                    let e_x_2 = e_x.component_mul(&e_x);
                    let var_x = e_x2 - e_x_2;
                    if var_x.x < self.params.accept_variance_m2
                        && var_x.y < self.params.accept_variance_m2
                    {
                        action = VisionSampleAction::Accept(
                            VisionSampleAccept::TeleportState,
                            sample.meas,
                            0, // age unknown, will be set later
                        );
                    } else {
                        action = VisionSampleAction::Reject(VisionSampleReject::VarianceThreshold);
                    }
                } else {
                    action = VisionSampleAction::Reject(VisionSampleReject::DistanceThreshold);
                }
            } else {
                action = VisionSampleAction::Reject(VisionSampleReject::Seeding);
            }

            match action {
                VisionSampleAction::Reject(VisionSampleReject::DistanceThreshold)
                | VisionSampleAction::Reject(VisionSampleReject::VarianceThreshold) => {
                    // Only reset buffer and seed state, let accept radius continue to expand
                    self.reset_buff();
                    self.reset_state();
                }
                _ => {}
            }
        }

        action
    }

    fn estimate_sample_age(&self, t_us: u64, sample: &VisionSample) -> u64 {
        // Get the max measured skew from the buffer
        let end_idx = if self.buff_full { L } else { self.buff_idx };
        let max_meas_skew_us = self.meas_skew_buff[0..end_idx].iter().max().expect(
                "VisionFilter: failed to find maximum clock skew - measured clock skew buffer was unexpectedly empty"
            );

        // meas_skew = skew - min_latency - jitter_latency
        // jitter_latency assumed 0 for the max_meas_skew
        // skew = max_meas_skew + min_latency
        let clock_skew_us = max_meas_skew_us + self.params.min_latency_us;
        let t_host_us = t_us + clock_skew_us;

        t_host_us - sample.t_capture_host_us
    }

    fn sample_distance(sample: &VisionSample, pos_est: &SVector<f32, 3>) -> f32 {
        (sample.meas.xy() - pos_est.xy()).norm()
    }

    fn move_idx(
        i: usize,      // base index
        di: usize,     // change in index
        forward: bool, // move forward in the buffer (+time)
    ) -> usize {
        if forward {
            (i + di) % L
        } else {
            (i + L - di) % L
        }
    }
}

impl<const L: usize> Default for VisionFilter<L> {
    fn default() -> Self {
        Self::new(VisionFilterParams::default())
    }
}

#[derive(Clone, Copy)]
pub struct OdometerParams {
    pub dt_us: u32,                      // Odometer tick period in microseconds
    pub encoder_standstill_w_radps: f32, // Angular robot velocity measured at encoders to treat robot at standstill
}

impl Default for OdometerParams {
    fn default() -> Self {
        Self {
            dt_us: DEFAULT_CONTROL_DT_US,
            encoder_standstill_w_radps: DEFAULT_ENCODER_STANDSTILL_RADPS,
        }
    }
}

pub struct Odometer {
    params: OdometerParams,
    pos: SVector<f32, 3>,
    dt_s: f32,
    active: bool,
}

impl Odometer {
    pub fn new(params: OdometerParams) -> Self {
        let dt_s = params.dt_us as f32 * 1e-6;
        Self {
            params,
            pos: SVector::<f32, 3>::zeros(),
            dt_s,
            active: false,
        }
    }

    pub fn start(&mut self, pos: SVector<f32, 3>) {
        self.pos = pos;
        self.active = true;
    }

    pub fn reset(&mut self) {
        self.active = false;
    }

    pub fn active(&self) -> bool {
        self.active
    }

    pub fn tick(
        &mut self,
        encoder_vel: &SVector<f32, 3>, // vel_x_mps, vel_y_mps, vel_w_radps (local frame)
        gyro_w_radps: f32,
    ) {
        // Use gyro unless encoders indicate robot is at standstill
        let w = if encoder_vel.z.abs() > self.params.encoder_standstill_w_radps {
            gyro_w_radps
        } else {
            encoder_vel.z
        };
        // Use midpoint theta for rotation to global vel
        let theta_mid = self.pos.z + 0.5 * w * self.dt_s;
        let xy = Rotation2::new(theta_mid) * encoder_vel.xy();
        let global_vel = SVector::<f32, 3>::new(xy.x, xy.y, w);
        // Integrate into position
        self.pos += global_vel * self.dt_s;
    }

    pub fn get_pos(&self) -> SVector<f32, 3> {
        self.pos
    }

    pub fn get_params(&self) -> OdometerParams {
        self.params
    }

    /// Apply new parameters in place; they take effect on the next tick.
    pub fn set_params(&mut self, params: OdometerParams) {
        self.params = params;
        self.dt_s = params.dt_us as f32 * 1e-6;
    }
}

impl Default for Odometer {
    fn default() -> Self {
        Self::new(OdometerParams::default())
    }
}

#[derive(Clone, Copy, Debug)]
pub struct StateEstimatorParams {
    /// Encoder linear speed (m/s) below which the robot is at standstill: the EKF
    /// applies a zero-velocity update and the accelerometer bias is learned.
    pub encoder_standstill_mps: f32,
    /// Gyro rate (rad/s) above which the accelerometer bias is not learned.
    pub accel_bias_max_gyro_radps: f32,
    /// Time constant (s) of the accelerometer bias estimate.
    pub accel_bias_tau_s: f32,
}

impl Default for StateEstimatorParams {
    fn default() -> Self {
        Self {
            encoder_standstill_mps: DEFAULT_ENCODER_STANDSTILL_MPS,
            accel_bias_max_gyro_radps: DEFAULT_ACCEL_BIAS_MAX_GYRO_RADPS,
            accel_bias_tau_s: DEFAULT_ACCEL_BIAS_TAU_S,
        }
    }
}

pub struct StateEstimator<const L: usize, const K: usize> {
    pub ekf: BufferedEKF<L>,
    pub vision_filter: VisionFilter<K>,
    pub odometer: Odometer,
    pub params: StateEstimatorParams,
    /// Accelerometer [x, y] bias, learned at standstill and removed from the EKF input.
    /// Unremoved, the dead reckoning from the EKF horizon to now integrates it into a
    /// standing velocity and position offset (0.05 m/s^2 gave ~16 mm/s and ~4 mm).
    accel_bias: SVector<f32, 2>,
    /// IMU input fed to the EKF on the last tick: [acc_x_mps2, acc_y_mps2, gyro_w_radps]
    /// with the learned accelerometer bias removed.
    imu_input: SVector<f32, EKF_INPUT_LEN>,
}

impl<const L: usize, const K: usize> StateEstimator<L, K> {
    pub fn new(ekf: BufferedEKF<L>, vision_filter: VisionFilter<K>, odometer: Odometer) -> Self {
        // Check that the vision filter max_age_acceptance is equal or less than EKF buffer size
        assert!(
            ekf.params.ekf_delay_us as u64 >= vision_filter.params.max_age_acceptance_us,
            "EKF buffer should be larger than the maximum acceptable vision sample age in the vision filter"
        );
        Self {
            ekf,
            vision_filter,
            odometer,
            params: StateEstimatorParams::default(),
            accel_bias: SVector::zeros(),
            imu_input: SVector::zeros(),
        }
    }

    /// Apply new EKF, vision filter and odometer parameters in place, without losing the
    /// estimate or the vision lock (see the components' `set_params`). Rejected
    /// (`InvalidInput`, nothing changes) if the EKF parameters are invalid or the EKF
    /// delay does not cover the vision max age.
    pub fn set_params(
        &mut self,
        ekf: BufferedEKFParams,
        vision: VisionFilterParams,
        odometer: OdometerParams,
    ) -> Result<(), ControlsError> {
        if !BufferedEKF::<L>::params_valid(&ekf)
            || (ekf.ekf_delay_us as u64) < vision.max_age_acceptance_us
        {
            return Err(ControlsError::InvalidInput);
        }
        self.ekf.set_params(ekf)?;
        self.vision_filter.set_params(vision);
        self.odometer.set_params(odometer);
        Ok(())
    }

    #[allow(clippy::result_unit_err)]
    pub fn tick(
        &mut self,
        t_us: u64,
        imu_accel: &SVector<f32, EKF_INPUT_LEN>, // acc_x_mps2, acc_y_mps2, gyro_w_radps
        encoder_vel: &SVector<f32, 3>,           // vel_x_mps, vel_y_mps, vel_w_radps (local frame)
        vision: Option<&VisionSample>,
    ) -> Result<(), ()> {
        // Feed vision sample through the vision filter
        let (mut z, mut z_age_us) = match self.vision_filter.tick(t_us, &self.ekf.get_pos(), vision)
        {
            VisionSampleAction::Accept(accept_type, meas, meas_age_us) => {
                match accept_type {
                    VisionSampleAccept::TeleportState => {
                        self.ekf.init(meas, SVector::<f32, 3>::zeros())
                    }
                    VisionSampleAccept::UpdateState => {}
                };
                (Some(meas), meas_age_us)
            }
            VisionSampleAction::Reject(reject_type) => {
                match reject_type {
                    VisionSampleReject::AgeThreshold(meas, meas_age_us) => {
                        // Still return to EKF so that telemetry can be collected
                        (Some(meas), meas_age_us)
                    }
                    _ => (None, 0),
                }
            }
            VisionSampleAction::None => (None, 0),
        };

        let mut z_src = MeasSource::Vision;

        if (self.vision_active()) {
            // Odometer not needed while vision is active
            self.odometer.reset();
        } else {
            if (!self.odometer.active()) {
                self.odometer.start(self.ekf.get_pos());
            }
            self.odometer.tick(encoder_vel, imu_accel.z);
            z = Some(self.odometer.get_pos());
            z_age_us = 0;
            z_src = MeasSource::Odometry;
        }

        let standstill = encoder_vel.fixed_rows::<2>(0).norm() < self.params.encoder_standstill_mps;

        // Learn the bias only when not rotating either (an off-center IMU sees centripetal accel)
        if standstill && fabsf(imu_accel.z) < self.params.accel_bias_max_gyro_radps {
            let alpha = self.ekf.params.dt_us as f32 * 1e-6 / self.params.accel_bias_tau_s;
            self.accel_bias += (imu_accel.fixed_rows::<2>(0) - self.accel_bias) * alpha;
        }
        let u = SVector::<f32, EKF_INPUT_LEN>::new(
            imu_accel.x - self.accel_bias.x,
            imu_accel.y - self.accel_bias.y,
            imu_accel.z,
        );
        self.imu_input = u;

        self.ekf.tick(u, z, z_age_us as u32, z_src, standstill)?;

        Ok(())
    }

    /// IMU input fed to the EKF on the last tick, i.e. the measurements after the
    /// learned accelerometer bias is removed: [acc_x_mps2, acc_y_mps2, gyro_w_radps].
    pub fn get_imu_input(&self) -> SVector<f32, EKF_INPUT_LEN> {
        self.imu_input
    }

    pub fn init(&mut self, init_pos: SVector<f32, 3>, init_vel: SVector<f32, 3>) {
        self.ekf.init(init_pos, init_vel);
        self.vision_filter.reset();
        self.odometer.reset();
    }

    pub fn vision_active(&self) -> bool {
        self.vision_filter.signal_active()
    }

    pub fn get_pos(&self) -> SVector<f32, 3> {
        self.ekf.get_pos()
    }

    pub fn get_vel(&self) -> SVector<f32, 3> {
        self.ekf.get_vel()
    }

    pub fn get_pos_buff(&self) -> SVector<f32, 3> {
        self.ekf.get_pos_buff()
    }

    pub fn get_vel_buff(&self) -> SVector<f32, 3> {
        self.ekf.get_vel_buff()
    }

    /// Dead-reckoned velocity in the robot's local frame: [vx, vy, vw].
    pub fn get_vel_local(&self) -> SVector<f32, 3> {
        self.ekf.get_vel_local()
    }

    /// EKF (buffer horizon) velocity in the robot's local frame: [vx, vy, vw].
    pub fn get_vel_buff_local(&self) -> SVector<f32, 3> {
        self.ekf.get_vel_buff_local()
    }

    /// Vision measurement applied to the EKF at its horizon this tick, if any.
    /// Odometry measurements are excluded.
    pub fn applied_vision(&self) -> Option<(SVector<f32, 3>, u32, bool)> {
        match self.ekf.applied_measurement() {
            Some((z, age, used, MeasSource::Vision)) => Some((z, age, used)),
            _ => None,
        }
    }
}

impl<const K: usize, const L: usize> Default for StateEstimator<K, L> {
    fn default() -> Self {
        let ekf = BufferedEKF::default();
        let vision_filter = VisionFilter::default();
        let odometer = Odometer::default();
        Self::new(ekf, vision_filter, odometer)
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn ekf_set_params_keeps_estimate_and_rejects_invalid() {
        let mut ekf = BufferedEKF::<DEFAULT_EKF_BUFF_LEN>::new(
            BufferedEKFParams::default(),
            SVector::<f32, 3>::new(1.0, 2.0, 0.3),
            SVector::<f32, 3>::new(0.5, 0.0, 0.0),
        );
        let (pos, vel) = (ekf.get_pos(), ekf.get_vel());
        let mut p = ekf.get_params();
        p.ekf_delay_us += 2 * p.dt_us;
        p.corr_coef = 2.0;
        ekf.set_params(p).unwrap();
        assert_eq!(ekf.get_params().ekf_delay_us, p.ekf_delay_us);
        assert!((ekf.get_pos() - pos).norm() < 1e-6);
        assert!((ekf.get_vel() - vel).norm() < 1e-6);

        let mut bad = p;
        bad.ekf_delay_us += 1;
        assert!(ekf.set_params(bad).is_err());
        assert_eq!(ekf.get_params().ekf_delay_us, p.ekf_delay_us);
    }

    use super::*;

    fn tick_ekf_n(ekf: &mut BufferedEKF<DEFAULT_EKF_BUFF_LEN>, n: usize, standstill: bool) {
        for _ in 0..n {
            ekf.tick(
                SVector::<f32, EKF_INPUT_LEN>::zeros(),
                None,
                0,
                MeasSource::Vision,
                standstill,
            )
            .unwrap();
        }
    }

    #[test]
    fn zupt_removes_velocity_bias_at_standstill() {
        let bias = SVector::<f32, 3>::new(0.05, -0.03, 0.0);
        let mut ekf = BufferedEKF::<DEFAULT_EKF_BUFF_LEN>::new(
            BufferedEKFParams::default(),
            SVector::zeros(),
            bias,
        );
        // Well past the EKF delay plus several correction time constants
        tick_ekf_n(&mut ekf, 1000, true);
        let v = ekf.get_vel_local();
        assert!(v.x.abs() < 1e-3 && v.y.abs() < 1e-3, "residual vel {:?}", v);
    }

    #[test]
    fn no_zupt_keeps_velocity_when_moving() {
        let vel = SVector::<f32, 3>::new(0.05, -0.03, 0.0);
        let mut ekf = BufferedEKF::<DEFAULT_EKF_BUFF_LEN>::new(
            BufferedEKFParams::default(),
            SVector::zeros(),
            vel,
        );
        tick_ekf_n(&mut ekf, 500, false);
        let v = ekf.get_vel_local();
        assert!(
            (v.x - 0.05).abs() < 1e-3 && (v.y + 0.03).abs() < 1e-3,
            "vel {:?}",
            v
        );
    }

    #[test]
    fn odometer_integrates_encoder_vel() {
        let mut odom = Odometer::default();
        odom.start(SVector::<f32, 3>::zeros());
        let dt_s = DEFAULT_CONTROL_DT_US as f32 * 1e-6;
        for _ in 0..1000 {
            odom.tick(&SVector::<f32, 3>::new(1.0, 0.0, 0.0), 0.0);
        }
        let pos = odom.get_pos();
        assert!((pos.x - 1000.0 * dt_s).abs() < 1e-4);
        assert!(pos.y.abs() < 1e-6);
        assert!(pos.z.abs() < 1e-6);
    }

    #[test]
    fn odometer_uses_gyro_when_rotating() {
        let mut odom = Odometer::default();
        odom.start(SVector::<f32, 3>::zeros());
        odom.tick(&SVector::<f32, 3>::new(0.0, 0.0, 1.0), 2.0);
        let dt_s = DEFAULT_CONTROL_DT_US as f32 * 1e-6;
        assert!((odom.get_pos().z - 2.0 * dt_s).abs() < 1e-7);
    }

    #[test]
    fn odometer_uses_encoder_at_standstill() {
        let mut odom = Odometer::default();
        odom.start(SVector::<f32, 3>::zeros());
        odom.tick(&SVector::<f32, 3>::zeros(), 0.5);
        assert!(odom.get_pos().z.abs() < 1e-9);
    }
}
