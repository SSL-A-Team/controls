use crate::controller::params::ControlParams;
use crate::defaults::{DEFAULT_EKF_BUFF_LEN, DEFAULT_MAX_VEL_LINEAR, DEFAULT_VISION_BUFF_LEN};
use crate::maneuvers::COMMAND_KEY_LEN;
use crate::robot_model::{RobotModel, RobotPhysicalParams};
use crate::state_estimation::{
    BufferedEKF, BufferedEKFParams, Odometer, OdometerParams, StateEstimator, VisionFilter,
    VisionFilterParams, VisionSample,
};
use crate::trajectory::Trajectory;
use crate::trajectory::acceleration::AccelTrajectory;
use crate::trajectory::line::LinearTrajectory;
use crate::trajectory::pivot::PivotTrajectory;
use crate::trajectory::position::BangBangTraj3D;
use crate::trajectory::velocity::{VelocityFrame, VelocityRamp};
use crate::{ControlsError, Vector2f, Vector3f, Vector4f, Vector6f, z_rotation_mat};
use core::f32::consts::PI;
use libm::{cosf, fabsf, hypotf, remainderf, sinf};
use nalgebra::{SMatrix, SVector};

/// All trajectory types the firmware can track.
///
/// Provides static dispatch over trajectory types that each implement the
/// `Trajectory` trait directly (owning their own state).
pub enum TrackedTrajectory {
    BangBang(BangBangTraj3D),
    Pivot(PivotTrajectory),
    Linear(LinearTrajectory),
    Accel(AccelTrajectory),
    VelocityRamp(VelocityRamp),
}

impl Trajectory for TrackedTrajectory {
    fn tick(&mut self, dt: f32) {
        match self {
            Self::BangBang(t) => t.tick(dt),
            Self::Pivot(t) => t.tick(dt),
            Self::Linear(t) => t.tick(dt),
            Self::Accel(t) => t.tick(dt),
            Self::VelocityRamp(t) => t.tick(dt),
        }
    }

    fn sample(&self) -> (Vector6f, Vector3f) {
        match self {
            Self::BangBang(t) => t.sample(),
            Self::Pivot(t) => t.sample(),
            Self::Linear(t) => t.sample(),
            Self::Accel(t) => t.sample(),
            Self::VelocityRamp(t) => t.sample(),
        }
    }
}

/// Setpoints produced by a maneuver each tick, in the robot (local) frame at the
/// estimated heading. `body_controller` applies the rotation compensation, friction
/// compensation, efficiency, encoder model and wheel transforms.
#[derive(Copy, Clone, Default)]
pub struct ManeuverSetpoints {
    pub body_vel: Vector3f,
    pub body_accel: Vector3f,
    /// Velocity that sets the friction feed-forward direction: `body_vel` without the
    /// angular rate feedback (local frame at the estimated heading). The rate feedback
    /// carries gyro noise well above the friction deadband, which flipped the Coulomb
    /// term nearly every tick; the position feedback is kept so friction is still
    /// compensated for the corrections it commands (else holds stick short).
    pub body_vel_ref: Vector3f,
}

impl ManeuverSetpoints {
    pub fn zero() -> Self {
        Self {
            body_vel: Vector3f::zeros(),
            body_accel: Vector3f::zeros(),
            body_vel_ref: Vector3f::zeros(),
        }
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

/// Per-tick values of the tracking stages (reference, errors, feedback terms) for
/// test instrumentation (HF capture, stage tests). Written every tick, never read
/// by the controller.
#[derive(Copy, Clone, Default)]
pub struct TrackingDebug {
    /// Reference state used this tick (global position and velocity).
    pub ref_state: Vector6f,
    /// Reference acceleration used this tick (global; angular: numeric difference).
    pub ref_accel: Vector3f,
    /// Anti-jitter scales.
    pub scale_xy: f32,
    pub scale_w: f32,
    /// XY position feedback after the anti-jitter scale, robot frame (m/s).
    pub p_xy_local: Vector2f,
    /// Angular position feedback after the anti-jitter scale (rad/s).
    pub p_w: f32,
    /// Angular rate feedback after the anti-jitter scale (rad/s).
    pub rate_fb_w: f32,
}

/// Trajectory-divergence recovery state. A large unexpected tracking error
/// (e.g. a collision knocks the robot off course) trips the controller into
/// `Recovering`, where it commands an active brake until the wheels stop; only
/// then is the controller reset and normal tracking resumed.
#[derive(PartialEq, Eq, Clone, Copy, Default)]
pub enum TrackingDivergenceState {
    /// Normal operation; monitoring trajectory tracking for divergence.
    #[default]
    Normal,
    /// Diverged: commanding active brake, waiting for the wheels to stop before
    /// resetting the controller.
    Recovering,
}

/// Controller infrastructure passed into each maneuver on every tick.
///
/// Owns the KF/robot-model and trajectory state.
/// Maneuvers borrow this via `&mut ControlContext` to call planning and
/// tracking helpers.
pub struct ControlContext {
    pub robot_model: RobotModel,
    pub state_estimator: StateEstimator<DEFAULT_EKF_BUFF_LEN, DEFAULT_VISION_BUFF_LEN>,
    /// XY position feedback [K, MAX, ANTI_JITTER] (see controller_params::POS_FB_XY)
    pub pos_fb_xy: Vector3f,
    /// Angular feedback [POS_K, POS_MAX, ANTI_JITTER, VEL_K] (see controller_params::POS_FB_W)
    pub pos_fb_w: Vector4f,
    /// Divergence thresholds: [ERROR_POS_LINEAR, ERROR_POS_ANGULAR, ERROR_VEL_LINEAR, ERROR_VEL_ANGULAR]
    pub tracking_divergence_thresh: Vector4f,
    /// Active trajectory. t=0 is always "now" (updated via tick each control tick).
    pub trajectory: Option<TrackedTrajectory>,
    /// Key of the last command stored by `run_traj_track` (see `maneuvers::command_key`),
    /// used to detect command changes.
    pub prev_cmd: Option<[f32; COMMAND_KEY_LEN]>,
    /// True while the trajectory is driven open loop (`run_traj_open_loop`). Its
    /// state is not corrected toward the estimate, so it is excluded from
    /// divergence detection and not used to seed closed-loop tracking.
    pub trajectory_open_loop: bool,
    pub dt: f32,
    /// Cached KF state estimate (global frame) — updated each tick before maneuver dispatch.
    pub state_estimate: Vector6f,
    /// State-estimate velocity in the robot's local frame [vx, vy, w], for telemetry.
    pub state_estimate_vel_local: Vector3f,
    /// IMU input used by the state estimator on the last update, with the learned
    /// accelerometer bias removed: [accel_x, accel_y, gyro_w], for telemetry.
    pub imu_input: Vector3f,
    /// Divergence-recovery state machine. `Recovering` engages active braking and
    /// holds it until the wheels stop, then resets the trajectory.
    pub tracking_divergence_state: TrackingDivergenceState,
    /// Consecutive ticks the wheels have been near rest while recovering.
    pub tracking_recovery_at_rest_ticks: u32,
    /// Previous tick's reference XY position (global), checked against the estimate
    /// for the trajectory restart.
    last_ref_pos_xy: Option<Vector2f>,
    /// Previous tick's reference angular velocity, for the numeric-difference
    /// angular acceleration.
    last_ref_vel_w: Option<f32>,
    /// XY acceleration of the trajectory at the end of the previous tick (after its
    /// advance), used as this tick's reference XY acceleration.
    next_ref_accel_xy: Option<Vector2f>,
    /// Stage values of the current tick (test instrumentation).
    pub tracking_debug: TrackingDebug,
    /// Stage bypass mask (`stage_bypass::*`), settable only in `stage-test` builds.
    pub stage_bypass: u32,
    /// Controller parameters settable over the radio.
    pub params: ControlParams,
    /// Linear speed cap for this tick's trajectories and velocity ramps (m/s), e.g. the SSL stop
    /// state limit. Planning within it keeps the reference from outrunning the output clamp.
    pub linear_speed_cap: Option<f32>,
}

impl ControlContext {
    /// `v` limited to this tick's linear speed cap, if any.
    pub fn cap_linear_speed(&self, v: f32) -> f32 {
        match self.linear_speed_cap {
            Some(cap) => v.min(cap),
            None => v,
        }
    }

    pub fn new(dt: f32) -> Self {
        use crate::controller::params as controller_params;

        Self {
            robot_model: RobotModel::new(RobotPhysicalParams::default())
                .expect("Failed to create RobotModel, check that parameters are valid"),
            state_estimator:
                StateEstimator::<DEFAULT_EKF_BUFF_LEN, DEFAULT_VISION_BUFF_LEN>::default(),
            pos_fb_xy: controller_params::POS_FB_XY,
            pos_fb_w: controller_params::POS_FB_W,
            tracking_divergence_thresh: controller_params::TRACKING_DIVERGENCE_THRESHOLD,
            trajectory: None,
            prev_cmd: None,
            trajectory_open_loop: false,
            dt,
            state_estimate: Vector6f::zeros(),
            state_estimate_vel_local: Vector3f::zeros(),
            imu_input: Vector3f::zeros(),
            tracking_divergence_state: TrackingDivergenceState::Normal,
            tracking_recovery_at_rest_ticks: 0,
            last_ref_pos_xy: None,
            last_ref_vel_w: None,
            next_ref_accel_xy: None,
            tracking_debug: TrackingDebug::default(),
            stage_bypass: 0,
            params: ControlParams::default(),
            linear_speed_cap: None,
        }
    }

    pub fn vision_active(&self) -> bool {
        self.state_estimator.vision_active()
    }

    /// Whether stage `bit` is bypassed. Always false outside `stage-test` builds.
    #[inline(always)]
    pub fn bypassed(&self, bit: u32) -> bool {
        cfg!(feature = "stage-test") && (self.stage_bypass & bit) != 0
    }

    pub fn applied_vision_measurement(&self) -> Option<(Vector3f, u32, bool)> {
        self.state_estimator.applied_vision()
    }

    pub fn reset(&mut self) {
        self.state_estimator
            .init(SVector::<f32, 3>::zeros(), SVector::<f32, 3>::zeros());
        self.trajectory = None;
        self.prev_cmd = None;
        self.trajectory_open_loop = false;
        self.last_ref_pos_xy = None;
        self.last_ref_vel_w = None;
        self.next_ref_accel_xy = None;
        self.tracking_divergence_state = TrackingDivergenceState::Normal;
        self.tracking_recovery_at_rest_ticks = 0;
    }

    /// Clear trajectory, command history and the previous reference without
    /// touching the KF, so the next maneuver replans from the current state estimate.
    pub fn reset_trajectory(&mut self) {
        self.trajectory = None;
        self.prev_cmd = None;
        self.trajectory_open_loop = false;
        self.last_ref_pos_xy = None;
        self.last_ref_vel_w = None;
        self.next_ref_accel_xy = None;
    }

    /// Run KF vision handling, measurement construction, and state update.
    /// Returns the EKF buffer-horizon state for telemetry: global position, then
    /// velocity in the robot's local frame.
    pub fn update_state_estimate(
        &mut self,
        t_us: u64,
        vision_pos_meas: Vector3f,
        vision_t_capture_host_us: u64,
        vision_update: bool,
        wheel_vel_meas: Vector4f,
        imu_gyro_theta_meas: f32,
        imu_accel_x_meas: f32,
        imu_accel_y_meas: f32,
    ) -> Result<Vector6f, ControlsError> {
        let imu = SVector::<f32, 3>::new(imu_accel_x_meas, imu_accel_y_meas, imu_gyro_theta_meas);

        let sample;
        let vision = if vision_update {
            sample = VisionSample {
                meas: vision_pos_meas,
                t_capture_host_us: vision_t_capture_host_us,
            };
            Some(&sample)
        } else {
            None
        };

        let encoder_vel = self.robot_model.wheel_to_local_vel(&wheel_vel_meas);

        self.state_estimator
            .tick(t_us, &imu, &encoder_vel, vision)
            .map_err(|_| ControlsError::SingularMatrix)?;

        let mut state_prediction = SVector::<f32, 6>::zeros();
        state_prediction
            .fixed_rows_mut::<3>(0)
            .copy_from(&self.state_estimator.get_pos_buff());
        state_prediction
            .fixed_rows_mut::<3>(3)
            .copy_from(&self.state_estimator.get_vel_buff_local());

        let mut state_est = SVector::<f32, 6>::zeros();
        state_est
            .fixed_rows_mut::<3>(0)
            .copy_from(&self.state_estimator.get_pos());
        state_est
            .fixed_rows_mut::<3>(3)
            .copy_from(&self.state_estimator.get_vel());
        self.state_estimate = state_est;
        self.state_estimate_vel_local = self.state_estimator.get_vel_local();
        self.imu_input = self.state_estimator.get_imu_input();

        Ok(state_prediction)
    }

    // -----------------------------------------------------------------------
    // Trajectory management and tracking
    // -----------------------------------------------------------------------

    /// Trajectory-divergence recovery state machine, run once per control tick
    /// after the maneuver dispatch. Returns `true` while the controller is
    /// recovering, signalling the control task to command the active brake.
    ///
    /// - Normal: a large unexpected tracking error (an active trajectory whose
    ///   error exceeds `TRACKING_DIVERGENCE_THRESHOLD`, e.g. a collision knocking the
    ///   robot off course) trips into `Recovering`.
    /// - Recovering: active braking is commanded until all wheels stay below
    ///   `RECOVERY_AT_REST_WHEEL_SPEED` for `RECOVERY_AT_REST_TICKS`, then the
    ///   trajectory is reset (replanning from the current state estimate) and
    ///   normal operation resumes. Uses raw encoder wheel speeds, not the KF
    ///   estimate, since divergence implies the estimate is unreliable.
    pub fn update_tracking_divergence_recovery(&mut self, wheel_vel_meas: Vector4f) -> bool {
        match self.tracking_divergence_state {
            TrackingDivergenceState::Normal => {
                if self.trajectory.is_some()
                    && !self.trajectory_open_loop
                    && self.tracking_error_exceeded()
                {
                    self.tracking_divergence_state = TrackingDivergenceState::Recovering;
                    self.tracking_recovery_at_rest_ticks = 0;
                    log_warn!("tracking diverged (possible collision), braking");
                    true
                } else {
                    false
                }
            }
            TrackingDivergenceState::Recovering => {
                let at_rest = wheel_vel_meas
                    .iter()
                    .all(|w| fabsf(*w) < self.params.recovery_rest_wheel_vel_radps);
                if at_rest {
                    self.tracking_recovery_at_rest_ticks += 1;
                } else {
                    self.tracking_recovery_at_rest_ticks = 0;
                }
                if self.tracking_recovery_at_rest_ticks >= self.params.recovery_rest_ticks {
                    // Only the trajectory: reinitializing the state estimator here
                    // would drop the vision lock, and the position jump when vision
                    // reseeds could trip another divergence.
                    self.reset_trajectory();
                    self.tracking_divergence_state = TrackingDivergenceState::Normal;
                    self.tracking_recovery_at_rest_ticks = 0;
                    log_warn!("recovery complete, trajectory reset");
                    false
                } else {
                    true
                }
            }
        }
    }

    /// Returns `true` when the stored command differs from `cmd`.
    ///
    /// Always returns `true` when no previous command has been stored, ensuring
    /// a replan on the first tick.
    pub fn command_changed(&self, cmd: &[f32; COMMAND_KEY_LEN]) -> bool {
        match &self.prev_cmd {
            None => true,
            Some(prev) => prev != cmd,
        }
    }

    /// Plan or continue a trajectory, run feedback + feed-forward tracking, advance
    /// the trajectory by `dt`, and return local-frame setpoints.
    ///
    /// # Replan decision
    /// A new trajectory is produced by calling `make_traj(seed)` when:
    /// - there is no existing trajectory, OR
    /// - `cmd` differs from the last stored command, OR
    /// - with vision, the previous reference's XY position is further than
    ///   POS_FB_XY MAX / K from the estimate (the trajectory restarts from the
    ///   estimate rather than being chased with saturated feedback).
    ///
    /// # Seed selection
    /// - An existing closed-loop trajectory → seed from its current `sample()`
    ///   state (continuous handoff).
    /// - No trajectory, or an open-loop one → seed from `state_estimate`.
    ///
    /// # Reference
    /// Position and velocity are the trajectory sample. The XY acceleration is the
    /// acceleration of the previous tick's trajectory one period after its sample (the
    /// current instant), so a replan's sub-period first segment (float rounding at a
    /// segment boundary) does not set the whole tick's feed-forward; it is 0 on the
    /// first tick of a trajectory started from the estimate. The angular acceleration
    /// is the difference to the previous tick's reference angular velocity, clamped to
    /// `max_accel_angular`.
    pub fn run_traj_track<F>(
        &mut self,
        cmd: &[f32; COMMAND_KEY_LEN],
        max_accel_angular: f32,
        make_traj: F,
    ) -> Result<ManeuverSetpoints, ControlsError>
    where
        F: FnOnce(Vector6f) -> Result<TrackedTrajectory, ControlsError>,
    {
        self.restart_if_xy_error_large();
        let fresh = self.trajectory.is_none();
        let seed_from_traj = !self.trajectory_open_loop;
        self.plan_if_needed(cmd, seed_from_traj, make_traj)?;
        self.trajectory_open_loop = false;

        let dt = self.dt;
        let traj = self
            .trajectory
            .as_mut()
            .ok_or(ControlsError::InvalidInput)?;
        let (traj_state, sample_accel) = traj.sample();
        // After this, traj.sample() returns the state at the start of the next tick.
        traj.tick(dt);
        let end_accel = traj.sample().1;
        let accel_xy = if fresh {
            Vector2f::zeros()
        } else {
            self.next_ref_accel_xy
                .unwrap_or(Vector2f::new(sample_accel.x, sample_accel.y))
        };
        self.next_ref_accel_xy = Some(Vector2f::new(end_accel.x, end_accel.y));

        let accel_w = self.reference_accel_w(traj_state[5], max_accel_angular);
        self.set_reference(&traj_state);
        let traj_accel = Vector3f::new(accel_xy.x, accel_xy.y, accel_w);
        self.tracking_debug.ref_state = traj_state;
        self.tracking_debug.ref_accel = traj_accel;
        Ok(self.calc_tracking_setpoints(traj_state, traj_accel))
    }

    /// Plan or continue a trajectory and drive it open loop: the setpoints are
    /// the trajectory's own velocity and acceleration, with no feedback, turned
    /// into the local frame at the estimated heading.
    ///
    /// Replans under the same rule as `run_traj_track` (without the XY restart),
    /// seeded from the current trajectory state if one exists (open or closed
    /// loop), else the estimate. Accel trajectories get the state-estimate heading
    /// each tick, so `AccelFrame::Body` commands follow the robot's estimated frame.
    pub fn run_traj_open_loop<F>(
        &mut self,
        cmd: &[f32; COMMAND_KEY_LEN],
        make_traj: F,
    ) -> Result<ManeuverSetpoints, ControlsError>
    where
        F: FnOnce(Vector6f) -> Result<TrackedTrajectory, ControlsError>,
    {
        let (traj_state, traj_accel) = self.advance_open_loop(cmd, make_traj)?;
        self.set_reference(&traj_state);
        self.tracking_debug.ref_state = traj_state;
        self.tracking_debug.ref_accel = traj_accel;
        let to_local = z_rotation_mat(-self.state_estimate.z);
        let traj_vel: Vector3f = traj_state.fixed_rows::<3>(3).into();
        Ok(ManeuverSetpoints {
            body_vel: to_local * traj_vel,
            body_accel: to_local * traj_accel,
            body_vel_ref: to_local * traj_vel,
        })
    }

    /// Velocity maneuvers: ramp toward `target` (in `frame`) at
    /// `max_accel_linear` / `max_accel_angular`. XY outputs the ramp's velocity and
    /// acceleration (local frame) with no feedback. W outputs the ramp's angular
    /// velocity plus P on the angular rate error (`POS_FB_W` VEL_K); its
    /// acceleration is the difference to the previous tick's reference angular
    /// velocity, clamped to `max_accel_angular`. With vision, the ramp restarts
    /// from the estimate (position and velocity) when its integrated XY position is
    /// further than POS_FB_XY MAX / K from the estimate.
    pub fn run_vel_track(
        &mut self,
        cmd: &[f32; COMMAND_KEY_LEN],
        frame: VelocityFrame,
        target: Vector3f,
        max_vel_linear: f32,
        max_vel_angular: f32,
        max_accel_linear: f32,
        max_accel_angular: f32,
    ) -> Result<ManeuverSetpoints, ControlsError> {
        let mut target = target;
        let v = hypotf(target.x, target.y);
        if v > max_vel_linear {
            target.x *= max_vel_linear / v;
            target.y *= max_vel_linear / v;
        }
        target.z = target.z.clamp(-max_vel_angular, max_vel_angular);

        self.restart_if_xy_error_large();
        let heading = self.state_estimate.z;
        let dt = self.dt;
        let make = |seed: Vector6f| {
            Ok(TrackedTrajectory::VelocityRamp(VelocityRamp::new(
                seed,
                heading,
                frame,
                target,
                max_accel_linear,
                max_accel_angular,
                dt,
            )))
        };
        let (traj_state, traj_accel) = self.advance_open_loop(cmd, make)?;

        let accel_w = self.reference_accel_w(traj_state[5], max_accel_angular);
        self.set_reference(&traj_state);

        let to_local = z_rotation_mat(-heading);
        let traj_vel: Vector3f = traj_state.fixed_rows::<3>(3).into();
        let vel_ref = to_local * traj_vel;
        let mut vel = vel_ref;
        let mut accel = to_local * traj_accel;
        let k_vel_w = if self.bypassed(stage_bypass::W_FB) {
            0.0
        } else {
            self.pos_fb_w[3]
        };
        let rate_fb_w = (traj_vel.z - self.state_estimate[5]) * k_vel_w;
        vel.z = traj_vel.z + rate_fb_w;
        accel.z = accel_w;
        self.tracking_debug.ref_state = traj_state;
        self.tracking_debug.ref_accel = Vector3f::new(traj_accel.x, traj_accel.y, accel_w);
        self.tracking_debug.rate_fb_w = rate_fb_w;
        Ok(ManeuverSetpoints {
            body_vel: vel,
            body_accel: accel,
            body_vel_ref: vel_ref,
        })
    }

    /// Plan if needed (seeded from the current trajectory state when one exists),
    /// mark the trajectory open loop, sample it and advance it by `dt`. Returns
    /// the global sample.
    fn advance_open_loop<F>(
        &mut self,
        cmd: &[f32; COMMAND_KEY_LEN],
        make_traj: F,
    ) -> Result<(Vector6f, Vector3f), ControlsError>
    where
        F: FnOnce(Vector6f) -> Result<TrackedTrajectory, ControlsError>,
    {
        self.plan_if_needed(cmd, true, make_traj)?;
        self.trajectory_open_loop = true;
        self.next_ref_accel_xy = None;

        let heading = self.state_estimate.z;
        let traj = self
            .trajectory
            .as_mut()
            .ok_or(ControlsError::InvalidInput)?;
        match traj {
            TrackedTrajectory::Accel(t) => t.set_body_heading(heading),
            TrackedTrajectory::VelocityRamp(t) => t.set_body_heading(heading),
            _ => {}
        }
        let sample = traj.sample();
        traj.tick(self.dt);
        Ok(sample)
    }

    /// With vision, drop the trajectory (so it is replanned from the estimate) when
    /// the previous reference's XY position is further than where the XY position
    /// feedback saturates (POS_FB_XY MAX / K) from the estimate.
    fn restart_if_xy_error_large(&mut self) {
        if !self.state_estimator.vision_active() {
            return;
        }
        let Some(ref_xy) = self.last_ref_pos_xy else {
            return;
        };
        let err = hypotf(
            ref_xy.x - self.state_estimate.x,
            ref_xy.y - self.state_estimate.y,
        );
        let [k_xy, max_xy] = [self.pos_fb_xy[0], self.pos_fb_xy[1]];
        if err > max_xy / k_xy {
            self.trajectory = None;
        }
    }

    /// Reference angular acceleration: difference of the reference angular velocity
    /// to the previous tick's, clamped to `max_accel_angular` (0 without a previous
    /// reference).
    fn reference_accel_w(&self, vel_w: f32, max_accel_angular: f32) -> f32 {
        let max = fabsf(max_accel_angular);
        match self.last_ref_vel_w {
            Some(last) => ((vel_w - last) / self.dt).clamp(-max, max),
            None => 0.0,
        }
    }

    fn set_reference(&mut self, traj_state: &Vector6f) {
        self.last_ref_pos_xy = Some(Vector2f::new(traj_state[0], traj_state[1]));
        self.last_ref_vel_w = Some(traj_state[5]);
    }

    /// Replan when there is no trajectory or `cmd` changed. The seed is the
    /// current trajectory state when `seed_from_traj` and a trajectory exists,
    /// otherwise the state estimate.
    fn plan_if_needed<F>(
        &mut self,
        cmd: &[f32; COMMAND_KEY_LEN],
        seed_from_traj: bool,
        make_traj: F,
    ) -> Result<(), ControlsError>
    where
        F: FnOnce(Vector6f) -> Result<TrackedTrajectory, ControlsError>,
    {
        if self.trajectory.is_none() || self.command_changed(cmd) {
            let seed = match self.trajectory.as_ref() {
                Some(traj) if seed_from_traj => traj.sample().0,
                _ => self.state_estimate,
            };
            match make_traj(seed) {
                Ok(new_traj) => {
                    self.trajectory = Some(new_traj);
                }
                Err(e) => {
                    self.trajectory = None;
                    self.prev_cmd = None;
                    return Err(e);
                }
            }
        }
        self.prev_cmd = Some(*cmd);
        Ok(())
    }

    // -----------------------------------------------------------------------
    // Private helpers
    // -----------------------------------------------------------------------

    /// Feedback + feed-forward tracking in the local frame from the trajectory
    /// reference (global position/velocity/acceleration) and the state estimate.
    ///
    /// XY: the reference velocity and acceleration are turned into the local frame
    /// at the reference heading, then rotated by the heading error (reference minus
    /// estimate). The position error gets P (magnitude-clamped), scaled by the
    /// anti-jitter ramp, turned into the local frame at the estimated heading and
    /// added to the velocity; the acceleration is scaled by the same ramp.
    /// W: P on the orientation error (clamped) plus P on the angular velocity error
    /// against the estimate, both scaled by the orientation anti-jitter ramp and
    /// added to the reference angular velocity; the acceleration is scaled by the
    /// same ramp.
    fn calc_tracking_setpoints(
        &mut self,
        traj_state: Vector6f,
        traj_accel: Vector3f,
    ) -> ManeuverSetpoints {
        let est = self.state_estimate;
        let heading = est.z;
        let traj_heading = traj_state[2];

        // XY
        let to_traj_local = z_rotation_mat(-traj_heading);
        let traj_vel_local = to_traj_local * Vector3f::new(traj_state[3], traj_state[4], 0.0);
        let traj_acc_local = to_traj_local * Vector3f::new(traj_accel.x, traj_accel.y, 0.0);
        let heading_err_rot = rotate2(traj_heading - heading);
        let mut vel_xy = heading_err_rot * Vector2f::new(traj_vel_local.x, traj_vel_local.y);
        let mut acc_xy = heading_err_rot * Vector2f::new(traj_acc_local.x, traj_acc_local.y);

        let [mut k_xy, max_xy, mut aj_xy] =
            [self.pos_fb_xy[0], self.pos_fb_xy[1], self.pos_fb_xy[2]];
        if self.bypassed(stage_bypass::XY_FB) {
            k_xy = 0.0;
        }
        if self.bypassed(stage_bypass::ANTI_JITTER) {
            aj_xy = 0.0;
        }
        let err_x = traj_state[0] - est.x;
        let err_y = traj_state[1] - est.y;
        let mut ctrl = Vector2f::new(err_x * k_xy, err_y * k_xy);
        let ctrl_norm = ctrl.norm();
        if ctrl_norm > max_xy {
            ctrl *= max_xy / ctrl_norm;
        }
        let scale_xy = anti_jitter_scale(hypotf(err_x, err_y), aj_xy);
        ctrl *= scale_xy;
        let p_xy_local = rotate2(-heading) * ctrl;
        vel_xy += p_xy_local;
        acc_xy *= scale_xy;

        // W
        let [mut k_w, max_w, mut aj_w, mut k_vel_w] = [
            self.pos_fb_w[0],
            self.pos_fb_w[1],
            self.pos_fb_w[2],
            self.pos_fb_w[3],
        ];
        if self.bypassed(stage_bypass::W_FB) {
            k_w = 0.0;
            k_vel_w = 0.0;
        }
        if self.bypassed(stage_bypass::ANTI_JITTER) {
            aj_w = 0.0;
        }
        let orient_err = remainderf(traj_heading - heading, 2.0 * PI);
        let pos_ctrl_w = (orient_err * k_w).clamp(-max_w, max_w);
        let scale_w = anti_jitter_scale(fabsf(orient_err), aj_w);
        let ang_vel_err = traj_state[5] - est[5];
        let vel_w = traj_state[5] + (pos_ctrl_w + ang_vel_err * k_vel_w) * scale_w;
        let acc_w = traj_accel.z * scale_w;

        let dbg = &mut self.tracking_debug;
        dbg.scale_xy = scale_xy;
        dbg.scale_w = scale_w;
        dbg.p_xy_local = p_xy_local;
        dbg.p_w = pos_ctrl_w * scale_w;
        dbg.rate_fb_w = ang_vel_err * k_vel_w * scale_w;

        ManeuverSetpoints {
            body_vel: Vector3f::new(vel_xy.x, vel_xy.y, vel_w),
            body_accel: Vector3f::new(acc_xy.x, acc_xy.y, acc_w),
            body_vel_ref: Vector3f::new(vel_xy.x, vel_xy.y, traj_state[5] + pos_ctrl_w * scale_w),
        }
    }

    fn tracking_error_exceeded(&self) -> bool {
        let traj_state = match self.trajectory.as_ref() {
            Some(t) => t.sample().0,
            None => return false,
        };
        let traj_state_pos: Vector3f = traj_state.fixed_rows::<3>(0).into();
        let traj_state_vel: Vector3f = traj_state.fixed_rows::<3>(3).into();
        let pos_estimate: Vector3f = self.state_estimate.fixed_rows::<3>(0).into();
        let vel_estimate: Vector3f = self.state_estimate.fixed_rows::<3>(3).into();
        let linear_pos_error = hypotf(
            traj_state_pos.x - pos_estimate.x,
            traj_state_pos.y - pos_estimate.y,
        );
        let angular_pos_error = fabsf(remainderf(traj_state_pos.z - pos_estimate.z, 2.0 * PI));
        let linear_vel_error = hypotf(
            traj_state_vel.x - vel_estimate.x,
            traj_state_vel.y - vel_estimate.y,
        );
        let angular_vel_error = fabsf(traj_state_vel.z - vel_estimate.z);
        linear_pos_error > self.tracking_divergence_thresh[0]
            || angular_pos_error > self.tracking_divergence_thresh[1]
            || linear_vel_error > self.tracking_divergence_thresh[2]
            || angular_vel_error > self.tracking_divergence_thresh[3]
    }

    /// Replaces the state estimator with one built from these parameters if they are
    /// consistent (the EKF delay is a whole number of ticks, fits the buffer and covers
    /// the vision max age), then resets it. Otherwise the estimator is left unchanged.
    pub fn rebuild_state_estimator(
        &mut self,
        ekf: BufferedEKFParams,
        vision: VisionFilterParams,
        odometer: OdometerParams,
    ) {
        let delay_ticks = ekf.ekf_delay_us.checked_div(ekf.dt_us).unwrap_or(0);
        let valid = ekf.dt_us > 0
            && ekf.ekf_delay_us.is_multiple_of(ekf.dt_us)
            && delay_ticks >= 1
            && (delay_ticks as usize) < DEFAULT_EKF_BUFF_LEN - 1
            && ekf.corr_coef > 0.0
            && ekf.ekf_delay_us as u64 >= vision.max_age_acceptance_us;
        if !valid {
            log_warn!("rejected an inconsistent state estimator configuration");
            return;
        }
        let estimator_params = self.state_estimator.params;
        let mut state_estimator = StateEstimator::new(
            BufferedEKF::new(ekf, SVector::<f32, 3>::zeros(), SVector::<f32, 3>::zeros()),
            VisionFilter::new(vision),
            Odometer::new(odometer),
        );
        state_estimator.params = estimator_params;
        self.state_estimator = state_estimator;
        self.reset();
    }
}

/// Linear 0..1 ramp over
/// [0, thresh], 1 above it (and always 1 when the threshold is disabled).
fn anti_jitter_scale(err_abs: f32, thresh: f32) -> f32 {
    if thresh <= 0.0 {
        1.0
    } else {
        (err_abs / thresh).clamp(0.0, 1.0)
    }
}

/// 2D rotation by `angle` (counter-clockwise).
fn rotate2(angle: f32) -> SMatrix<f32, 2, 2> {
    let (s, c) = (sinf(angle), cosf(angle));
    SMatrix::<f32, 2, 2>::new(c, -s, s, c)
}

/// Vision gate radius slack: the part of the base radius above max linear velocity
/// times the max vision age.
pub fn vision_accept_radius_slack(vision: &VisionFilterParams) -> f32 {
    vision.accept_radius_base_m
        - DEFAULT_MAX_VEL_LINEAR * vision.max_age_acceptance_us as f32 * 1e-6
}
