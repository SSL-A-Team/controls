//! Tracking context shared by the maneuvers: the state estimate, the active
//! trajectory and its tracking feedback, and divergence supervision.

use super::command::ManeuverCommand;
use super::output_stage;
use super::params::{
    ControllerParams, DEFAULT_WHEEL_FF_CURRENT_LIMIT_A, FF_ACCEL_LOOKAHEAD_S,
    TRACKING_DIVERGENCE_RECOVERY_REST_TICKS, TRACKING_DIVERGENCE_RECOVERY_REST_WHEEL_VEL,
    TRAJ_RESET_ERROR_XY, YAW_RATE_FB_LPF_HZ,
};
use crate::defaults::{DEFAULT_EKF_BUFF_LEN, DEFAULT_VISION_BUFF_LEN};
use crate::robot_model::{RobotModel, RobotPhysicalParams};
use crate::state_estimation::{StateEstimator, VisionSample};
use crate::trajectory::{TrackedTrajectory, Trajectory};
use crate::velocity_ramp::{VelocityFrame, VelocityRamp};
use crate::{ControlsError, Vector2f, Vector3f, Vector4f, Vector6f};
use core::f32::consts::PI;
use libm::{fabsf, hypotf, remainderf};

/// State estimator type used by the body controller.
pub type BodyStateEstimator = StateEstimator<DEFAULT_EKF_BUFF_LEN, DEFAULT_VISION_BUFF_LEN>;

/// Body-frame setpoints produced by a maneuver each tick.
/// The output stage applies friction compensation and wheel transforms.
#[derive(Copy, Clone, Default)]
pub struct ManeuverSetpoints {
    pub body_vel: Vector3f,
    pub body_accel: Vector3f,
    /// Part of `body_vel.z` that is yaw-rate (gyro) feedback. Kept out of the
    /// friction compensation input, where it turned gyro noise into accel jitter.
    pub rate_fb_w: f32,
}

impl ManeuverSetpoints {
    pub fn zero() -> Self {
        Self {
            body_vel: Vector3f::zeros(),
            body_accel: Vector3f::zeros(),
            rate_fb_w: 0.0,
        }
    }
}

/// Result of [`ControlContext::update_state_estimate`].
#[derive(Copy, Clone, Debug)]
pub struct EstimateUpdate {
    /// EKF state at the buffer horizon: global position.
    pub pos_ekf: Vector3f,
    /// EKF state at the buffer horizon: velocity in the robot's local frame.
    pub vel_ekf_local: Vector3f,
    /// Vision became active this tick; the estimate jumped to it.
    pub vision_came_online: bool,
}

/// Divergence-recovery transition from [`ControlContext::update_tracking_divergence_recovery`].
#[derive(PartialEq, Eq, Clone, Copy, Debug)]
pub enum DivergenceEvent {
    None,
    /// Tracking diverged; braking starts.
    Tripped,
    /// The wheels stopped; recovery finished and the trajectory should restart
    /// from the estimate.
    Recovered,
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

/// Controller state passed into each maneuver on every tick.
///
/// Owns the KF/robot-model and trajectory state.
/// Maneuvers borrow this via `&mut ControlContext` to call planning and
/// tracking helpers.
pub struct ControlContext {
    pub robot_model: RobotModel,
    pub state_estimator: BodyStateEstimator,
    /// Runtime-tunable controller parameters.
    pub params: ControllerParams,
    /// Effective per-wheel feed-forward current limits (A) after thermal derating;
    /// set by `BodyController` each tick from its `WheelThermalBudget`.
    pub wheel_ff_current_limits: Vector4f,
    /// Active trajectory. t=0 is always "now" (updated via tick each control tick).
    pub trajectory: Option<TrackedTrajectory>,
    /// Last command stored by `run_traj_track`, used to detect command changes.
    pub prev_cmd: Option<ManeuverCommand>,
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
    /// Vision state on the previous tick, to reset the trajectory when vision
    /// comes (back) online and the estimate jumps to it.
    last_vision_active: bool,
    /// Low-passed yaw rate (rad/s) for the angular rate feedback (YAW_RATE_FB_LPF_HZ).
    yaw_rate_fb: f32,
    yaw_rate_fb_alpha: f32,
}

impl ControlContext {
    pub fn new(dt: f32) -> Self {
        Self {
            robot_model: RobotModel::new(RobotPhysicalParams::default())
                .expect("default robot parameters are valid"),
            state_estimator: BodyStateEstimator::default(),
            params: ControllerParams::default(),
            wheel_ff_current_limits: Vector4f::repeat(DEFAULT_WHEEL_FF_CURRENT_LIMIT_A),
            trajectory: None,
            prev_cmd: None,
            trajectory_open_loop: false,
            dt,
            state_estimate: Vector6f::zeros(),
            state_estimate_vel_local: Vector3f::zeros(),
            imu_input: Vector3f::zeros(),
            tracking_divergence_state: TrackingDivergenceState::Normal,
            tracking_recovery_at_rest_ticks: 0,
            last_vision_active: false,
            yaw_rate_fb: 0.0,
            yaw_rate_fb_alpha: {
                let tau = 1.0 / (2.0 * PI * YAW_RATE_FB_LPF_HZ);
                dt / (tau + dt)
            },
        }
    }

    pub fn vision_active(&self) -> bool {
        self.state_estimator.vision_active()
    }

    pub fn applied_vision_measurement(&self) -> Option<(Vector3f, u32, bool)> {
        self.state_estimator.applied_vision()
    }

    /// Reset the estimator, trajectory and supervision state.
    pub fn reset(&mut self) {
        self.state_estimator.init(
            Vector3f::zeros(),
            Vector3f::zeros(),
        );
        self.trajectory = None;
        self.prev_cmd = None;
        self.trajectory_open_loop = false;
        self.tracking_divergence_state = TrackingDivergenceState::Normal;
        self.tracking_recovery_at_rest_ticks = 0;
    }

    /// Clear trajectory and command history without touching the estimator,
    /// so the next tracking maneuver replans from the current state estimate.
    pub fn reset_trajectory(&mut self) {
        self.trajectory = None;
        self.prev_cmd = None;
        self.trajectory_open_loop = false;
    }

    /// Run the state estimator and cache the present-time estimate.
    pub fn update_state_estimate(
        &mut self,
        t_us: u64,
        vision: Option<&VisionSample>,
        wheel_vel_meas: Vector4f,
        imu_gyro_theta_meas: f32,
        imu_accel_x_meas: f32,
        imu_accel_y_meas: f32,
    ) -> Result<EstimateUpdate, ControlsError> {
        let imu = Vector3f::new(imu_accel_x_meas, imu_accel_y_meas, imu_gyro_theta_meas);

        let encoder_vel = self.robot_model.wheel_to_local_vel(&wheel_vel_meas);

        self.state_estimator.tick(
            t_us,
            &imu,
            &encoder_vel,
            vision,
        ).map_err(|_| ControlsError::SingularMatrix)?;

        let mut state_est = Vector6f::zeros();
        state_est.fixed_rows_mut::<3>(0).copy_from(&self.state_estimator.get_pos());
        state_est.fixed_rows_mut::<3>(3).copy_from(&self.state_estimator.get_vel());
        self.state_estimate = state_est;
        self.state_estimate_vel_local = self.state_estimator.get_vel_local();
        self.imu_input = self.state_estimator.get_imu_input();

        let vision_active = self.state_estimator.vision_active();
        let vision_came_online = vision_active && !self.last_vision_active;
        self.last_vision_active = vision_active;

        Ok(EstimateUpdate {
            pos_ekf: self.state_estimator.get_pos_buff(),
            vel_ekf_local: self.state_estimator.get_vel_buff_local(),
            vision_came_online,
        })
    }

    /// Low-pass the estimated yaw rate for the angular rate feedback
    /// (`YAW_RATE_FB_LPF_HZ`).
    pub fn update_yaw_rate_filter(&mut self) {
        self.yaw_rate_fb += (self.state_estimate[5] - self.yaw_rate_fb) * self.yaw_rate_fb_alpha;
    }

    /// Heading used to rotate the global commanded velocity/accel into the local
    /// frame for the wheel outputs: the estimate advanced by half a control
    /// period, compensating the rotation during the period.
    pub fn output_heading(&self) -> f32 {
        self.state_estimate.z + self.state_estimate[5] * self.dt * 0.5
    }

    // -----------------------------------------------------------------------
    // Trajectory management and tracking
    // -----------------------------------------------------------------------

    /// Trajectory-divergence recovery state machine, run once per control tick
    /// after the maneuver dispatch. While `Recovering`, `BodyController`
    /// commands the active brake.
    ///
    /// - Normal: a large unexpected tracking error (an active trajectory whose
    ///   error exceeds `TRACKING_DIVERGENCE_THRESHOLD`, e.g. a collision knocking the
    ///   robot off course) trips into `Recovering`.
    /// - Recovering: active braking is commanded until all wheels stay below
    ///   `RECOVERY_AT_REST_WHEEL_SPEED` for `RECOVERY_AT_REST_TICKS`, then
    ///   normal operation resumes and `Recovered` is returned: the caller
    ///   resets the trajectory (replanning from the current state estimate). Uses raw encoder wheel speeds, not the KF
    ///   estimate, since divergence implies the estimate is unreliable.
    pub fn update_tracking_divergence_recovery(&mut self, wheel_vel_meas: Vector4f) -> DivergenceEvent {
        match self.tracking_divergence_state {
            TrackingDivergenceState::Normal => {
                if self.trajectory.is_some()
                    && !self.trajectory_open_loop
                    && self.tracking_error_exceeded()
                {
                    self.tracking_divergence_state = TrackingDivergenceState::Recovering;
                    self.tracking_recovery_at_rest_ticks = 0;
                    #[cfg(feature = "defmt")]
                    defmt::warn!("tracking diverged (possible collision), braking");
                    DivergenceEvent::Tripped
                } else {
                    DivergenceEvent::None
                }
            }
            TrackingDivergenceState::Recovering => {
                let at_rest = wheel_vel_meas
                    .iter()
                    .all(|w| fabsf(*w) < TRACKING_DIVERGENCE_RECOVERY_REST_WHEEL_VEL);
                if at_rest {
                    self.tracking_recovery_at_rest_ticks += 1;
                } else {
                    self.tracking_recovery_at_rest_ticks = 0;
                }
                if self.tracking_recovery_at_rest_ticks >= TRACKING_DIVERGENCE_RECOVERY_REST_TICKS {
                    self.tracking_divergence_state = TrackingDivergenceState::Normal;
                    self.tracking_recovery_at_rest_ticks = 0;
                    #[cfg(feature = "defmt")]
                    defmt::warn!("recovery complete, trajectory reset");
                    DivergenceEvent::Recovered
                } else {
                    DivergenceEvent::None
                }
            }
        }
    }

    /// Returns `true` when the stored command differs from `cmd`.
    ///
    /// Always returns `true` when no previous command has been stored, ensuring
    /// a replan on the first tick.
    pub fn command_changed(&self, cmd: &ManeuverCommand) -> bool {
        match &self.prev_cmd {
            None => true,
            Some(prev) => prev != cmd,
        }
    }

    /// Plan or continue a trajectory, run feedback + feed-forward tracking, advance the
    /// trajectory by `dt`, and return body-frame setpoints.
    ///
    /// # Replan decision
    /// A new trajectory is produced by calling `make_traj(seed)` when:
    /// - there is no existing trajectory, OR
    /// - `cmd` differs from the last stored command.
    ///
    /// Tracking error does **not** trigger a replan: a large unexpected error
    /// (e.g. a collision) is handled by the divergence-recovery state machine,
    /// which brakes and then resets (clearing the trajectory).
    ///
    /// # Seed selection
    /// - An existing closed-loop trajectory → seed from its current `sample()`
    ///   state (continuous handoff). Snapping to `state_estimate` would mask
    ///   divergence from the recovery state machine.
    /// - No trajectory, or an open-loop one → seed from `state_estimate`
    ///   (snap to reality; open-loop state was never corrected).
    pub fn run_traj_track<F>(
        &mut self,
        cmd: ManeuverCommand,
        make_traj: F,
    ) -> Result<ManeuverSetpoints, ControlsError>
    where
        F: FnOnce(Vector6f) -> Result<TrackedTrajectory, ControlsError>,
    {
        // Existing closed-loop trajectory → continuous seed from its current state
        // (before this tick's advance), even if the tracking error is high. Never
        // snap to the estimate here: doing so would zero the tracking error and
        // prevent the divergence-recovery state machine from ever detecting a
        // collision.
        // Restart the trajectory from the estimate when the XY tracking error gets
        // large, rather than chasing a trajectory the
        // robot cannot follow. See TRAJ_RESET_ERROR_XY.
        if !self.trajectory_open_loop && self.xy_feedback_saturated() {
            self.trajectory = None;
        }
        let seed_from_traj = !self.trajectory_open_loop;
        self.plan_if_needed(cmd, seed_from_traj, make_traj)?;
        self.trajectory_open_loop = false;

        let traj = self
            .trajectory
            .as_ref()
            .ok_or(ControlsError::InvalidInput)?;
        let (traj_state, mut traj_accel) = traj.sample();

        // Advance the trajectory's internal clock by dt.
        // After this, traj.sample() returns the state at the start of the next tick.
        let dt = self.dt;
        if let Some(traj) = &mut self.trajectory {
            traj.tick(dt);
            if let TrackedTrajectory::BangBang(t) = traj {
                // Feed-forward acceleration as the mean over a short lookahead of the
                // current trajectory. Replanning every tick toward a slowly moving
                // target makes a time-optimal profile brake and re-accelerate at full
                // acceleration on alternate ticks; its instantaneous acceleration then
                // chatters at +/- the limit while the mean is the small acceleration
                // actually needed. Generalizes the one-step mean used for orientation.
                // XY only: averaging the angular profile this long blurred real
                // rotations (heading tracking 0.8 -> 2.7 deg on 90 deg moves); small
                // heading-target changes are already low-passed (OrientTargetLag).
                let mut lookahead = *t;
                lookahead.tick(FF_ACCEL_LOOKAHEAD_S - dt);
                let v_end = lookahead.sample().0;
                traj_accel.x = (v_end[3] - traj_state[3]) / FF_ACCEL_LOOKAHEAD_S;
                traj_accel.y = (v_end[4] - traj_state[4]) / FF_ACCEL_LOOKAHEAD_S;
                traj_accel.z = (t.sample().0[5] - traj_state[5]) / dt;
            } else {
                // Angular acceleration as the mean over
                // the step, so segment switches don't produce full-scale spikes.
                traj_accel.z = (traj.sample().0[5] - traj_state[5]) / dt;
            }
        }

        self.calc_tracking_setpoints(traj_state, traj_accel)
    }

    /// Plan or continue a trajectory and drive it open loop: the setpoints are
    /// the trajectory's own velocity and acceleration, with no position feedback.
    ///
    /// Replans under the same rule as `run_traj_track`, seeded from the current
    /// trajectory state if one exists (open or closed loop), else the estimate.
    /// Accel trajectories get the state-estimate heading each tick, so
    /// `AccelFrame::Body` commands follow the robot's estimated frame.
    pub fn run_traj_open_loop<F>(
        &mut self,
        cmd: ManeuverCommand,
        make_traj: F,
    ) -> Result<ManeuverSetpoints, ControlsError>
    where
        F: FnOnce(Vector6f) -> Result<TrackedTrajectory, ControlsError>,
    {
        self.plan_if_needed(cmd, true, make_traj)?;
        self.trajectory_open_loop = true;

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
        let (traj_state, traj_accel) = traj.sample();
        traj.tick(self.dt);

        Ok(ManeuverSetpoints {
            body_vel: traj_state.fixed_rows::<3>(3).into(),
            body_accel: traj_accel,
            rate_fb_w: 0.0,
        })
    }

    /// Velocity maneuvers: ramp toward `target` (in `frame`) at
    /// `max_accel_linear` / `max_accel_angular` and
    /// output the ramp's velocity and acceleration. No position feedback: only P
    /// on the angular rate error (`POS_FB_W` VEL_K).
    pub fn run_vel_track(
        &mut self,
        cmd: ManeuverCommand,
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

        // No capability cap here (unlike position tracking): without position
        // feedback nothing chases a ramp the robot can't follow, and the output
        // stage's friction-first saturation keeps the acceleration direction, so the
        // robot simply accelerates as hard as the wheels allow.
        let heading = self.state_estimate.z;
        let dt = self.dt;
        let accel_linear = max_accel_linear;
        let make = |seed: Vector6f| {
            Ok(TrackedTrajectory::VelocityRamp(VelocityRamp::new(
                seed,
                heading,
                frame,
                target,
                accel_linear,
                max_accel_angular,
                dt,
            )))
        };
        let mut setpoints = self.run_traj_open_loop(cmd, make)?;
        let k_vel_w = self.params.pos_fb_angular.k_vel;
        let rate_fb_w = (setpoints.body_vel.z - self.yaw_rate_fb) * k_vel_w;
        setpoints.body_vel.z += rate_fb_w;
        setpoints.rate_fb_w = rate_fb_w;
        Ok(setpoints)
    }

    fn xy_feedback_saturated(&self) -> bool {
        let Some(traj) = self.trajectory.as_ref() else {
            return false;
        };
        let traj_pos = traj.sample().0;
        hypotf(traj_pos.x - self.state_estimate.x, traj_pos.y - self.state_estimate.y)
            > TRAJ_RESET_ERROR_XY
    }

    /// Replan when there is no trajectory or `cmd` changed. The seed is the
    /// current trajectory state when `seed_from_traj` and a trajectory exists,
    /// otherwise the state estimate.
    fn plan_if_needed<F>(
        &mut self,
        cmd: ManeuverCommand,
        seed_from_traj: bool,
        make_traj: F,
    ) -> Result<(), ControlsError>
    where
        F: FnOnce(Vector6f) -> Result<TrackedTrajectory, ControlsError>,
    {
        if self.trajectory.is_none() || self.command_changed(&cmd) {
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
        self.prev_cmd = Some(cmd);
        Ok(())
    }

    // -----------------------------------------------------------------------
    // Private helpers
    // -----------------------------------------------------------------------

    /// Feasible linear acceleration for a straight move by `delta_xy` (global) while
    /// the heading turns from `heading_from` to `heading_to`, within the current
    /// per-wheel feed-forward current limits (see `output_stage`).
    pub fn feasible_linear_accel_for_move(
        &self,
        delta_xy: Vector2f,
        heading_from: f32,
        heading_to: f32,
    ) -> f32 {
        output_stage::feasible_linear_accel_for_move(
            &self.robot_model,
            &self.wheel_ff_current_limits,
            delta_xy,
            heading_from,
            heading_to,
        )
    }

    /// Feedback + feed-forward trajectory tracking: compute body-frame setpoints from the
    /// trajectory's current position/velocity/acceleration sample.
    fn calc_tracking_setpoints(
        &mut self,
        traj_state: Vector6f,
        traj_accel: Vector3f,
    ) -> Result<ManeuverSetpoints, ControlsError> {
        // Trajectory tracking in the global frame. Position
        // error feeds the velocity setpoint; the acceleration output is the
        // trajectory feed-forward only. Both fade to zero inside the
        // anti-jitter thresholds so the outputs are exactly zero at rest.
        let state_estimate = self.state_estimate;
        let pos_estimate: Vector3f = state_estimate.fixed_rows::<3>(0).into();
        let traj_pos: Vector3f = traj_state.fixed_rows::<3>(0).into();
        let traj_vel: Vector3f = traj_state.fixed_rows::<3>(3).into();

        // XY: P on position, clamped in magnitude, then anti-jitter scaled.
        let fb_lin = self.params.pos_fb_linear;
        let [k_xy, max_xy, aj_xy] = [fb_lin.k, fb_lin.max, fb_lin.anti_jitter];
        let err_x = traj_pos.x - pos_estimate.x;
        let err_y = traj_pos.y - pos_estimate.y;
        let err_xy = hypotf(err_x, err_y);
        let mut fb_x = err_x * k_xy;
        let mut fb_y = err_y * k_xy;
        let fb_xy = hypotf(fb_x, fb_y);
        if fb_xy > max_xy && fb_xy > 0.0 {
            fb_x *= max_xy / fb_xy;
            fb_y *= max_xy / fb_xy;
        }
        let scale_xy = anti_jitter_scale(err_xy, aj_xy);

        // W: P on orientation (clamped) plus P on angular velocity, anti-jitter
        // scaled by the orientation error.
        let fb_ang = self.params.pos_fb_angular;
        let [k_w, max_w, aj_w, k_vel_w] = [fb_ang.k, fb_ang.max, fb_ang.anti_jitter, fb_ang.k_vel];
        let err_w = remainderf(traj_pos.z - pos_estimate.z, 2.0 * PI);
        let pos_fb_w = (err_w * k_w).clamp(-max_w, max_w);
        let vel_fb_w = (traj_vel.z - self.yaw_rate_fb) * k_vel_w;
        let scale_w = anti_jitter_scale(fabsf(err_w), aj_w);

        let vel_out = Vector3f::new(
            traj_vel.x + fb_x * scale_xy,
            traj_vel.y + fb_y * scale_xy,
            traj_vel.z + (pos_fb_w + vel_fb_w) * scale_w,
        );
        let accel_out = Vector3f::new(
            traj_accel.x * scale_xy,
            traj_accel.y * scale_xy,
            traj_accel.z * scale_w,
        );

        Ok(ManeuverSetpoints {
            body_vel: vel_out,
            body_accel: accel_out,
            rate_fb_w: vel_fb_w * scale_w,
        })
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
        let thresh = self.params.divergence;
        linear_pos_error > thresh.pos_linear
            || angular_pos_error > thresh.pos_angular
            || linear_vel_error > thresh.vel_linear
            || angular_vel_error > thresh.vel_angular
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
