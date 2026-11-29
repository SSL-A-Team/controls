//! Body motion controller: maneuvers, trajectory tracking, feed-forward output
//! stage and supervision, independent of the robot hardware.

pub mod active_brake;
pub mod output_stage;
pub mod params;
pub mod pid;
pub mod thermal;
pub mod command;
pub mod context;
pub mod maneuvers;

use self::active_brake::ActiveBrakeController;
use self::command::{BodyCommand, ManeuverCommand};
use self::context::{ControlContext, TrackingDivergenceState};
use self::maneuvers::{requires_vision, ManeuverManager};
use self::output_stage::OutputStage;
use self::params::{
    ControllerParams, BODY_VEL_CLAMP_ANGULAR, BODY_VEL_CLAMP_LINEAR, STOP_STATE_LINEAR_SPEED_LIMIT,
};
use self::thermal::WheelThermalBudget;
use crate::robot_model::RobotPhysicalParams;
use crate::state_estimation::VisionSample;
use crate::trajectory::Trajectory;
use crate::{sqrtf, ControlsError, Vector3f, Vector4f, Vector6f};

/// Sensor inputs for one control tick.
#[derive(Clone, Copy, Debug, Default)]
pub struct SensorInput {
    /// Robot clock (us). Must advance by the control period every tick.
    pub t_us: u64,
    /// New vision measurement received this tick, if any.
    pub vision: Option<VisionSample>,
    /// Measured wheel velocities (rad/s), FL, BL, BR, FR.
    pub wheel_vel: Vector4f,
    /// Wheel currents the motors applied (A), for the thermal budget.
    pub wheel_current_applied: Vector4f,
    /// Gyro yaw rate (rad/s).
    pub imu_gyro_w: f32,
    /// Accelerometer, robot frame (m/s^2).
    pub imu_accel_x: f32,
    pub imu_accel_y: f32,
}

/// How the wheels are driven this tick.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(C)]
pub enum WheelMode {
    /// Motors off (coast); the setpoints are zero.
    #[default]
    Off,
    /// Active brake: current only (`WheelOutput::current`), velocity loop off.
    Brake,
    /// Velocity setpoint with current feed-forward.
    Drive,
}

/// Wheel commands for one control tick (FL, BL, BR, FR).
#[derive(Clone, Copy, Debug, Default)]
pub struct WheelOutput {
    pub mode: WheelMode,
    /// Wheel velocity setpoint (rad/s).
    pub vel: Vector4f,
    /// Wheel current feed-forward (A).
    pub current: Vector4f,
    /// The commanded body velocity was clamped.
    pub vel_clamped: bool,
    /// The feed-forward acceleration was clamped or scaled to the current budget.
    pub accel_clamped: bool,
    /// The update failed; `vel`/`current` hold the previous tick's maneuver
    /// outputs (or the brake).
    pub error: Option<ControlsError>,
}

/// Per-tick controller state for telemetry. Updated only by ticks that succeed.
#[derive(Clone, Copy, Debug, Default)]
pub struct ControllerTelemetry {
    /// The EKF applied a vision measurement at its horizon this tick.
    pub vision_update: bool,
    /// A vision measurement reached the EKF horizon but was too old to apply.
    pub vision_old: bool,
    /// Age (us) of that vision measurement when it was inserted.
    pub vision_insert_age_us: u32,
    /// That vision measurement, else the last received one.
    pub vision_pos: Vector3f,
    /// IMU input to the estimator, bias removed: [accel_x, accel_y, gyro_w].
    pub imu_input: Vector3f,
    /// EKF state at the buffer horizon: global position, local velocity.
    pub pos_ekf: Vector3f,
    pub vel_ekf_local: Vector3f,
    /// Present-time estimate: global position, local velocity.
    pub pos_est: Vector3f,
    pub vel_est_local: Vector3f,
    /// Trajectory state at the start of the next tick (zero without a trajectory).
    pub traj_pos: Vector3f,
    pub traj_vel: Vector3f,
    /// Commanded acceleration in the output (local) frame.
    pub traj_accel_local: Vector3f,
    /// Commanded (clamped) global body velocity.
    pub vel_u: Vector3f,
    /// Body acceleration the wheel current output produces (local frame).
    pub accel_u_local: Vector3f,
    /// The maneuver ran this tick (it was not held).
    pub maneuver_active: bool,
}

/// The body motion controller: state estimation, maneuvers and trajectory
/// tracking, the feed-forward output stage, thermal derating and supervision
/// (vision hold, divergence recovery, active brake). Hardware independent:
/// call [`BodyController::tick`] every `dt` with the sensor readings and apply
/// the returned [`WheelOutput`].
pub struct BodyController {
    pub control_context: ControlContext,
    pub maneuver_manager: ManeuverManager,
    output_stage: OutputStage,
    thermal: WheelThermalBudget,
    brake: ActiveBrakeController,
    body_vel_out: Vector3f,
    body_accel_out: Vector3f,
    wheel_vel_out: Vector4f,
    wheel_torque_out: Vector4f,
    wheel_current_out: Vector4f,
    last_vision_meas: Vector3f,
    telemetry: ControllerTelemetry,
    /// Commanded maneuver requires vision and vision is inactive: maneuvers are
    /// held and the wheels active-braked.
    vision_hold: bool,
}

impl BodyController {
    /// Controller for a tick period of `dt` seconds. The estimator runs at
    /// `defaults::DEFAULT_CONTROL_DT_US`, which `dt` must match.
    pub fn new(dt: f32) -> BodyController {
        BodyController {
            control_context: ControlContext::new(dt),
            maneuver_manager: ManeuverManager::new(),
            output_stage: OutputStage::new(dt),
            thermal: WheelThermalBudget::new(),
            brake: ActiveBrakeController::new(),
            body_vel_out: Vector3f::zeros(),
            body_accel_out: Vector3f::zeros(),
            wheel_vel_out: Vector4f::zeros(),
            wheel_torque_out: Vector4f::zeros(),
            wheel_current_out: Vector4f::zeros(),
            last_vision_meas: Vector3f::zeros(),
            telemetry: ControllerTelemetry::default(),
            vision_hold: false,
        }
    }

    /// Reset the estimator, maneuver, trajectory and output state. The thermal
    /// budget is kept: the motors stay warm.
    pub fn reset(&mut self) {
        self.control_context.reset();
        self.maneuver_manager.reset();
        self.output_stage.reset();
        self.body_vel_out = Vector3f::zeros();
        self.body_accel_out = Vector3f::zeros();
        self.wheel_vel_out = Vector4f::zeros();
        self.wheel_torque_out = Vector4f::zeros();
        self.wheel_current_out = Vector4f::zeros();
        self.telemetry = ControllerTelemetry::default();
    }

    pub fn vision_active(&self) -> bool {
        self.control_context.vision_active()
    }

    /// True while recovering from a trajectory divergence (e.g. a collision);
    /// the wheels are active-braked. Reset happens automatically once the
    /// wheels stop.
    pub fn tracking_divergence_recovery_active(&self) -> bool {
        self.control_context.tracking_divergence_state == TrackingDivergenceState::Recovering
    }

    /// True when the controller brakes instead of running the maneuver:
    /// divergence recovery, or a vision-required maneuver is commanded while
    /// vision is inactive.
    pub fn active_brake_requested(&self) -> bool {
        self.tracking_divergence_recovery_active() || self.vision_hold
    }

    /// Run one control tick.
    pub fn tick(&mut self, cmd: &BodyCommand, sensors: &SensorInput) -> WheelOutput {
        let dt = self.control_context.dt;
        // Thermal derating of the feed-forward current limits from the currents
        // the motors actually applied (feed-forward + velocity loop).
        self.thermal.update(&sensors.wheel_current_applied, dt);
        self.control_context.wheel_ff_current_limits =
            self.thermal.ff_limits(self.control_context.params.wheel_ff_current_limit);

        let result = self.update(cmd, sensors);

        let off = cmd.maneuver == ManeuverCommand::Off;
        let brake = !off
            && (cmd.halt
                || cmd.emergency_stop
                || cmd.maneuver == ManeuverCommand::EStopBrake
                || self.active_brake_requested());
        let (mode, current, vel) = if off {
            self.brake.reset();
            (WheelMode::Off, Vector4f::zeros(), Vector4f::zeros())
        } else if brake {
            (WheelMode::Brake, self.brake.compute(sensors.wheel_vel, dt), Vector4f::zeros())
        } else {
            self.brake.reset();
            (WheelMode::Drive, self.wheel_current_out, self.wheel_vel_out)
        };
        let (vel_clamped, accel_clamped, error) = match result {
            Ok((v, a)) => (v, a, None),
            Err(e) => (false, false, Some(e)),
        };
        WheelOutput { mode, vel, current, vel_clamped, accel_clamped, error }
    }

    /// Estimator, maneuver and output stage update. Returns whether the body
    /// velocity and the feed-forward acceleration were clamped.
    fn update(
        &mut self,
        cmd: &BodyCommand,
        sensors: &SensorInput,
    ) -> Result<(bool, bool), ControlsError> {
        if let Some(v) = &sensors.vision {
            self.last_vision_meas = v.meas;
        }
        let state_prediction = self.control_context.update_state_estimate(
            sensors.t_us,
            sensors.vision.as_ref(),
            sensors.wheel_vel,
            sensors.imu_gyro_w,
            sensors.imu_accel_x,
            sensors.imu_accel_y,
        )?;

        // While the robot is halted (SSL HALT game state), recovering from a
        // trajectory divergence (e.g. a collision), or commanded into a maneuver
        // that requires vision while vision is inactive, the wheels are braked
        // instead of following the maneuver outputs. Progressing the
        // maneuver anyway would keep advancing its trajectory clock and publish
        // telemetry (trajectory position/vel, commanded velocity/accel, maneuver state)
        // implying motion the robot is not performing, which is confusing to
        // observe. Hold the maneuver in a reset state and emit zero setpoints;
        // when the state clears, the maneuver re-enters and replans from the
        // current state estimate.
        //
        // The divergence-recovery state is read before running its state machine
        // below, so it reflects the decision made on the previous tick.
        self.vision_hold =
            requires_vision(&cmd.maneuver) && !self.control_context.vision_active();
        let hold_maneuvers = self.vision_hold
            || cmd.halt
            || self.control_context.tracking_divergence_state
                == TrackingDivergenceState::Recovering
            || cmd.maneuver == ManeuverCommand::Off
            || cmd.maneuver == ManeuverCommand::EStopBrake;

        let setpoints = if hold_maneuvers {
            self.maneuver_manager.reset();
            self.control_context.reset_trajectory();
            context::ManeuverSetpoints::zero()
        } else {
            self.maneuver_manager.tick(cmd.maneuver, &mut self.control_context)?
        };

        // Trajectory-divergence recovery: a large unexpected tracking error (e.g.
        // a collision) trips into a braking recovery; the controller resets only
        // after braking finishes, then tracking replans from the fresh estimate.
        self.control_context
            .update_tracking_divergence_recovery(sensors.wheel_vel);

        self.body_vel_out = setpoints.body_vel;
        let rate_fb_w = setpoints.rate_fb_w;
        self.body_accel_out = setpoints.body_accel;

        // SSL stop state: clamp linear speed after control policy output so feedback
        // loops cannot overshoot to recover trajectory error.
        if cmd.stop {
            let linear_speed = self.body_vel_out.xy().norm();
            if linear_speed > STOP_STATE_LINEAR_SPEED_LIMIT {
                let scale = STOP_STATE_LINEAR_SPEED_LIMIT / linear_speed;
                self.body_vel_out.x *= scale;
                self.body_vel_out.y *= scale;
            }
        }

        // Clamp body-level velocity before converting to wheel velocity setpoints.
        let vel_clamped_x = self
            .body_vel_out
            .x
            .clamp(-BODY_VEL_CLAMP_LINEAR, BODY_VEL_CLAMP_LINEAR);
        let vel_clamped_y = self
            .body_vel_out
            .y
            .clamp(-BODY_VEL_CLAMP_LINEAR, BODY_VEL_CLAMP_LINEAR);
        let vel_clamped_z = self
            .body_vel_out
            .z
            .clamp(-BODY_VEL_CLAMP_ANGULAR, BODY_VEL_CLAMP_ANGULAR);
        let vel_clamped = vel_clamped_x != self.body_vel_out.x
            || vel_clamped_y != self.body_vel_out.y
            || vel_clamped_z != self.body_vel_out.z;
        self.body_vel_out = Vector3f::new(vel_clamped_x, vel_clamped_y, vel_clamped_z);

        // Feed-forward output stage, in the local frame (heading advanced by
        // half a period).
        let wheel = self.output_stage.update(
            &self.control_context.robot_model,
            self.control_context.output_heading(),
            self.body_vel_out,
            self.body_accel_out,
            rate_fb_w,
            &self.control_context.wheel_ff_current_limits,
            self.control_context.params.wheel_slip_comp,
        );
        self.wheel_vel_out = wheel.vel;
        self.wheel_current_out = wheel.current;
        self.wheel_torque_out = wheel.torque;

        // Report vision when the buffered EKF applies the measurement. A
        // measurement present at the horizon but too old to use is reported via
        // `vision_old` instead of `vision_update`.
        let ctx = &self.control_context;
        let applied_vision = ctx.applied_vision_measurement();
        let traj_sample = ctx.trajectory.as_ref().map(|t| t.sample().0);
        self.telemetry = ControllerTelemetry {
            vision_update: matches!(applied_vision, Some((_, _, true))),
            vision_old: matches!(applied_vision, Some((_, _, false))),
            vision_insert_age_us: applied_vision.map(|(_, age_us, _)| age_us).unwrap_or(0),
            vision_pos: applied_vision.map(|(meas, _, _)| meas).unwrap_or(self.last_vision_meas),
            imu_input: ctx.imu_input,
            pos_ekf: state_prediction.fixed_rows::<3>(0).into(),
            vel_ekf_local: state_prediction.fixed_rows::<3>(3).into(),
            pos_est: ctx.state_estimate.fixed_rows::<3>(0).into(),
            vel_est_local: ctx.state_estimate_vel_local,
            traj_pos: traj_sample.map(|s| s.fixed_rows::<3>(0).into()).unwrap_or_default(),
            traj_vel: traj_sample.map(|s| s.fixed_rows::<3>(3).into()).unwrap_or_default(),
            traj_accel_local: wheel.accel_local,
            vel_u: self.body_vel_out,
            accel_u_local: wheel.accel_u_local,
            maneuver_active: !hold_maneuvers,
        };

        Ok((vel_clamped, wheel.accel_limited))
    }

    /// Per-tick telemetry from the last successful tick.
    pub fn telemetry(&self) -> &ControllerTelemetry {
        &self.telemetry
    }

    /// Present-time state estimate: global [x, y, theta, vx, vy, w].
    pub fn state_estimate(&self) -> Vector6f {
        self.control_context.state_estimate
    }

    /// Present-time velocity estimate in the robot frame [vx, vy, w].
    pub fn state_estimate_vel_local(&self) -> Vector3f {
        self.control_context.state_estimate_vel_local
    }

    /// Commanded (clamped) global body velocity of the last tick.
    pub fn body_vel_out(&self) -> Vector3f {
        self.body_vel_out
    }

    /// Wheel torques (N*m) of the maneuver's current feed-forward.
    pub fn wheel_torques(&self) -> Vector4f {
        self.wheel_torque_out
    }

    /// Fraction of each wheel's thermal budget in use.
    pub fn thermal_used_fraction(&self) -> Vector4f {
        self.thermal.used_fraction()
    }

    // -----------------------------------------------------------------------
    // Parameters. Setters validate and return `InvalidInput` without changing
    // anything on bad values. Call `reset()` after changing parameters.
    // -----------------------------------------------------------------------

    pub fn params(&self) -> ControllerParams {
        self.control_context.params
    }

    pub fn set_params(&mut self, params: ControllerParams) -> Result<(), ControlsError> {
        params.validate()?;
        self.control_context.params = params;
        Ok(())
    }

    pub fn physical_params(&self) -> RobotPhysicalParams {
        self.control_context.robot_model.get_params()
    }

    pub fn set_physical_params(&mut self, params: RobotPhysicalParams) -> Result<(), ControlsError> {
        self.control_context.robot_model.update_params(params)
    }

    /// EKF process noise std [pos_linear (m), pos_angular (rad), vel_linear (m/s)].
    pub fn ekf_process_std(&self) -> [f32; 3] {
        let q = self.control_context.state_estimator.ekf.get_params().q;
        [sqrtf(q[(0, 0)]), sqrtf(q[(2, 2)]), sqrtf(q[(3, 3)])]
    }

    /// Set the EKF process noise std (see [`Self::ekf_process_std`]). Restarts
    /// the state estimator.
    pub fn set_ekf_process_std(&mut self, std: [f32; 3]) -> Result<(), ControlsError> {
        check_std(&std)?;
        let [pos_lin, pos_ang, vel_lin] = std.map(|s| s * s);
        let mut p = self.control_context.state_estimator.ekf.get_params();
        p.q = crate::Matrix5f::from_diagonal(&crate::Vector5f::from([
            pos_lin, pos_lin, pos_ang, vel_lin, vel_lin,
        ]));
        self.control_context.state_estimator.set_ekf_params(p);
        self.control_context.reset();
        Ok(())
    }

    /// EKF vision measurement std [linear (m), angular (rad)].
    pub fn ekf_measurement_std(&self) -> [f32; 2] {
        let r = self.control_context.state_estimator.ekf.get_params().r;
        [sqrtf(r[(0, 0)]), sqrtf(r[(2, 2)])]
    }

    /// Set the EKF vision measurement std (see [`Self::ekf_measurement_std`]).
    /// Restarts the state estimator.
    pub fn set_ekf_measurement_std(&mut self, std: [f32; 2]) -> Result<(), ControlsError> {
        check_std(&std)?;
        let [lin, ang] = std.map(|s| s * s);
        let mut p = self.control_context.state_estimator.ekf.get_params();
        p.r = crate::Matrix3f::from_diagonal(&Vector3f::new(lin, lin, ang));
        self.control_context.state_estimator.set_ekf_params(p);
        self.control_context.reset();
        Ok(())
    }

    /// Consecutive stable vision samples required to seed the estimator.
    pub fn vision_seed_samples(&self) -> usize {
        self.control_context.state_estimator.vision_filter.get_params().seed_samples
    }

    /// Set the vision seed sample count, clamped to the vision buffer length.
    /// Takes effect on the next vision reseed.
    pub fn set_vision_seed_samples(&mut self, samples: usize) {
        let est = &mut self.control_context.state_estimator;
        let mut params = est.vision_filter.get_params();
        params.seed_samples = samples.clamp(1, crate::defaults::DEFAULT_VISION_BUFF_LEN);
        est.set_vision_filter_params(params);
    }
}

fn check_std(std: &[f32]) -> Result<(), ControlsError> {
    if std.iter().all(|s| s.is_finite() && *s >= 0.0) {
        Ok(())
    } else {
        Err(ControlsError::InvalidInput)
    }
}
