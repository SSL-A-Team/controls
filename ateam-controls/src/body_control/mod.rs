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
use self::context::{ControlContext, DivergenceEvent, EstimateUpdate, TrackingDivergenceState};
use self::maneuvers::{requires_vision, ManeuverManager};
use self::output_stage::{OutputInput, OutputStage, WheelSetpoints};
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

        // 1. Thermal derating of the feed-forward current limits from the
        //    currents the motors actually applied (feed-forward + velocity loop).
        self.thermal.update(&sensors.wheel_current_applied, dt);
        let current_limits =
            self.thermal.ff_limits(self.control_context.params.wheel_ff_current_limit);
        self.control_context.wheel_ff_current_limits = current_limits;

        // 2. State estimate. When vision comes online the estimate jumps to it,
        //    so restart the trajectory from the new estimate instead of tracking
        //    the jump.
        if let Some(v) = &sensors.vision {
            self.last_vision_meas = v.meas;
        }
        let est = match self.control_context.update_state_estimate(
            sensors.t_us,
            sensors.vision.as_ref(),
            sensors.wheel_vel,
            sensors.imu_gyro_w,
            sensors.imu_accel_x,
            sensors.imu_accel_y,
        ) {
            Ok(est) => est,
            Err(e) => return self.wheel_output(cmd, sensors, Err(e)),
        };
        self.control_context.update_yaw_rate_filter();
        if est.vision_came_online {
            self.control_context.reset_trajectory();
        }

        // 3. Hold the maneuver while halted (SSL HALT), recovering from a
        //    trajectory divergence (e.g. a collision), off or e-stop braking, or
        //    commanded into a maneuver that requires vision while vision is
        //    inactive. The wheels are braked or off instead. Progressing the
        //    maneuver anyway would keep advancing its trajectory clock and publish
        //    telemetry implying motion the robot is not performing. When the hold
        //    clears, the maneuver re-enters and replans from the estimate. The
        //    divergence state is the previous tick's decision.
        self.vision_hold =
            requires_vision(&cmd.maneuver) && !self.control_context.vision_active();
        let hold = self.vision_hold
            || cmd.halt
            || self.tracking_divergence_recovery_active()
            || matches!(cmd.maneuver, ManeuverCommand::Off | ManeuverCommand::EStopBrake);

        // 4. Maneuver: plan or continue the trajectory, then tracking feedback.
        let setpoints = if hold {
            self.maneuver_manager.reset();
            self.control_context.reset_trajectory();
            context::ManeuverSetpoints::zero()
        } else {
            match self.maneuver_manager.tick(cmd.maneuver, &mut self.control_context) {
                Ok(sp) => sp,
                Err(e) => return self.wheel_output(cmd, sensors, Err(e)),
            }
        };

        // 5. Divergence supervision: a large unexpected tracking error trips into
        //    a braking recovery; once the wheels stop, tracking replans from the
        //    estimate. Only the trajectory is reset: reinitializing the estimator
        //    would drop the vision lock, and the jump when vision reseeds could
        //    trip another divergence.
        let divergence = self
            .control_context
            .update_tracking_divergence_recovery(sensors.wheel_vel);
        if divergence == DivergenceEvent::Recovered {
            self.control_context.reset_trajectory();
        }

        // 6. Body velocity limits: SSL STOP speed limit (after the feedback, so it
        //    cannot overshoot to recover tracking error), then the body clamp.
        let (body_vel, vel_clamped) =
            clamp_body_vel(stop_state_limit(setpoints.body_vel, cmd.stop));
        self.body_vel_out = body_vel;
        self.body_accel_out = setpoints.body_accel;

        // 7. Feed-forward output stage.
        let wheel = self.output_stage.update(
            &self.control_context.robot_model,
            &OutputInput {
                output_heading: self.control_context.output_heading(),
                body_vel,
                body_accel: setpoints.body_accel,
                rate_fb_w: setpoints.rate_fb_w,
                current_limits,
                slip_comp: self.control_context.params.wheel_slip_comp,
            },
        );
        self.wheel_vel_out = wheel.vel;
        self.wheel_current_out = wheel.current;
        self.wheel_torque_out = wheel.torque;
        self.telemetry = self.snapshot_telemetry(&est, &wheel, !hold);

        // 8. Wheel mode: off, active brake or drive.
        self.wheel_output(cmd, sensors, Ok((vel_clamped, wheel.accel_limited)))
    }

    /// Select the wheel mode and setpoints. On an error the drive setpoints are
    /// the previous tick's.
    fn wheel_output(
        &mut self,
        cmd: &BodyCommand,
        sensors: &SensorInput,
        result: Result<(bool, bool), ControlsError>,
    ) -> WheelOutput {
        let (mode, current, vel) = match wheel_mode(cmd, self.active_brake_requested()) {
            WheelMode::Off => {
                self.brake.reset();
                (WheelMode::Off, Vector4f::zeros(), Vector4f::zeros())
            }
            WheelMode::Brake => {
                let current = self.brake.compute(sensors.wheel_vel, self.control_context.dt);
                (WheelMode::Brake, current, Vector4f::zeros())
            }
            WheelMode::Drive => {
                self.brake.reset();
                (WheelMode::Drive, self.wheel_current_out, self.wheel_vel_out)
            }
        };
        let (vel_clamped, accel_clamped, error) = match result {
            Ok((v, a)) => (v, a, None),
            Err(e) => (false, false, Some(e)),
        };
        WheelOutput { mode, vel, current, vel_clamped, accel_clamped, error }
    }

    /// Telemetry for this tick. Vision is reported when the buffered EKF applies
    /// the measurement; one present at the horizon but too old to use is
    /// reported via `vision_old` instead.
    fn snapshot_telemetry(
        &self,
        est: &EstimateUpdate,
        wheel: &WheelSetpoints,
        maneuver_active: bool,
    ) -> ControllerTelemetry {
        let ctx = &self.control_context;
        let applied_vision = ctx.applied_vision_measurement();
        let traj_sample = ctx.trajectory.as_ref().map(|t| t.sample().0);
        ControllerTelemetry {
            vision_update: matches!(applied_vision, Some((_, _, true))),
            vision_old: matches!(applied_vision, Some((_, _, false))),
            vision_insert_age_us: applied_vision.map(|(_, age_us, _)| age_us).unwrap_or(0),
            vision_pos: applied_vision.map(|(meas, _, _)| meas).unwrap_or(self.last_vision_meas),
            imu_input: ctx.imu_input,
            pos_ekf: est.pos_ekf,
            vel_ekf_local: est.vel_ekf_local,
            pos_est: ctx.state_estimate.fixed_rows::<3>(0).into(),
            vel_est_local: ctx.state_estimate_vel_local,
            traj_pos: traj_sample.map(|s| s.fixed_rows::<3>(0).into()).unwrap_or_default(),
            traj_vel: traj_sample.map(|s| s.fixed_rows::<3>(3).into()).unwrap_or_default(),
            traj_accel_local: wheel.accel_local,
            vel_u: self.body_vel_out,
            accel_u_local: wheel.accel_u_local,
            maneuver_active,
        }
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

/// Wheel mode for `cmd`: off for `Off`, the active brake for HALT, e-stop or
/// when the controller requests it (`brake_requested`), else drive.
pub fn wheel_mode(cmd: &BodyCommand, brake_requested: bool) -> WheelMode {
    if cmd.maneuver == ManeuverCommand::Off {
        WheelMode::Off
    } else if cmd.halt
        || cmd.emergency_stop
        || cmd.maneuver == ManeuverCommand::EStopBrake
        || brake_requested
    {
        WheelMode::Brake
    } else {
        WheelMode::Drive
    }
}

/// SSL STOP state: limit the linear speed to `STOP_STATE_LINEAR_SPEED_LIMIT`
/// when `stop` is set, keeping the direction.
pub fn stop_state_limit(vel: Vector3f, stop: bool) -> Vector3f {
    let mut vel = vel;
    if stop {
        let linear_speed = vel.xy().norm();
        if linear_speed > STOP_STATE_LINEAR_SPEED_LIMIT {
            let scale = STOP_STATE_LINEAR_SPEED_LIMIT / linear_speed;
            vel.x *= scale;
            vel.y *= scale;
        }
    }
    vel
}

/// Clamp each axis of the body velocity to `BODY_VEL_CLAMP_*`. Returns the
/// clamped velocity and whether any axis was clamped.
pub fn clamp_body_vel(vel: Vector3f) -> (Vector3f, bool) {
    let clamped = Vector3f::new(
        vel.x.clamp(-BODY_VEL_CLAMP_LINEAR, BODY_VEL_CLAMP_LINEAR),
        vel.y.clamp(-BODY_VEL_CLAMP_LINEAR, BODY_VEL_CLAMP_LINEAR),
        vel.z.clamp(-BODY_VEL_CLAMP_ANGULAR, BODY_VEL_CLAMP_ANGULAR),
    );
    (clamped, clamped != vel)
}

fn check_std(std: &[f32]) -> Result<(), ControlsError> {
    if std.iter().all(|s| s.is_finite() && *s >= 0.0) {
        Ok(())
    } else {
        Err(ControlsError::InvalidInput)
    }
}
