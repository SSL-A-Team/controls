use crate::controller::context::{
    ControlContext, ManeuverSetpoints, TrackingDebug, TrackingDivergenceState, stage_bypass,
};
use crate::controller::encoder_model::EncoderModel;
use crate::{ControlsError, Vector2f, Vector3f, Vector4f, Vector6f, z_rotation_mat};
use libm::hypotf;

// ---------------------------------------------------------------------------
// BodyController
// ---------------------------------------------------------------------------

/// Per-tick values of the output stages (robot frame) for test instrumentation
/// (HF capture, stage tests). Written every tick, never read by the controller.
#[derive(Copy, Clone, Default)]
pub struct OutputDebug {
    /// Tracking output velocity before rotation compensation and clamping.
    pub vel_track: Vector3f,
    /// Acceleration feed-forward part, divided by the output efficiency.
    pub ff_accel: Vector3f,
    /// Friction feed-forward part, divided by the output efficiency.
    pub ff_friction: Vector3f,
    /// Wheel speeds from the commanded velocity, before the encoder model (rad/s).
    pub wheel_vel_kinematic: Vector4f,
    /// Wheel feed-forward current before the slope limit (A).
    pub wheel_current_target: Vector4f,
}

/// Robot body controller: state estimation, maneuver tracking (the maneuver itself is
/// run by the caller, see `control_update`) and the output stages turning the
/// maneuver setpoints into wheel velocity setpoints and feed-forward currents.
pub struct BodyController {
    pub control_context: ControlContext,
    pub body_vel_out: Vector3f,
    pub body_accel_out: Vector3f,
    pub wheel_vel_out: Vector4f,
    pub wheel_torque_out: Vector4f,
    /// Slope-limited wheel current output (A); the slope limiter's state.
    pub wheel_current_out: Vector4f,
    /// Encoder model the local XY velocity command is pre-compensated with.
    enc_model: EncoderModel,
    /// Output stage values of the current tick (test instrumentation).
    pub output_debug: OutputDebug,
    /// Commanded maneuver requires vision and vision is inactive: maneuvers are
    /// held and the control task active-brakes.
    pub vision_hold: bool,
    /// The maneuver was held on the last tick (not run, zero setpoints): the caller
    /// resets its maneuver state.
    pub maneuvers_held: bool,
    /// EKF buffer-horizon state of the last tick: global position, then velocity in
    /// the robot's local frame.
    pub state_prediction: Vector6f,
    /// Local-frame body acceleration the slope-limited wheel torques produce
    /// (m/s^2, rad/s^2), the motor-side `accel_u`.
    pub accel_u_local: Vector3f,
    /// Microsecond clock for the per-stage execution time trace (optional).
    trace_clock: Option<fn() -> u64>,
}

impl BodyController {
    pub fn new(dt: f32) -> BodyController {
        let control_context = ControlContext::new(dt);
        let enc_model = EncoderModel::new(
            dt,
            control_context.params.enc_model_k,
            control_context.params.enc_model_t,
        );
        BodyController {
            control_context,
            vision_hold: false,
            maneuvers_held: false,
            state_prediction: Vector6f::zeros(),
            accel_u_local: Vector3f::zeros(),
            body_vel_out: Vector3f::default(),
            body_accel_out: Vector3f::default(),
            wheel_vel_out: Vector4f::default(),
            wheel_torque_out: Vector4f::default(),
            wheel_current_out: Vector4f::default(),
            enc_model,
            output_debug: OutputDebug::default(),
            trace_clock: None,
        }
    }

    /// Set the microsecond clock `control_update` times its stages with when
    /// `trace` is set. Without one the trace is not logged.
    pub fn set_trace_clock(&mut self, clock: fn() -> u64) {
        self.trace_clock = Some(clock);
    }

    /// Reset the controller state (estimator, trajectory, outputs). The caller resets
    /// its maneuvers.
    pub fn reset(&mut self) {
        self.control_context.reset();
        self.body_vel_out = Vector3f::default();
        self.body_accel_out = Vector3f::default();
        self.wheel_vel_out = Vector4f::default();
        self.wheel_torque_out = Vector4f::default();
        self.wheel_current_out = Vector4f::default();
        self.enc_model.reset();
    }

    /// Apply changed `control_context` parameters that the controller derives state
    /// from (the encoder model). Reset the controller afterwards.
    pub fn reload_params(&mut self) {
        let params = self.control_context.params;
        self.enc_model = EncoderModel::new(
            self.control_context.dt,
            params.enc_model_k,
            params.enc_model_t,
        );
    }

    pub fn vision_active(&self) -> bool {
        self.control_context.vision_active()
    }

    /// True while recovering from a trajectory divergence (e.g. a collision); the
    /// control task should command the active brake. Reset happens automatically
    /// once the wheels stop.
    pub fn tracking_divergence_recovery_active(&self) -> bool {
        self.control_context.tracking_divergence_state == TrackingDivergenceState::Recovering
    }

    /// True when the control task should command the active brake instead of the
    /// maneuver outputs: divergence recovery, or a vision-required maneuver is
    /// commanded while vision is inactive.
    pub fn active_brake_requested(&self) -> bool {
        self.tracking_divergence_recovery_active() || self.vision_hold
    }

    /// Run one control tick. `t_us` is the robot clock (microseconds), the time
    /// base vision capture timestamps are related to.
    ///
    /// - `stop`: SSL stop state, the linear speed is limited to
    ///   `stop_state_linear_speed_limit` (planning and output).
    /// - `hold`: hold the maneuver (SSL halt, motors off or braking).
    /// - `requires_vision`: the commanded maneuver requires active vision; it is held
    ///   while vision is inactive.
    /// - `run_maneuver`: runs the commanded maneuver on the control context and returns
    ///   its setpoints. Not called while the maneuver is held (`maneuvers_held`).
    ///
    /// Returns whether the output velocity was clamped.
    // The stage timing trace is only logged with the `defmt` feature.
    #[cfg_attr(not(feature = "defmt"), allow(unused_variables))]
    pub fn control_update<F>(
        &mut self,
        t_us: u64,
        stop: bool,
        hold: bool,
        requires_vision: bool,
        run_maneuver: F,
        vision_pos_meas: Vector3f,
        vision_t_capture_host_us: u64,
        vision_update: bool,
        wheel_vel_meas: Vector4f,
        imu_gyro_theta_meas: f32,
        imu_accel_x_meas: f32,
        imu_accel_y_meas: f32,
        trace: bool,
    ) -> Result<bool, ControlsError>
    where
        F: FnOnce(&mut ControlContext) -> Result<ManeuverSetpoints, ControlsError>,
    {
        let clock = self.trace_clock.filter(|_| trace);
        let now_us = || clock.map_or(0, |f| f());
        let t_start = now_us();

        self.state_prediction = self.control_context.update_state_estimate(
            t_us,
            vision_pos_meas,
            vision_t_capture_host_us,
            vision_update,
            wheel_vel_meas,
            imu_gyro_theta_meas,
            imu_accel_x_meas,
            imu_accel_y_meas,
        )?;

        let t_after_state_est = now_us();

        // While the robot is halted (SSL HALT game state), recovering from a
        // trajectory divergence (e.g. a collision), or commanded into a maneuver
        // that requires vision while vision is inactive, the control task ignores the
        // maneuver outputs and commands the active brake instead. Progressing the
        // maneuver anyway would keep advancing its trajectory clock and publish
        // telemetry (trajectory position/vel, commanded velocity/accel, maneuver state)
        // implying motion the robot is not performing, which is confusing to
        // observe. Hold the maneuver in a reset state and emit zero setpoints;
        // when the state clears, the maneuver re-enters and replans from the
        // current state estimate.
        //
        // The divergence-recovery state is read before running its state machine
        // below, so it reflects the decision made on the previous tick.
        self.vision_hold = requires_vision && !self.control_context.vision_active();
        let hold_maneuvers = self.vision_hold
            || hold
            || self.control_context.tracking_divergence_state
                == TrackingDivergenceState::Recovering;
        self.maneuvers_held = hold_maneuvers;

        self.control_context.tracking_debug = TrackingDebug::default();
        // SSL stop state: plan within the speed limit, not just clamp the output to it. A
        // reference planned faster than the clamp runs ahead of the robot, trips the trajectory
        // restart again and again and saturates the drive (heading wanders on long sideways moves).
        self.control_context.linear_speed_cap = if stop {
            Some(self.control_context.params.stop_state_linear_speed_limit)
        } else {
            None
        };
        let setpoints = if hold_maneuvers {
            self.control_context.reset_trajectory();
            ManeuverSetpoints::zero()
        } else {
            run_maneuver(&mut self.control_context)?
        };

        // Trajectory-divergence recovery: a large unexpected tracking error (e.g.
        // a collision) trips into a braking recovery; the controller resets only
        // after braking finishes, then tracking replans from the fresh estimate.
        self.control_context
            .update_tracking_divergence_recovery(wheel_vel_meas);

        let params = self.control_context.params;

        // Setpoints are in the local frame at the estimated heading.
        let mut vel = setpoints.body_vel;
        let mut accel = setpoints.body_accel;
        let mut vel_ref = setpoints.body_vel_ref;
        self.output_debug.vel_track = vel;

        // SSL stop state: limit the linear speed of the output (feedback included).
        if stop {
            let linear_speed = hypotf(vel.x, vel.y);
            if linear_speed > params.stop_state_linear_speed_limit {
                let scale = params.stop_state_linear_speed_limit / linear_speed;
                vel.x *= scale;
                vel.y *= scale;
            }
            let ref_speed = hypotf(vel_ref.x, vel_ref.y);
            if ref_speed > params.stop_state_linear_speed_limit {
                let scale = params.stop_state_linear_speed_limit / ref_speed;
                vel_ref.x *= scale;
                vel_ref.y *= scale;
            }
        }

        // Rotation compensation: turn the XY outputs back by half the rotation
        // during the control period.
        let dt = self.control_context.dt;
        if !self.control_context.bypassed(stage_bypass::ROT_COMP) {
            let rot_comp = z_rotation_mat(-self.control_context.state_estimate[5] * dt * 0.5);
            vel = rot_comp * vel;
            accel = rot_comp * accel;
            vel_ref = rot_comp * vel_ref;
        }

        // Clamp body-level velocity before converting to wheel velocity setpoints.
        let vel_clamped_out = Vector3f::new(
            vel.x
                .clamp(-params.body_vel_clamp_linear, params.body_vel_clamp_linear),
            vel.y
                .clamp(-params.body_vel_clamp_linear, params.body_vel_clamp_linear),
            vel.z.clamp(
                -params.body_vel_clamp_angular,
                params.body_vel_clamp_angular,
            ),
        );
        let vel_clamped = vel_clamped_out != vel;
        let vel = vel_clamped_out;
        self.body_vel_out = vel;
        self.body_accel_out = accel;

        // Feed-forward: friction compensation (body_vel_ref) plus the
        // commanded acceleration, divided by the output efficiency, to wheel current.
        // (acc + F/m) / efficiency is linear, so it is formed as the sum of its
        // acceleration and friction parts.
        let ctx = &self.control_context;
        let robot_model = &ctx.robot_model;
        let ff_accel_part = if ctx.bypassed(stage_bypass::ACCEL_FF) {
            Vector3f::zeros()
        } else {
            robot_model.feedforward_local_accel(Vector3f::zeros(), accel)
        };
        // Friction direction from the output velocity without the angular rate
        // feedback (see ManeuverSetpoints::body_vel_ref), stop-limited, rotation-
        // compensated and clamped like vel_u.
        let vel_ref = Vector3f::new(
            vel_ref
                .x
                .clamp(-params.body_vel_clamp_linear, params.body_vel_clamp_linear),
            vel_ref
                .y
                .clamp(-params.body_vel_clamp_linear, params.body_vel_clamp_linear),
            vel_ref.z.clamp(
                -params.body_vel_clamp_angular,
                params.body_vel_clamp_angular,
            ),
        );
        let ff_friction_part = if ctx.bypassed(stage_bypass::FRICTION_FF) {
            Vector3f::zeros()
        } else {
            robot_model.feedforward_local_accel(vel_ref, Vector3f::zeros())
        };
        let ff_accel = ff_accel_part + ff_friction_part;
        let target_currents =
            robot_model.torques_to_currents(robot_model.transform_accel2wheel_local() * ff_accel);

        // Encoder model: pre-compensate the XY velocity command, then step the model
        // with the compensated command.
        let vel_comp = if ctx.bypassed(stage_bypass::ENC_MODEL) {
            vel
        } else {
            let vel_comp_xy = self.enc_model.invert(&Vector2f::new(vel.x, vel.y));
            self.enc_model.step(&vel_comp_xy);
            Vector3f::new(vel_comp_xy.x, vel_comp_xy.y, vel.z)
        };

        self.output_debug.ff_accel = ff_accel_part;
        self.output_debug.ff_friction = ff_friction_part;
        self.output_debug.wheel_vel_kinematic = robot_model.transform_vel2wheel_local() * vel;
        self.output_debug.wheel_current_target = target_currents;

        // Wheel current slope limit.
        let max_step = if ctx.bypassed(stage_bypass::SLOPE_LIMIT) {
            f32::INFINITY
        } else {
            params.wheel_current_slope_limit_a_per_s * dt
        };
        for i in 0..4 {
            let step = (target_currents[i] - self.wheel_current_out[i]).clamp(-max_step, max_step);
            self.wheel_current_out[i] += step;
        }
        self.wheel_torque_out =
            self.wheel_current_out * robot_model.get_params().motor_torque_constant_nmpa;
        // Local-frame (motor-side) body acceleration the slope-limited wheel
        // torques produce, reported as accel_u.
        self.accel_u_local = robot_model.transform_wheel2accel_local() * self.wheel_torque_out;

        self.wheel_vel_out = robot_model.transform_vel2wheel_local() * vel_comp;

        let t_after_effort = now_us();
        if clock.is_some() {
            log_trace!(
                "CONTROL UPDATE TRACE - state estimate: {} us, effort compute: {} us",
                t_after_state_est - t_start,
                t_after_effort - t_after_state_est,
            );
        }

        Ok(vel_clamped)
    }

    pub fn get_wheel_velocities(&self) -> Vector4f {
        self.wheel_vel_out
    }

    pub fn get_wheel_torques(&self) -> Vector4f {
        self.wheel_torque_out
    }

    pub fn get_wheel_currents(&self) -> Vector4f {
        self.wheel_current_out
    }
}
