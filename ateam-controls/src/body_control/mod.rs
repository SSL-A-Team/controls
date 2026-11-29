//! Body motion controller calculations and types: commands, parameters,
//! maneuver planners, trajectory tracking, the feed-forward output stage,
//! thermal derating, the active brake and supervision checks.
//!
//! Nothing here owns controller state across ticks except leaf filters and
//! planners (trajectories, estimator, output stage, thermal budget, brake),
//! whose instances the caller holds. The caller (the robot firmware, or a
//! simulator) owns the control context and sequences the calls each tick.

pub mod active_brake;
pub mod command;
pub mod maneuvers;
pub mod output_stage;
pub mod params;
pub mod pid;
pub mod thermal;
pub mod tracking;

use self::command::{BodyCommand, ManeuverCommand};
use self::params::{BODY_VEL_CLAMP_ANGULAR, BODY_VEL_CLAMP_LINEAR, STOP_STATE_LINEAR_SPEED_LIMIT};
use crate::defaults::{DEFAULT_EKF_BUFF_LEN, DEFAULT_VISION_BUFF_LEN};
use crate::robot_model::RobotModel;
use crate::state_estimation::{StateEstimator, VisionSample};
use crate::{sqrtf, ControlsError, Vector3f, Vector4f, Vector6f};

/// State estimator type used by the body controller.
pub type BodyStateEstimator = StateEstimator<DEFAULT_EKF_BUFF_LEN, DEFAULT_VISION_BUFF_LEN>;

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

/// Per-tick controller state for telemetry.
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

/// Body-frame setpoints produced by a maneuver each tick. The output stage
/// applies friction compensation and wheel transforms.
#[derive(Copy, Clone, Debug, Default)]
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

/// State estimate after an estimator update.
#[derive(Copy, Clone, Debug)]
pub struct Estimate {
    /// Present-time global [x, y, theta, vx, vy, w].
    pub state: Vector6f,
    /// Present-time velocity in the robot frame [vx, vy, w].
    pub vel_local: Vector3f,
    /// IMU input used by the estimator, bias removed: [accel_x, accel_y, gyro_w].
    pub imu_input: Vector3f,
    /// EKF state at the buffer horizon: global position.
    pub pos_ekf: Vector3f,
    /// EKF state at the buffer horizon: velocity in the robot frame.
    pub vel_ekf_local: Vector3f,
    pub vision_active: bool,
}

/// Run the state estimator for one tick with the sensor readings.
pub fn update_estimate(
    estimator: &mut BodyStateEstimator,
    model: &RobotModel,
    sensors: &SensorInput,
) -> Result<Estimate, ControlsError> {
    let imu = Vector3f::new(sensors.imu_accel_x, sensors.imu_accel_y, sensors.imu_gyro_w);
    let encoder_vel = model.wheel_to_local_vel(&sensors.wheel_vel);
    estimator
        .tick(sensors.t_us, &imu, &encoder_vel, sensors.vision.as_ref())
        .map_err(|_| ControlsError::SingularMatrix)?;

    let mut state = Vector6f::zeros();
    state.fixed_rows_mut::<3>(0).copy_from(&estimator.get_pos());
    state.fixed_rows_mut::<3>(3).copy_from(&estimator.get_vel());
    Ok(Estimate {
        state,
        vel_local: estimator.get_vel_local(),
        imu_input: estimator.get_imu_input(),
        pos_ekf: estimator.get_pos_buff(),
        vel_ekf_local: estimator.get_vel_buff_local(),
        vision_active: estimator.vision_active(),
    })
}

/// EKF process noise std [pos_linear (m), pos_angular (rad), vel_linear (m/s)].
pub fn ekf_process_std(estimator: &BodyStateEstimator) -> [f32; 3] {
    let q = estimator.ekf.get_params().q;
    [sqrtf(q[(0, 0)]), sqrtf(q[(2, 2)]), sqrtf(q[(3, 3)])]
}

/// Set the EKF process noise std (see [`ekf_process_std`]); restarts the
/// estimator. Rejects negative or non-finite values unchanged.
pub fn set_ekf_process_std(estimator: &mut BodyStateEstimator, std: [f32; 3]) -> Result<(), ControlsError> {
    check_std(&std)?;
    let [pos_lin, pos_ang, vel_lin] = std.map(|s| s * s);
    let mut p = estimator.ekf.get_params();
    p.q = crate::Matrix5f::from_diagonal(&crate::Vector5f::from([
        pos_lin, pos_lin, pos_ang, vel_lin, vel_lin,
    ]));
    estimator.set_ekf_params(p);
    Ok(())
}

/// EKF vision measurement std [linear (m), angular (rad)].
pub fn ekf_measurement_std(estimator: &BodyStateEstimator) -> [f32; 2] {
    let r = estimator.ekf.get_params().r;
    [sqrtf(r[(0, 0)]), sqrtf(r[(2, 2)])]
}

/// Set the EKF vision measurement std (see [`ekf_measurement_std`]); restarts
/// the estimator. Rejects negative or non-finite values unchanged.
pub fn set_ekf_measurement_std(estimator: &mut BodyStateEstimator, std: [f32; 2]) -> Result<(), ControlsError> {
    check_std(&std)?;
    let [lin, ang] = std.map(|s| s * s);
    let mut p = estimator.ekf.get_params();
    p.r = crate::Matrix3f::from_diagonal(&Vector3f::new(lin, lin, ang));
    estimator.set_ekf_params(p);
    Ok(())
}

/// Consecutive stable vision samples required to seed the estimator.
pub fn vision_seed_samples(estimator: &BodyStateEstimator) -> usize {
    estimator.vision_filter.get_params().seed_samples
}

/// Set the vision seed sample count, clamped to the vision buffer length.
/// Takes effect on the next vision reseed.
pub fn set_vision_seed_samples(estimator: &mut BodyStateEstimator, samples: usize) {
    let mut params = estimator.vision_filter.get_params();
    params.seed_samples = samples.clamp(1, DEFAULT_VISION_BUFF_LEN);
    estimator.set_vision_filter_params(params);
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
