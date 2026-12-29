//! The robot body controller. `control_update` runs one control tick on the controller
//! state (`ControlContext`): state estimate, then the maneuver, which returns the motor
//! mode and wheel setpoints. Maneuvers build on the `tracking` helpers.

// Sensor inputs and commands are passed as plain values.
#![allow(clippy::too_many_arguments)]

/// Control loop period (us).
pub const DEFAULT_CONTROL_DT_US: u32 = 1000; // 1ms

pub mod context;
pub mod encoder_model;
pub mod pid;
pub mod tracking;

use crate::state_estimation::VisionSample;
use crate::{ControlsError, Vector2f, Vector3f, Vector4f};
use context::ControlContext;

/// Wheel motor board control mode.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum MotorMode {
    /// Motors off (no drive).
    #[default]
    Off,
    /// Wheel velocity loop only.
    Velocity,
    /// Current only.
    Current,
    /// Wheel velocity loop plus feed-forward current.
    VelocityCurrent,
}

/// Wheel setpoints for the motor boards: the motor mode, wheel velocities (rad/s) and
/// wheel currents (A).
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct WheelSetpoints {
    pub mode: MotorMode,
    pub vel: Vector4f,
    pub current: Vector4f,
}

impl WheelSetpoints {
    /// Motors off.
    pub const OFF: Self = Self {
        mode: MotorMode::Off,
        vel: Vector4f::new(0.0, 0.0, 0.0, 0.0),
        current: Vector4f::new(0.0, 0.0, 0.0, 0.0),
    };
}

/// An IMU measurement, robot frame.
#[derive(Copy, Clone, Debug, Default)]
pub struct ImuSample {
    /// X/Y acceleration (m/s^2).
    pub accel: Vector2f,
    /// Angular velocity about z (rad/s).
    pub gyro_w: f32,
}

/// Per-tick values of the output stages (robot frame) for test instrumentation (HF
/// capture, stage tests). Written every tick, never read by the controller.
#[derive(Copy, Clone, Default)]
pub struct OutputDebug {
    /// Tracking output velocity before the limits and rotation compensation.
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

/// Run one control tick.
///
/// - `t_us`: robot clock (microseconds), the time base vision capture timestamps are
///   related to.
/// - `vision`: a new vision measurement (global pose and its capture time on the host
///   clock).
/// - `wheel_vel`: measured wheel velocities (rad/s).
/// - `imu`: the IMU measurement.
/// - `maneuver`: runs the active maneuver on the context (after the state estimate) and
///   returns its motor mode and wheel setpoints.
///
/// The setpoints are also left in `ctx.output.setpoints`.
pub fn control_update<F>(
    ctx: &mut ControlContext,
    t_us: u64,
    vision: Option<VisionSample>,
    wheel_vel: Vector4f,
    imu: ImuSample,
    maneuver: F,
) -> Result<WheelSetpoints, ControlsError>
where
    F: FnOnce(&mut ControlContext) -> Result<WheelSetpoints, ControlsError>,
{
    ctx.estimate.wheel_vel = wheel_vel;
    // State estimate.
    let imu = Vector3f::new(imu.accel.x, imu.accel.y, imu.gyro_w);
    let encoder_vel = ctx.robot_model.wheel_to_local_vel(&wheel_vel);
    let se = &mut ctx.state_estimator;
    se.tick(t_us, &imu, &encoder_vel, vision.as_ref())
        .map_err(|_| ControlsError::SingularMatrix)?;
    let e = &mut ctx.estimate;
    e.buffered
        .fixed_rows_mut::<3>(0)
        .copy_from(&se.get_pos_buff());
    e.buffered
        .fixed_rows_mut::<3>(3)
        .copy_from(&se.get_vel_buff_local());
    e.state.fixed_rows_mut::<3>(0).copy_from(&se.get_pos());
    e.state.fixed_rows_mut::<3>(3).copy_from(&se.get_vel());
    e.vel_local = se.get_vel_local();
    e.imu_input = se.get_imu_input();

    // Outputs of this tick; maneuvers that don't use the output stage leave them at rest.
    ctx.tracking.debug = Default::default();
    let o = &mut ctx.output;
    o.body_vel = Vector3f::zeros();
    o.body_accel = Vector3f::zeros();
    o.accel_u_local = Vector3f::zeros();
    o.vel_clamped = false;
    o.ff_clamped = false;

    let out = maneuver(ctx)?;
    ctx.output.setpoints = out;
    Ok(out)
}
