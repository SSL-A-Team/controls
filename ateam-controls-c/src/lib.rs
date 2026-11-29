use ateam_controls::ctypes::*;
use ateam_controls::trajectory::*;
use ateam_controls::bangbang_trajectory::*;
use ateam_controls::pivot_trajectory::*;
use ateam_controls::linear_trajectory::*;
use ateam_controls::robot_model::*;
use ateam_controls::ControlsError;

// ============================================================================
// Default parameter constructors
// ============================================================================

#[unsafe(no_mangle)]
pub extern "C" fn ateam_controls_default_phys_params() -> RobotPhysicalParams {
    RobotPhysicalParams::default()
}

#[unsafe(no_mangle)]
pub extern "C" fn ateam_controls_default_traj_params() -> TrajectoryParams {
    TrajectoryParams::default()
}

// ============================================================================
// RobotModel (opaque pointer)
// ============================================================================

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_robot_model_new(
    phys_params: RobotPhysicalParams,
    out: *mut *mut RobotModel,
) -> i32 {
    match RobotModel::new(phys_params) {
        Ok(model) => {
            unsafe { *out = Box::into_raw(Box::new(model)); }
            0
        }
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_robot_model_free(model: *mut RobotModel) {
    if !model.is_null() {
        unsafe { drop(Box::from_raw(model)); }
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_robot_model_update_params(
    model: *mut RobotModel,
    phys_params: RobotPhysicalParams,
) -> i32 {
    match unsafe { (*model).update_params(phys_params) } {
        Ok(()) => 0,
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_robot_model_wheel_to_local_vel(
    model: *const RobotModel,
    encoder: Vector4C,
) -> Vector3C {
    unsafe { (*model).wheel_to_local_vel(&encoder.into()).into() }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_robot_model_wheel_to_global_vel(
    model: *const RobotModel,
    encoder: Vector4C,
    theta: f32,
) -> Vector3C {
    unsafe { (*model).wheel_to_global_vel(&encoder.into(), theta).into() }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_robot_model_wheel_to_local_accel(
    model: *const RobotModel,
    torque: Vector4C,
) -> Vector3C {
    unsafe { (*model).wheel_to_local_accel(&torque.into()).into() }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_robot_model_wheel_to_global_accel(
    model: *const RobotModel,
    torque: Vector4C,
    theta: f32,
) -> Vector3C {
    unsafe { (*model).wheel_to_global_accel(&torque.into(), theta).into() }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_robot_model_transform_wheel2vel_local(
    model: *const RobotModel,
) -> Matrix3x4C {
    unsafe { (*model).transform_wheel2vel_local().into() }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_robot_model_transform_wheel2vel_global(
    model: *const RobotModel,
    theta: f32,
) -> Matrix3x4C {
    unsafe { (*model).transform_wheel2vel_global(theta).into() }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_robot_model_transform_vel2wheel_local(
    model: *const RobotModel,
) -> Matrix4x3C {
    unsafe { (*model).transform_vel2wheel_local().into() }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_robot_model_transform_vel2wheel_global(
    model: *const RobotModel,
    theta: f32,
) -> Matrix4x3C {
    unsafe { (*model).transform_vel2wheel_global(theta).into() }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_robot_model_transform_wheel2accel_local(
    model: *const RobotModel,
) -> Matrix3x4C {
    unsafe { (*model).transform_wheel2accel_local().into() }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_robot_model_transform_wheel2accel_global(
    model: *const RobotModel,
    theta: f32,
) -> Matrix3x4C {
    unsafe { (*model).transform_wheel2accel_global(theta).into() }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_robot_model_transform_accel2wheel_local(
    model: *const RobotModel,
) -> Matrix4x3C {
    unsafe { (*model).transform_accel2wheel_local().into() }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_robot_model_transform_accel2wheel_global(
    model: *const RobotModel,
    theta: f32,
) -> Matrix4x3C {
    unsafe { (*model).transform_accel2wheel_global(theta).into() }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_robot_model_torques_to_currents(
    model: *const RobotModel,
    torques: Vector4C,
) -> Vector4C {
    unsafe { (*model).torques_to_currents(torques.into()).into() }
}

// ============================================================================
// BangBang Trajectory
// ============================================================================

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_traj_from_target_pos(
    init_state: Vector6C,
    target_pos: Vector3C,
    params: TrajectoryParams,
    out: *mut BangBangTraj3D,
) -> i32 {
    match BangBangTraj3D::from_target_pos(init_state.into(), target_pos.into(), params) {
        Ok(traj) => {
            unsafe { *out = traj; }
            0
        }
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_traj_from_target_vel(
    init_state: Vector6C,
    target_vel: Vector3C,
    params: TrajectoryParams,
    out: *mut BangBangTraj3D,
) -> i32 {
    match BangBangTraj3D::from_target_vel(init_state.into(), target_vel.into(), params) {
        Ok(traj) => {
            unsafe { *out = traj; }
            0
        }
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_traj_1d_time_shift(traj: *mut BangBangTraj1D, dt: f32) {
    unsafe { (*traj).time_shift(dt); }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_traj_3d_time_shift(traj: *mut BangBangTraj3D, dt: f32) {
    unsafe { (*traj).time_shift(dt); }
}

#[unsafe(no_mangle)]
pub extern "C" fn ateam_controls_traj_end_time(traj: BangBangTraj3D) -> f32 {
    traj.end_time()
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_traj_state_at(
    traj: BangBangTraj3D,
    t: f32,
    out: *mut Vector6C,
) -> i32 {
    match traj.state_at(t) {
        Ok(state) => {
            unsafe { *out = state.into(); }
            0
        }
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_traj_accel_at(
    traj: BangBangTraj3D,
    t: f32,
    out: *mut Vector3C,
) -> i32 {
    match traj.accel_at(t) {
        Ok(accel) => {
            unsafe { *out = accel.into(); }
            0
        }
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_traj_tick(traj: *mut BangBangTraj3D, dt: f32) {
    unsafe { (*traj).tick(dt); }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_traj_sample(
    traj: BangBangTraj3D,
    state_out: *mut Vector6C,
    accel_out: *mut Vector3C,
) {
    unsafe {
        let (state, accel) = traj.sample();
        *state_out = state.into();
        *accel_out = accel.into();
    }
}

// ============================================================================
// Pivot Trajectory
// ============================================================================

#[unsafe(no_mangle)]
pub extern "C" fn ateam_controls_default_pivot_params() -> PivotParams {
    PivotParams::default()
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_pivot_traj_from_target_heading(
    init_state: Vector6C,
    target_heading: f32,
    params: PivotParams,
    out: *mut PivotTrajectory,
) -> i32 {
    match PivotTrajectory::from_target_heading(init_state.into(), target_heading, params) {
        Ok(traj) => {
            unsafe { *out = traj; }
            0
        }
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_pivot_traj_from_target_point(
    init_state: Vector6C,
    target_x: f32,
    target_y: f32,
    params: PivotParams,
    out: *mut PivotTrajectory,
) -> i32 {
    match PivotTrajectory::from_target_point(init_state.into(), target_x, target_y, params) {
        Ok(traj) => {
            unsafe { *out = traj; }
            0
        }
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_pivot_traj_time_shift(traj: *mut PivotTrajectory, dt: f32) {
    unsafe { (*traj).time_shift(dt); }
}

#[unsafe(no_mangle)]
pub extern "C" fn ateam_controls_pivot_traj_end_time(traj: PivotTrajectory) -> f32 {
    traj.end_time()
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_pivot_traj_state_at(
    traj: PivotTrajectory,
    t: f32,
    out: *mut Vector6C,
) -> i32 {
    match traj.state_at(t) {
        Ok(state) => {
            unsafe { *out = state.into(); }
            0
        }
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_pivot_traj_accel_at(
    traj: PivotTrajectory,
    t: f32,
    out: *mut Vector3C,
) -> i32 {
    match traj.accel_at(t) {
        Ok(accel) => {
            unsafe { *out = accel.into(); }
            0
        }
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_pivot_traj_tick(traj: *mut PivotTrajectory, dt: f32) {
    unsafe { (*traj).tick(dt); }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_pivot_traj_sample(
    traj: PivotTrajectory,
    state_out: *mut Vector6C,
    accel_out: *mut Vector3C,
) {
    unsafe {
        let (state, accel) = traj.sample();
        *state_out = state.into();
        *accel_out = accel.into();
    }
}

// ============================================================================
// Linear (line-following) Trajectory
// ============================================================================

#[unsafe(no_mangle)]
pub extern "C" fn ateam_controls_default_linear_params() -> LinearParams {
    LinearParams::default()
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_linear_traj_from_line(
    init_state: Vector6C,
    target_theta: f32,
    start_point: Vector2C,
    line_dir: Vector2C,
    line_vel: f32,
    params: LinearParams,
    out: *mut LinearTrajectory,
) -> i32 {
    match LinearTrajectory::from_line(
        init_state.into(),
        target_theta,
        start_point.into(),
        line_dir.into(),
        line_vel,
        params,
    ) {
        Ok(traj) => {
            unsafe { *out = traj; }
            0
        }
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_linear_traj_from_point(
    init_state: Vector6C,
    target_x: f32,
    target_y: f32,
    start_point: Vector2C,
    line_dir: Vector2C,
    line_vel: f32,
    params: LinearParams,
    out: *mut LinearTrajectory,
) -> i32 {
    match LinearTrajectory::from_point(
        init_state.into(),
        target_x,
        target_y,
        start_point.into(),
        line_dir.into(),
        line_vel,
        params,
    ) {
        Ok(traj) => {
            unsafe { *out = traj; }
            0
        }
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_linear_traj_time_shift(traj: *mut LinearTrajectory, dt: f32) {
    unsafe { (*traj).time_shift(dt); }
}

#[unsafe(no_mangle)]
pub extern "C" fn ateam_controls_linear_traj_end_time(traj: LinearTrajectory) -> f32 {
    traj.end_time()
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_linear_traj_state_at(
    traj: LinearTrajectory,
    t: f32,
    out: *mut Vector6C,
) -> i32 {
    match traj.state_at(t) {
        Ok(state) => {
            unsafe { *out = state.into(); }
            0
        }
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_linear_traj_accel_at(
    traj: LinearTrajectory,
    t: f32,
    out: *mut Vector3C,
) -> i32 {
    match traj.accel_at(t) {
        Ok(accel) => {
            unsafe { *out = accel.into(); }
            0
        }
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_linear_traj_tick(traj: *mut LinearTrajectory, dt: f32) {
    unsafe { (*traj).tick(dt); }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_linear_traj_sample(
    traj: LinearTrajectory,
    state_out: *mut Vector6C,
    accel_out: *mut Vector3C,
) {
    unsafe {
        let (state, accel) = traj.sample();
        *state_out = state.into();
        *accel_out = accel.into();
    }
}

// ============================================================================
// BodyController (opaque pointer)
// ============================================================================

use ateam_controls::body_control::command::*;
use ateam_controls::body_control::params::ControllerParams;
use ateam_controls::body_control::{
    BodyController, ControllerTelemetry, SensorInput, WheelMode,
};
use ateam_controls::state_estimation::VisionSample;

pub const MANEUVER_OFF: i32 = 0;
pub const MANEUVER_ESTOP_BRAKE: i32 = 1;
pub const MANEUVER_GLOBAL_POSITION: i32 = 2;
pub const MANEUVER_GLOBAL_VELOCITY: i32 = 3;
pub const MANEUVER_LOCAL_VELOCITY: i32 = 4;
pub const MANEUVER_GLOBAL_ACCEL: i32 = 5;
pub const MANEUVER_LOCAL_ACCEL: i32 = 6;
pub const MANEUVER_GLOBAL_ACCEL_OPEN_LOOP: i32 = 7;
pub const MANEUVER_LOCAL_ACCEL_OPEN_LOOP: i32 = 8;
pub const MANEUVER_HEADING_PIVOT: i32 = 9;
pub const MANEUVER_POINT_PIVOT: i32 = 10;
pub const MANEUVER_HEADING_LINE: i32 = 11;
pub const MANEUVER_POINT_LINE: i32 = 12;

#[repr(C)]
#[derive(Clone, Copy)]
pub union ManeuverDataC {
    pub position: PositionCommand,
    pub velocity: VelocityCommand,
    pub accel: AccelerationCommand,
    pub heading_pivot: HeadingPivotCommand,
    pub point_pivot: PointPivotCommand,
    pub heading_line: HeadingLineCommand,
    pub point_line: PointLineCommand,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct BodyCommandC {
    /// One of the `MANEUVER_*` values; selects the `maneuver` union member.
    pub maneuver_type: i32,
    pub maneuver: ManeuverDataC,
    pub halt: bool,
    pub stop: bool,
    pub emergency_stop: bool,
}

impl BodyCommandC {
    unsafe fn to_command(&self) -> Option<BodyCommand> {
        let m = &self.maneuver;
        let maneuver = unsafe {
            match self.maneuver_type {
                MANEUVER_OFF => ManeuverCommand::Off,
                MANEUVER_ESTOP_BRAKE => ManeuverCommand::EStopBrake,
                MANEUVER_GLOBAL_POSITION => ManeuverCommand::GlobalPosition(m.position),
                MANEUVER_GLOBAL_VELOCITY => ManeuverCommand::GlobalVelocity(m.velocity),
                MANEUVER_LOCAL_VELOCITY => ManeuverCommand::LocalVelocity(m.velocity),
                MANEUVER_GLOBAL_ACCEL => ManeuverCommand::GlobalAcceleration(m.accel),
                MANEUVER_LOCAL_ACCEL => ManeuverCommand::LocalAcceleration(m.accel),
                MANEUVER_GLOBAL_ACCEL_OPEN_LOOP => ManeuverCommand::GlobalAccelerationOpenLoop(m.accel),
                MANEUVER_LOCAL_ACCEL_OPEN_LOOP => ManeuverCommand::LocalAccelerationOpenLoop(m.accel),
                MANEUVER_HEADING_PIVOT => ManeuverCommand::HeadingPivot(m.heading_pivot),
                MANEUVER_POINT_PIVOT => ManeuverCommand::PointPivot(m.point_pivot),
                MANEUVER_HEADING_LINE => ManeuverCommand::HeadingLine(m.heading_line),
                MANEUVER_POINT_LINE => ManeuverCommand::PointLine(m.point_line),
                _ => return None,
            }
        };
        Some(BodyCommand {
            maneuver,
            halt: self.halt,
            stop: self.stop,
            emergency_stop: self.emergency_stop,
        })
    }
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct SensorInputC {
    pub t_us: u64,
    /// A new vision measurement was received this tick.
    pub vision_valid: bool,
    pub vision_pos: Vector3C,
    pub vision_t_capture_host_us: u64,
    pub wheel_vel: Vector4C,
    pub wheel_current_applied: Vector4C,
    pub imu_gyro_w: f32,
    pub imu_accel_x: f32,
    pub imu_accel_y: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct WheelOutputC {
    /// 0 off (coast), 1 active brake (current only), 2 drive.
    pub mode: i32,
    pub vel: Vector4C,
    pub current: Vector4C,
    pub vel_clamped: bool,
    pub accel_clamped: bool,
    /// `ATEAM_CONTROLS_OK` or the error of this tick.
    pub error: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ControllerTelemetryC {
    pub vision_update: bool,
    pub vision_old: bool,
    pub vision_insert_age_us: u32,
    pub vision_pos: Vector3C,
    pub imu_input: Vector3C,
    pub pos_ekf: Vector3C,
    pub vel_ekf_local: Vector3C,
    pub pos_est: Vector3C,
    pub vel_est_local: Vector3C,
    pub traj_pos: Vector3C,
    pub traj_vel: Vector3C,
    pub traj_accel_local: Vector3C,
    pub vel_u: Vector3C,
    pub accel_u_local: Vector3C,
    pub maneuver_active: bool,
}

impl From<&ControllerTelemetry> for ControllerTelemetryC {
    fn from(t: &ControllerTelemetry) -> Self {
        Self {
            vision_update: t.vision_update,
            vision_old: t.vision_old,
            vision_insert_age_us: t.vision_insert_age_us,
            vision_pos: t.vision_pos.into(),
            imu_input: t.imu_input.into(),
            pos_ekf: t.pos_ekf.into(),
            vel_ekf_local: t.vel_ekf_local.into(),
            pos_est: t.pos_est.into(),
            vel_est_local: t.vel_est_local.into(),
            traj_pos: t.traj_pos.into(),
            traj_vel: t.traj_vel.into(),
            traj_accel_local: t.traj_accel_local.into(),
            vel_u: t.vel_u.into(),
            accel_u_local: t.accel_u_local.into(),
            maneuver_active: t.maneuver_active,
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn ateam_controls_default_controller_params() -> ControllerParams {
    ControllerParams::default()
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_new(
    dt: f32,
    out: *mut *mut BodyController,
) -> i32 {
    if !(dt.is_finite() && dt > 0.0) {
        return ControlsError::InvalidInput as i32;
    }
    unsafe { *out = Box::into_raw(Box::new(BodyController::new(dt))); }
    0
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_free(controller: *mut BodyController) {
    if !controller.is_null() {
        unsafe { drop(Box::from_raw(controller)); }
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_reset(controller: *mut BodyController) {
    unsafe { (*controller).reset() }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_tick(
    controller: *mut BodyController,
    cmd: *const BodyCommandC,
    sensors: *const SensorInputC,
) -> WheelOutputC {
    let (c, s) = unsafe { (&mut *controller, &*sensors) };
    let Some(cmd) = (unsafe { (*cmd).to_command() }) else {
        return WheelOutputC { error: ControlsError::InvalidInput as i32, ..Default::default() };
    };
    let sensors = SensorInput {
        t_us: s.t_us,
        vision: s.vision_valid.then(|| VisionSample {
            meas: s.vision_pos.into(),
            t_capture_host_us: s.vision_t_capture_host_us,
        }),
        wheel_vel: s.wheel_vel.into(),
        wheel_current_applied: s.wheel_current_applied.into(),
        imu_gyro_w: s.imu_gyro_w,
        imu_accel_x: s.imu_accel_x,
        imu_accel_y: s.imu_accel_y,
    };
    let out = c.tick(&cmd, &sensors);
    WheelOutputC {
        mode: match out.mode {
            WheelMode::Off => 0,
            WheelMode::Brake => 1,
            WheelMode::Drive => 2,
        },
        vel: out.vel.into(),
        current: out.current.into(),
        vel_clamped: out.vel_clamped,
        accel_clamped: out.accel_clamped,
        error: out.error.map_or(0, |e| e as i32),
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_telemetry(
    controller: *const BodyController,
) -> ControllerTelemetryC {
    unsafe { (*controller).telemetry().into() }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_state_estimate(
    controller: *const BodyController,
) -> Vector6C {
    unsafe { (*controller).state_estimate().into() }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_vision_active(
    controller: *const BodyController,
) -> bool {
    unsafe { (*controller).vision_active() }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_params(
    controller: *const BodyController,
) -> ControllerParams {
    unsafe { (*controller).params() }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_set_params(
    controller: *mut BodyController,
    params: ControllerParams,
) -> i32 {
    match unsafe { (*controller).set_params(params) } {
        Ok(()) => 0,
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_physical_params(
    controller: *const BodyController,
) -> RobotPhysicalParams {
    unsafe { (*controller).physical_params() }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_set_physical_params(
    controller: *mut BodyController,
    params: RobotPhysicalParams,
) -> i32 {
    match unsafe { (*controller).set_physical_params(params) } {
        Ok(()) => 0,
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_set_ekf_process_std(
    controller: *mut BodyController,
    pos_linear: f32,
    pos_angular: f32,
    vel_linear: f32,
) -> i32 {
    match unsafe { (*controller).set_ekf_process_std([pos_linear, pos_angular, vel_linear]) } {
        Ok(()) => 0,
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_set_ekf_measurement_std(
    controller: *mut BodyController,
    linear: f32,
    angular: f32,
) -> i32 {
    match unsafe { (*controller).set_ekf_measurement_std([linear, angular]) } {
        Ok(()) => 0,
        Err(e) => e as i32,
    }
}
