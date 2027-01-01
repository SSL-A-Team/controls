//! C bindings for ateam-controls.
//!
//! # Safety
//!
//! Every pointer argument of the `unsafe` functions must be non-null, properly aligned
//! and valid for the pointed-to type for the duration of the call (output pointers must
//! be writable). Opaque objects must come from the matching `*_new` function and be
//! freed at most once with the matching `*_free` function.
#![allow(clippy::missing_safety_doc)]

mod controller;

use ateam_controls::ctypes::*;
use ateam_controls::robot_model::*;
use ateam_controls::trajectory::Trajectory;
use ateam_controls::trajectory::acceleration::*;
use ateam_controls::trajectory::line::*;
use ateam_controls::trajectory::pivot::*;
use ateam_controls::trajectory::position::*;
use ateam_controls::trajectory::velocity::*;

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
            unsafe {
                *out = Box::into_raw(Box::new(model));
            }
            0
        }
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_robot_model_free(model: *mut RobotModel) {
    if !model.is_null() {
        unsafe {
            drop(Box::from_raw(model));
        }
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
            unsafe {
                *out = traj;
            }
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
            unsafe {
                *out = traj;
            }
            0
        }
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_traj_1d_time_shift(traj: *mut BangBangTraj1D, dt: f32) {
    unsafe {
        (*traj).time_shift(dt);
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_traj_3d_time_shift(traj: *mut BangBangTraj3D, dt: f32) {
    unsafe {
        (*traj).time_shift(dt);
    }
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
            unsafe {
                *out = state.into();
            }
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
            unsafe {
                *out = accel.into();
            }
            0
        }
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_traj_tick(traj: *mut BangBangTraj3D, dt: f32) {
    unsafe {
        (*traj).tick(dt);
    }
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
            unsafe {
                *out = traj;
            }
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
            unsafe {
                *out = traj;
            }
            0
        }
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_pivot_traj_time_shift(traj: *mut PivotTrajectory, dt: f32) {
    unsafe {
        (*traj).time_shift(dt);
    }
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
            unsafe {
                *out = state.into();
            }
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
            unsafe {
                *out = accel.into();
            }
            0
        }
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_pivot_traj_tick(traj: *mut PivotTrajectory, dt: f32) {
    unsafe {
        (*traj).tick(dt);
    }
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
            unsafe {
                *out = traj;
            }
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
            unsafe {
                *out = traj;
            }
            0
        }
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_linear_traj_time_shift(
    traj: *mut LinearTrajectory,
    dt: f32,
) {
    unsafe {
        (*traj).time_shift(dt);
    }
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
            unsafe {
                *out = state.into();
            }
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
            unsafe {
                *out = accel.into();
            }
            0
        }
        Err(e) => e as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_linear_traj_tick(traj: *mut LinearTrajectory, dt: f32) {
    unsafe {
        (*traj).tick(dt);
    }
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
// Velocity ramp trajectory
// ============================================================================

#[unsafe(no_mangle)]
pub extern "C" fn ateam_controls_velocity_ramp_new(
    init_state: Vector6C,
    body_heading: f32,
    frame: VelocityFrame,
    target: Vector3C,
    max_accel_linear: f32,
    max_accel_angular: f32,
    dt: f32,
) -> VelocityRamp {
    VelocityRamp::new(
        init_state.into(),
        body_heading,
        frame,
        target.into(),
        max_accel_linear,
        max_accel_angular,
        dt,
    )
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_velocity_ramp_set_body_heading(
    traj: *mut VelocityRamp,
    theta: f32,
) {
    unsafe {
        (*traj).set_body_heading(theta);
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_velocity_ramp_tick(traj: *mut VelocityRamp, dt: f32) {
    unsafe {
        (*traj).tick(dt);
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_velocity_ramp_sample(
    traj: VelocityRamp,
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
// Acceleration trajectory
// ============================================================================

#[unsafe(no_mangle)]
pub extern "C" fn ateam_controls_accel_traj_new(
    init_state: Vector6C,
    accel: Vector3C,
    frame: AccelFrame,
) -> AccelTrajectory {
    AccelTrajectory::new(init_state.into(), accel.into(), frame)
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_accel_traj_set_body_heading(
    traj: *mut AccelTrajectory,
    theta: f32,
) {
    unsafe {
        (*traj).set_body_heading(theta);
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_accel_traj_tick(traj: *mut AccelTrajectory, dt: f32) {
    unsafe {
        (*traj).tick(dt);
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_accel_traj_sample(
    traj: AccelTrajectory,
    state_out: *mut Vector6C,
    accel_out: *mut Vector3C,
) {
    unsafe {
        let (state, accel) = traj.sample();
        *state_out = state.into();
        *accel_out = accel.into();
    }
}
