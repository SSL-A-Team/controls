//! Bindings for the body controller, behind an opaque handle.

use ateam_controls::ControlsError;
use ateam_controls::controller::context::ControlContext;
use ateam_controls::controller::{
    BodyController, ControlCommand, DEFAULT_CONTROL_DT_US, ImuSample, MotorMode, WheelSetpoints,
};
use ateam_controls::ctypes::*;
use ateam_controls::maneuver::{ActiveManeuver, Command, HeadingTarget, Request};
use ateam_controls::state_estimation::VisionSample;
use ateam_controls::trajectory::acceleration::AccelFrame;
use ateam_controls::trajectory::line::LinearParams;
use ateam_controls::trajectory::pivot::PivotParams;
use ateam_controls::trajectory::position::TrajectoryParams;
use ateam_controls::trajectory::velocity::VelocityFrame;

// ============================================================================
// Types
// ============================================================================

#[repr(C)]
#[derive(Clone, Copy)]
pub struct VisionSampleC {
    pub pose: Vector3C,
    pub t_capture_host_us: u64,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ImuSampleC {
    pub accel: Vector2C,
    pub gyro_w: f32,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub enum MotorModeC {
    Off = 0,
    Velocity = 1,
    Current = 2,
    VelocityCurrent = 3,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct WheelSetpointsC {
    pub mode: MotorModeC,
    pub vel: Vector4C,
    pub current: Vector4C,
}

impl From<WheelSetpoints> for WheelSetpointsC {
    fn from(s: WheelSetpoints) -> Self {
        Self {
            mode: match s.mode {
                MotorMode::Off => MotorModeC::Off,
                MotorMode::Velocity => MotorModeC::Velocity,
                MotorMode::Current => MotorModeC::Current,
                MotorMode::VelocityCurrent => MotorModeC::VelocityCurrent,
            },
            vel: s.vel.into(),
            current: s.current.into(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct StateEstimateC {
    pub state: Vector6C,
    pub vel_local: Vector3C,
    pub imu_input: Vector3C,
    pub buffered: Vector6C,
    pub wheel_vel: Vector4C,
    pub vision_active: bool,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ControlOutputC {
    pub body_vel: Vector3C,
    pub body_accel: Vector3C,
    pub accel_u_local: Vector3C,
    pub vel_clamped: bool,
    pub ff_clamped: bool,
    pub setpoints: WheelSetpointsC,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub enum ManeuverStateC {
    Off = 0,
    HoldBrake = 1,
    BrakeToRest = 2,
    Commanded = 3,
}

// Tags written by the caller are plain integers, checked on use: an out-of-range value
// in a Rust enum would be undefined behavior.
const HEADING_FIXED: i32 = 0;
const HEADING_FACE_POINT: i32 = 1;

const REQUEST_OFF: i32 = 0;
const REQUEST_BRAKE: i32 = 1;
const REQUEST_POSITION: i32 = 2;
const REQUEST_VELOCITY: i32 = 3;
const REQUEST_ACCELERATION: i32 = 4;
const REQUEST_LINE: i32 = 5;
const REQUEST_PIVOT: i32 = 6;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct HeadingTargetC {
    pub kind: i32,
    pub heading: f32,
    pub point: Vector2C,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct PositionCommandC {
    pub target: Vector3C,
    pub limits: TrajectoryParams,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct VelocityCommandC {
    pub frame: i32,
    pub velocity: Vector3C,
    pub max_accel_linear: f32,
    pub max_accel_angular: f32,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct AccelerationCommandC {
    pub frame: i32,
    pub closed_loop: bool,
    pub accel: Vector3C,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LineCommandC {
    pub start: Vector2C,
    pub dir: Vector2C,
    pub line_velocity: f32,
    pub heading: HeadingTargetC,
    pub limits: LinearParams,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct PivotCommandC {
    pub heading: HeadingTargetC,
    pub params: PivotParams,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub union CommandC {
    pub position: PositionCommandC,
    pub velocity: VelocityCommandC,
    pub acceleration: AccelerationCommandC,
    pub line: LineCommandC,
    pub pivot: PivotCommandC,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ControlRequestC {
    pub kind: i32,
    pub command: CommandC,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ControlCommandC {
    pub request: ControlRequestC,
    pub reset: bool,
    pub stop_state: bool,
    pub wheel_vel_enabled: bool,
}

fn heading_target(h: HeadingTargetC) -> Result<HeadingTarget, ControlsError> {
    match h.kind {
        HEADING_FIXED => Ok(HeadingTarget::Heading(h.heading)),
        HEADING_FACE_POINT => Ok(HeadingTarget::FacePoint(h.point.into())),
        _ => Err(ControlsError::InvalidInput),
    }
}

fn velocity_frame(frame: i32) -> Result<VelocityFrame, ControlsError> {
    match frame {
        f if f == VelocityFrame::Global as i32 => Ok(VelocityFrame::Global),
        f if f == VelocityFrame::Local as i32 => Ok(VelocityFrame::Local),
        _ => Err(ControlsError::InvalidInput),
    }
}

fn accel_frame(frame: i32) -> Result<AccelFrame, ControlsError> {
    match frame {
        f if f == AccelFrame::Global as i32 => Ok(AccelFrame::Global),
        f if f == AccelFrame::Local as i32 => Ok(AccelFrame::Local),
        f if f == AccelFrame::Body as i32 => Ok(AccelFrame::Body),
        _ => Err(ControlsError::InvalidInput),
    }
}

/// # Safety
/// The union member named by `kind` must be initialized.
unsafe fn request(r: &ControlRequestC) -> Result<Request, ControlsError> {
    let command = match r.kind {
        REQUEST_OFF => return Ok(Request::Off),
        REQUEST_BRAKE => return Ok(Request::Brake),
        REQUEST_POSITION => {
            let c = unsafe { r.command.position };
            Command::Position {
                target: c.target.into(),
                limits: c.limits,
            }
        }
        REQUEST_VELOCITY => {
            let c = unsafe { r.command.velocity };
            Command::Velocity {
                frame: velocity_frame(c.frame)?,
                velocity: c.velocity.into(),
                max_accel_linear: c.max_accel_linear,
                max_accel_angular: c.max_accel_angular,
            }
        }
        REQUEST_ACCELERATION => {
            let c = unsafe { r.command.acceleration };
            Command::Acceleration {
                frame: accel_frame(c.frame)?,
                closed_loop: c.closed_loop,
                accel: c.accel.into(),
            }
        }
        REQUEST_LINE => {
            let c = unsafe { r.command.line };
            Command::Line {
                start: c.start.into(),
                dir: c.dir.into(),
                line_velocity: c.line_velocity,
                heading: heading_target(c.heading)?,
                limits: c.limits,
            }
        }
        REQUEST_PIVOT => {
            let c = unsafe { r.command.pivot };
            Command::Pivot {
                heading: heading_target(c.heading)?,
                params: c.params,
            }
        }
        _ => return Err(ControlsError::InvalidInput),
    };
    Ok(Request::Run(command))
}

// ============================================================================
// Controller
// ============================================================================

const CONTROL_DT_S: f32 = DEFAULT_CONTROL_DT_US as f32 * 1e-6;

#[unsafe(no_mangle)]
pub extern "C" fn ateam_controls_control_dt() -> f32 {
    CONTROL_DT_S
}

#[unsafe(no_mangle)]
pub extern "C" fn ateam_controls_body_controller_new() -> *mut BodyController {
    Box::into_raw(Box::new(BodyController::new(CONTROL_DT_S)))
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_free(controller: *mut BodyController) {
    if !controller.is_null() {
        unsafe {
            drop(Box::from_raw(controller));
        }
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_reset(controller: *mut BodyController) {
    unsafe { &mut *controller }.reset();
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_receive(
    controller: *mut BodyController,
    command: *const ControlCommandC,
) -> i32 {
    let controller = unsafe { &mut *controller };
    let command = unsafe { &*command };
    match unsafe { request(&command.request) } {
        Ok(request) => {
            controller.receive(ControlCommand {
                request,
                reset: command.reset,
                stop_state: command.stop_state,
                wheel_vel_enabled: command.wheel_vel_enabled,
            });
            0
        }
        Err(e) => {
            controller.clear_command();
            e as i32
        }
    }
}

/// `vision` may be null (no new measurement this tick).
#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_tick(
    controller: *mut BodyController,
    external_stop: bool,
    t_us: u64,
    vision: *const VisionSampleC,
    wheel_vel: Vector4C,
    imu: ImuSampleC,
    out: *mut WheelSetpointsC,
) -> i32 {
    let vision = unsafe { vision.as_ref() }.map(|v| VisionSample {
        meas: v.pose.into(),
        t_capture_host_us: v.t_capture_host_us,
    });
    let imu = ImuSample {
        accel: imu.accel.into(),
        gyro_w: imu.gyro_w,
    };
    let (setpoints, error) =
        unsafe { &mut *controller }.tick(external_stop, t_us, vision, wheel_vel.into(), imu);
    unsafe {
        *out = setpoints.into();
    }
    error.map_or(0, |e| e as i32)
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_maneuver_state(
    controller: *const BodyController,
) -> ManeuverStateC {
    match unsafe { &*controller }.maneuver {
        ActiveManeuver::Off => ManeuverStateC::Off,
        ActiveManeuver::HoldBrake(_) => ManeuverStateC::HoldBrake,
        ActiveManeuver::BrakeToRest { .. } => ManeuverStateC::BrakeToRest,
        ActiveManeuver::Commanded { .. } => ManeuverStateC::Commanded,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_estimate(
    controller: *const BodyController,
) -> StateEstimateC {
    let ctx = unsafe { &(*controller).ctx };
    let e = &ctx.estimate;
    StateEstimateC {
        state: e.state.into(),
        vel_local: e.vel_local.into(),
        imu_input: e.imu_input.into(),
        buffered: e.buffered.into(),
        wheel_vel: e.wheel_vel.into(),
        vision_active: ctx.state_estimator.vision_active(),
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_output(
    controller: *const BodyController,
) -> ControlOutputC {
    let o = unsafe { &(*controller).ctx.output };
    ControlOutputC {
        body_vel: o.body_vel.into(),
        body_accel: o.body_accel.into(),
        accel_u_local: o.accel_u_local.into(),
        vel_clamped: o.vel_clamped,
        ff_clamped: o.ff_clamped,
        setpoints: o.setpoints.into(),
    }
}

// ============================================================================
// Parameters
// ============================================================================

struct Param {
    len: usize,
    get: fn(&ControlContext, &mut [f32]),
    set: fn(&mut ControlContext, &[f32]) -> bool,
}

macro_rules! param {
    ($len:literal, $get:ident, $set:ident) => {
        Param {
            len: $len,
            get: |ctx, out| out.copy_from_slice(&ctx.$get()),
            set: |ctx, v| <[f32; $len]>::try_from(v).is_ok_and(|v| ctx.$set(v)),
        }
    };
    ($get:ident, $set:ident) => {
        Param {
            len: 1,
            get: |ctx, out| out[0] = ctx.$get(),
            set: |ctx, v| ctx.$set(v[0]),
        }
    };
}

/// Indexed by the C `ControlParam` enum.
static PARAMS: [Param; 23] = [
    param!(4, phys_wheel, set_phys_wheel),
    param!(2, phys_inertia, set_phys_inertia),
    param!(phys_motor_torque_constant, set_phys_motor_torque_constant),
    param!(4, friction_model, set_friction_model),
    param!(2, efficiency, set_efficiency),
    param!(3, ekf_process_std, set_ekf_process_std),
    param!(3, ekf_measurement_std, set_ekf_measurement_std),
    param!(2, ekf_delay, set_ekf_delay),
    param!(3, imu_accel, set_imu_accel),
    param!(2, vision_timing, set_vision_timing),
    param!(5, vision_gate, set_vision_gate),
    param!(2, enc_standstill, set_enc_standstill),
    param!(4, enc_model, set_enc_model),
    param!(7, fb_pos, set_fb_pos),
    param!(
        ff_wheel_current_slope_limit,
        set_ff_wheel_current_slope_limit
    ),
    param!(max_centripetal_acc, set_max_centripetal_acc),
    param!(traj_xy_sync, set_traj_xy_sync),
    param!(2, heading_target_filter, set_heading_target_filter),
    param!(3, body_vel_limit, set_body_vel_limit),
    param!(3, active_brake, set_active_brake),
    param!(
        4,
        tracking_divergence_threshold,
        set_tracking_divergence_threshold
    ),
    param!(2, brake_rest, set_brake_rest),
    param!(command_timeout, set_command_timeout),
];

fn param(id: i32) -> Option<&'static Param> {
    PARAMS.get(usize::try_from(id).ok()?)
}

#[unsafe(no_mangle)]
pub extern "C" fn ateam_controls_control_param_len(id: i32) -> usize {
    param(id).map_or(0, |p| p.len)
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_get_param(
    controller: *const BodyController,
    id: i32,
    out: *mut f32,
    len: usize,
) -> i32 {
    match param(id) {
        Some(p) if p.len == len => {
            let mut v = [0.0; 8];
            let v = &mut v[..len];
            (p.get)(unsafe { &(*controller).ctx }, v);
            unsafe { core::ptr::copy_nonoverlapping(v.as_ptr(), out, len) };
            0
        }
        _ => ControlsError::InvalidInput as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn ateam_controls_body_controller_set_param(
    controller: *mut BodyController,
    id: i32,
    values: *const f32,
    len: usize,
) -> i32 {
    match param(id) {
        Some(p) if p.len == len => {
            let v = unsafe { core::slice::from_raw_parts(values, len) };
            if (p.set)(unsafe { &mut (*controller).ctx }, v) {
                0
            } else {
                ControlsError::InvalidInput as i32
            }
        }
        _ => ControlsError::InvalidInput as i32,
    }
}
