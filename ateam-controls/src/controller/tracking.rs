//! Trajectory tracking helpers for maneuvers: plan (or continue) a trajectory, track it
//! with feedback and feed-forward into body setpoints (`track`, `track_velocity`,
//! `track_open_loop`), then turn body setpoints into wheel setpoints (`wheel_setpoints`).
//! The hard limits (`ControlContext::hard_limits`) apply to the planning limits
//! (`cap_linear_speed`) and again in `wheel_setpoints`.

use crate::controller::context::{ControlContext, stage_bypass};
use crate::controller::{MotorMode, WheelOutput};
use crate::maneuvers::COMMAND_KEY_LEN;
use crate::state_estimation::IMU_GYRO_MAX_RAD_S;
use crate::trajectory::velocity::{VelocityFrame, VelocityRamp};
use crate::trajectory::{TrackedTrajectory, Trajectory};
use crate::{ControlsError, Vector2f, Vector3f, Vector4f, Vector6f, z_rotation_mat};
use core::f32::consts::PI;
use libm::{cosf, fabsf, hypotf, remainderf, sinf};
use nalgebra::SMatrix;

/// Per-wheel feed-forward current clamp (A), below the 7.0 A peak current of the wheel
/// motors (Nanotec DF45M024053-A2). The wheel firmware clamps the total current again.
pub const WHEEL_FF_CURRENT_LIMIT_A: f32 = 6.63;

// Trajectory tracking feedback, computed in the robot (local) frame. Position error is
// fed into the velocity setpoint (the wheel velocity loops do the correcting); the
// wheel torque path carries the trajectory acceleration feed-forward plus friction
// compensation for the commanded velocity. Inside the anti-jitter threshold both the
// feedback and the acceleration feed-forward are scaled linearly to zero. With vision,
// the trajectory restarts from the estimate when the XY error exceeds MAX / K (where
// the XY position feedback saturates).

/// [K (1/s), MAX (m/s), ANTI_JITTER (m)]: v_xy += clamp(K * pos_err_xy, MAX).
// Untuned starting point (MAX was 0.3 on the previous controller). With MAX / K =
// 0.25 m the trajectory restart threshold is 25 cm.
pub const POS_FB_XY: Vector3f = Vector3f::new(8.0, 2.0, 0.01);

/// [POS_K (1/s), POS_MAX (rad/s), ANTI_JITTER (rad), VEL_K]:
/// w += clamp(POS_K * theta_err, POS_MAX) + VEL_K * (w_traj - w_est).
// Untuned starting point (POS_MAX was 2 on the previous controller).
pub const POS_FB_W: Vector4f = Vector4f::new(8.0, 8.0, 0.01, 2.0);

/// [ERROR_POS_LINEAR (m), ERROR_POS_ANGULAR (rad), ERROR_VEL_LINEAR (m/s),
/// ERROR_VEL_ANGULAR (rad/s)]: trajectory-vs-estimate errors above which closed-loop
/// tracking is considered diverged (see `diverged`).
pub const TRACKING_DIVERGENCE_THRESHOLD: Vector4f = Vector4f::new(1.0, 1.57, 5.0, 10.0);

/// Maximum feed-forward wheel current change per second (~0.37 A per 1 ms tick).
pub const WHEEL_CURRENT_SLOPE_LIMIT_A_PER_S: f32 = 368.0;

/// Maximum magnitude of the body-level velocity output [linear (m/s), angular (rad/s)].
/// Clamped before conversion to wheel velocity setpoints.
pub const BODY_VEL_CLAMP_LINEAR: f32 = 10.0; // m/s
pub const BODY_VEL_CLAMP_ANGULAR: f32 = 5.0 * core::f32::consts::TAU; // rad/s (5 RPS), approx. 31.5 rad/s
// The estimator cannot observe angular velocities beyond the gyro's range.
const _: () = assert!(
    BODY_VEL_CLAMP_ANGULAR <= IMU_GYRO_MAX_RAD_S,
    "BODY_VEL_CLAMP_ANGULAR exceeds IMU gyroscope maximum (2000 deg/s)"
);

/// Maximum linear speed (m/s) during the SSL stop state, below the 1.5 m/s rule limit
/// for a safety buffer. Applied as a hard limit (planning and output).
pub const STOP_STATE_LINEAR_SPEED_LIMIT: f32 = 1.25; // m/s

/// Tracking and output stage parameters.
#[derive(Clone, Copy, Debug)]
pub struct TrackingParams {
    /// XY position feedback [K (1/s), MAX (m/s), ANTI_JITTER (m)].
    pub pos_fb_xy: Vector3f,
    /// Angular feedback [POS_K (1/s), POS_MAX (rad/s), ANTI_JITTER (rad), VEL_K].
    pub pos_fb_w: Vector4f,
    /// Divergence thresholds [pos linear (m), pos angular (rad), vel linear (m/s),
    /// vel angular (rad/s)].
    pub divergence_thresh: Vector4f,
    /// Feed-forward wheel current slope limit (A/s).
    pub wheel_current_slope_limit_a_per_s: f32,
    /// Body velocity output clamps (m/s, rad/s).
    pub body_vel_clamp_linear: f32,
    pub body_vel_clamp_angular: f32,
    /// Linear speed limit during the SSL stop state (m/s).
    pub stop_state_linear_speed_limit: f32,
}

impl Default for TrackingParams {
    fn default() -> Self {
        Self {
            pos_fb_xy: POS_FB_XY,
            pos_fb_w: POS_FB_W,
            divergence_thresh: TRACKING_DIVERGENCE_THRESHOLD,
            wheel_current_slope_limit_a_per_s: WHEEL_CURRENT_SLOPE_LIMIT_A_PER_S,
            body_vel_clamp_linear: BODY_VEL_CLAMP_LINEAR,
            body_vel_clamp_angular: BODY_VEL_CLAMP_ANGULAR,
            stop_state_linear_speed_limit: STOP_STATE_LINEAR_SPEED_LIMIT,
        }
    }
}

/// Body setpoints, in the robot (local) frame at the estimated heading.
#[derive(Copy, Clone, Default)]
pub struct BodySetpoints {
    pub vel: Vector3f,
    pub accel: Vector3f,
    /// Velocity that sets the friction feed-forward direction: `vel` without the angular
    /// rate feedback. The rate feedback carries gyro noise well above the friction
    /// deadband, which flipped the Coulomb term nearly every tick; the position feedback
    /// is kept so friction is still compensated for the corrections it commands (else
    /// holds stick short).
    pub vel_ref: Vector3f,
}

/// Per-tick values of the tracking stages (reference, errors, feedback terms) for test
/// instrumentation (HF capture, stage tests). Written every tick, never read by the
/// controller.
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

/// `v` limited to the hard linear speed limit, if any.
pub fn cap_linear_speed(ctx: &ControlContext, v: f32) -> f32 {
    match ctx.hard_limits.linear_speed {
        Some(limit) => v.min(limit),
        None => v,
    }
}

/// Plan or continue a trajectory, run feedback + feed-forward tracking, advance the
/// trajectory by `dt`, and return local-frame body setpoints.
///
/// # Replan decision
/// A new trajectory is produced by calling `make_traj(seed)` when:
/// - there is no existing trajectory, OR
/// - `key` differs from the last planned command, OR
/// - with vision, the previous reference's XY position is further than POS_FB_XY
///   MAX / K from the estimate (the trajectory restarts from the estimate rather than
///   being chased with saturated feedback).
///
/// # Seed selection
/// - An existing closed-loop trajectory: its current `sample()` state (continuous handoff).
/// - No trajectory, or an open-loop one: the state estimate.
///
/// # Reference
/// Position and velocity are the trajectory sample. The XY acceleration is the
/// acceleration of the previous tick's trajectory one period after its sample (the
/// current instant), so a replan's sub-period first segment (float rounding at a segment
/// boundary) does not set the whole tick's feed-forward; it is 0 on the first tick of a
/// trajectory started from the estimate. The angular acceleration is the difference to
/// the previous tick's reference angular velocity, clamped to `max_accel_angular`.
pub fn track<F>(
    ctx: &mut ControlContext,
    key: &[f32; COMMAND_KEY_LEN],
    max_accel_angular: f32,
    make_traj: F,
) -> Result<BodySetpoints, ControlsError>
where
    F: FnOnce(Vector6f) -> Result<TrackedTrajectory, ControlsError>,
{
    restart_if_xy_error_large(ctx);
    let fresh = ctx.tracking.trajectory.is_none();
    let seed_from_traj = !ctx.tracking.open_loop;
    plan_if_needed(ctx, key, seed_from_traj, make_traj)?;
    ctx.tracking.open_loop = false;

    let dt = ctx.dt;
    let t = &mut ctx.tracking;
    let traj = t.trajectory.as_mut().ok_or(ControlsError::InvalidInput)?;
    let (traj_state, sample_accel) = traj.sample();
    // After this, traj.sample() returns the state at the start of the next tick.
    traj.tick(dt);
    let end_accel = traj.sample().1;
    let accel_xy = if fresh {
        Vector2f::zeros()
    } else {
        t.next_ref_accel_xy
            .unwrap_or(Vector2f::new(sample_accel.x, sample_accel.y))
    };
    t.next_ref_accel_xy = Some(Vector2f::new(end_accel.x, end_accel.y));

    let accel_w = reference_accel_w(ctx, traj_state[5], max_accel_angular);
    set_reference(ctx, &traj_state);
    let traj_accel = Vector3f::new(accel_xy.x, accel_xy.y, accel_w);
    ctx.tracking.debug.ref_state = traj_state;
    ctx.tracking.debug.ref_accel = traj_accel;
    Ok(tracking_setpoints(ctx, traj_state, traj_accel))
}

/// Plan or continue a trajectory and drive it open loop: the setpoints are the
/// trajectory's own velocity and acceleration, with no feedback, turned into the local
/// frame at the estimated heading.
///
/// Replans under the same rule as `track` (without the XY restart), seeded from the
/// current trajectory state if one exists (open or closed loop), else the estimate.
/// Accel trajectories get the state-estimate heading each tick, so `AccelFrame::Body`
/// commands follow the robot's estimated frame.
pub fn track_open_loop<F>(
    ctx: &mut ControlContext,
    key: &[f32; COMMAND_KEY_LEN],
    make_traj: F,
) -> Result<BodySetpoints, ControlsError>
where
    F: FnOnce(Vector6f) -> Result<TrackedTrajectory, ControlsError>,
{
    let (traj_state, traj_accel) = advance_open_loop(ctx, key, make_traj)?;
    set_reference(ctx, &traj_state);
    ctx.tracking.debug.ref_state = traj_state;
    ctx.tracking.debug.ref_accel = traj_accel;
    let to_local = z_rotation_mat(-ctx.estimate.state.z);
    let traj_vel: Vector3f = traj_state.fixed_rows::<3>(3).into();
    Ok(BodySetpoints {
        vel: to_local * traj_vel,
        accel: to_local * traj_accel,
        vel_ref: to_local * traj_vel,
    })
}

/// Ramp toward the velocity `target` (in `frame`) at `max_accel_linear` /
/// `max_accel_angular`. XY outputs the ramp's velocity and acceleration (local frame) with
/// no feedback. W outputs the ramp's angular velocity plus P on the angular rate error
/// (`pos_fb_w` VEL_K); its acceleration is the difference to the previous tick's
/// reference angular velocity, clamped to `max_accel_angular`. With vision, the ramp
/// restarts from the estimate (position and velocity) when its integrated XY position is
/// further than POS_FB_XY MAX / K from the estimate.
pub fn track_velocity(
    ctx: &mut ControlContext,
    key: &[f32; COMMAND_KEY_LEN],
    frame: VelocityFrame,
    target: Vector3f,
    max_vel_linear: f32,
    max_vel_angular: f32,
    max_accel_linear: f32,
    max_accel_angular: f32,
) -> Result<BodySetpoints, ControlsError> {
    let mut target = target;
    let v = hypotf(target.x, target.y);
    if v > max_vel_linear {
        target.x *= max_vel_linear / v;
        target.y *= max_vel_linear / v;
    }
    target.z = target.z.clamp(-max_vel_angular, max_vel_angular);

    restart_if_xy_error_large(ctx);
    let heading = ctx.estimate.state.z;
    let dt = ctx.dt;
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
    let (traj_state, traj_accel) = advance_open_loop(ctx, key, make)?;

    let accel_w = reference_accel_w(ctx, traj_state[5], max_accel_angular);
    set_reference(ctx, &traj_state);

    let to_local = z_rotation_mat(-heading);
    let traj_vel: Vector3f = traj_state.fixed_rows::<3>(3).into();
    let vel_ref = to_local * traj_vel;
    let mut vel = vel_ref;
    let mut accel = to_local * traj_accel;
    let k_vel_w = if ctx.bypassed(stage_bypass::W_FB) {
        0.0
    } else {
        ctx.params.tracking.pos_fb_w[3]
    };
    let rate_fb_w = (traj_vel.z - ctx.estimate.state[5]) * k_vel_w;
    vel.z = traj_vel.z + rate_fb_w;
    accel.z = accel_w;
    let dbg = &mut ctx.tracking.debug;
    dbg.ref_state = traj_state;
    dbg.ref_accel = Vector3f::new(traj_accel.x, traj_accel.y, accel_w);
    dbg.rate_fb_w = rate_fb_w;
    Ok(BodySetpoints {
        vel,
        accel,
        vel_ref,
    })
}

/// Output stage: body setpoints (local frame at the estimated heading) to wheel velocity
/// and feed-forward current setpoints, in velocity + current mode.
///
/// Hard linear speed limit, half-period rotation compensation, body velocity clamp,
/// acceleration and friction feed-forward through the robot model (divided by the
/// output efficiency), encoder model pre-compensation of the XY velocity, wheel current
/// slope limit and per-wheel feed-forward current clamp.
pub fn wheel_setpoints(ctx: &mut ControlContext, setpoints: BodySetpoints) -> WheelOutput {
    let params = ctx.params;
    let BodySetpoints {
        mut vel,
        mut accel,
        mut vel_ref,
    } = setpoints;
    ctx.output.debug.vel_track = vel;

    // Hard linear speed limit on the output (feedback included).
    if let Some(limit) = ctx.hard_limits.linear_speed {
        for v in [&mut vel, &mut vel_ref] {
            let speed = hypotf(v.x, v.y);
            if speed > limit {
                v.x *= limit / speed;
                v.y *= limit / speed;
            }
        }
    }

    // Rotation compensation: turn the XY outputs back by half the rotation during the
    // control period.
    if !ctx.bypassed(stage_bypass::ROT_COMP) {
        let rot_comp = z_rotation_mat(-ctx.estimate.state[5] * ctx.dt * 0.5);
        vel = rot_comp * vel;
        accel = rot_comp * accel;
        vel_ref = rot_comp * vel_ref;
    }

    // Clamp body-level velocity before converting to wheel velocity setpoints.
    let clamp = |v: Vector3f| {
        Vector3f::new(
            v.x.clamp(
                -params.tracking.body_vel_clamp_linear,
                params.tracking.body_vel_clamp_linear,
            ),
            v.y.clamp(
                -params.tracking.body_vel_clamp_linear,
                params.tracking.body_vel_clamp_linear,
            ),
            v.z.clamp(
                -params.tracking.body_vel_clamp_angular,
                params.tracking.body_vel_clamp_angular,
            ),
        )
    };
    let vel_clamped = clamp(vel);
    ctx.output.vel_clamped = vel_clamped != vel;
    let vel = vel_clamped;
    let vel_ref = clamp(vel_ref);
    ctx.output.body_vel = vel;
    ctx.output.body_accel = accel;

    // Feed-forward: friction compensation (vel_ref) plus the commanded acceleration,
    // divided by the output efficiency, to wheel current. (acc + F/m) / efficiency is
    // linear, so it is formed as the sum of its acceleration and friction parts.
    let robot_model = &ctx.robot_model;
    let ff_accel_part = if ctx.bypassed(stage_bypass::ACCEL_FF) {
        Vector3f::zeros()
    } else {
        robot_model.feedforward_local_accel(Vector3f::zeros(), accel)
    };
    let ff_friction_part = if ctx.bypassed(stage_bypass::FRICTION_FF) {
        Vector3f::zeros()
    } else {
        robot_model.feedforward_local_accel(vel_ref, Vector3f::zeros())
    };
    let ff_accel = ff_accel_part + ff_friction_part;
    let target_currents =
        robot_model.torques_to_currents(robot_model.transform_accel2wheel_local() * ff_accel);

    // Encoder model: pre-compensate the XY velocity command, then step the model with
    // the compensated command.
    let vel_comp = if ctx.bypassed(stage_bypass::ENC_MODEL) {
        vel
    } else {
        let vel_comp_xy = ctx.output.enc_model.invert(&Vector2f::new(vel.x, vel.y));
        ctx.output.enc_model.step(&vel_comp_xy);
        Vector3f::new(vel_comp_xy.x, vel_comp_xy.y, vel.z)
    };

    // Wheel current slope limit.
    let max_step = if ctx.bypassed(stage_bypass::SLOPE_LIMIT) {
        f32::INFINITY
    } else {
        params.tracking.wheel_current_slope_limit_a_per_s * ctx.dt
    };
    let ff_current = &mut ctx.output.ff_current;
    for i in 0..4 {
        let step = (target_currents[i] - ff_current[i]).clamp(-max_step, max_step);
        ff_current[i] += step;
    }
    let ff_current = *ff_current;
    let robot_model = &ctx.robot_model;
    // Local-frame (motor-side) body acceleration the slope-limited wheel torques produce.
    ctx.output.accel_u_local = robot_model.transform_wheel2accel_local()
        * (ff_current * robot_model.get_params().motor_torque_constant_nmpa);
    let wheel_vel = robot_model.transform_vel2wheel_local() * vel_comp;

    // Per-wheel feed-forward current clamp (the wheel firmware clamps the total current
    // again, independently).
    let wheel_current =
        ff_current.map(|c| c.clamp(-WHEEL_FF_CURRENT_LIMIT_A, WHEEL_FF_CURRENT_LIMIT_A));
    ctx.output.ff_clamped = wheel_current != ff_current;

    let dbg = &mut ctx.output.debug;
    dbg.ff_accel = ff_accel_part;
    dbg.ff_friction = ff_friction_part;
    dbg.wheel_vel_kinematic = robot_model.transform_vel2wheel_local() * vel;
    dbg.wheel_current_target = target_currents;

    (MotorMode::VelocityCurrent, wheel_vel, wheel_current)
}

/// Whether the closed-loop trajectory has diverged from the estimate (e.g. a collision
/// knocked the robot off course): its position or velocity error exceeds
/// `tracking_divergence_thresh`. False without a closed-loop trajectory.
pub fn diverged(ctx: &ControlContext) -> bool {
    if ctx.tracking.open_loop {
        return false;
    }
    let Some(traj) = ctx.tracking.trajectory.as_ref() else {
        return false;
    };
    let traj_state = traj.sample().0;
    let est = ctx.estimate.state;
    let thresh = ctx.params.tracking.divergence_thresh;
    let linear_pos_error = hypotf(traj_state[0] - est[0], traj_state[1] - est[1]);
    let angular_pos_error = fabsf(remainderf(traj_state[2] - est[2], 2.0 * PI));
    let linear_vel_error = hypotf(traj_state[3] - est[3], traj_state[4] - est[4]);
    let angular_vel_error = fabsf(traj_state[5] - est[5]);
    linear_pos_error > thresh[0]
        || angular_pos_error > thresh[1]
        || linear_vel_error > thresh[2]
        || angular_vel_error > thresh[3]
}

/// Plan if needed (seeded from the current trajectory state when one exists), mark the
/// trajectory open loop, sample it and advance it by `dt`. Returns the global sample.
fn advance_open_loop<F>(
    ctx: &mut ControlContext,
    key: &[f32; COMMAND_KEY_LEN],
    make_traj: F,
) -> Result<(Vector6f, Vector3f), ControlsError>
where
    F: FnOnce(Vector6f) -> Result<TrackedTrajectory, ControlsError>,
{
    plan_if_needed(ctx, key, true, make_traj)?;
    ctx.tracking.open_loop = true;
    ctx.tracking.next_ref_accel_xy = None;

    let heading = ctx.estimate.state.z;
    let traj = ctx
        .tracking
        .trajectory
        .as_mut()
        .ok_or(ControlsError::InvalidInput)?;
    match traj {
        TrackedTrajectory::Accel(t) => t.set_body_heading(heading),
        TrackedTrajectory::VelocityRamp(t) => t.set_body_heading(heading),
        _ => {}
    }
    let sample = traj.sample();
    traj.tick(ctx.dt);
    Ok(sample)
}

/// With vision, drop the trajectory (so it is replanned from the estimate) when the
/// previous reference's XY position is further than where the XY position feedback
/// saturates (POS_FB_XY MAX / K) from the estimate.
fn restart_if_xy_error_large(ctx: &mut ControlContext) {
    if !ctx.state_estimator.vision_active() {
        return;
    }
    let Some(ref_xy) = ctx.tracking.last_ref_pos_xy else {
        return;
    };
    let est = ctx.estimate.state;
    let err = hypotf(ref_xy.x - est.x, ref_xy.y - est.y);
    let [k_xy, max_xy] = [
        ctx.params.tracking.pos_fb_xy[0],
        ctx.params.tracking.pos_fb_xy[1],
    ];
    if err > max_xy / k_xy {
        ctx.tracking.trajectory = None;
    }
}

/// Reference angular acceleration: difference of the reference angular velocity to the
/// previous tick's, clamped to `max_accel_angular` (0 without a previous reference).
fn reference_accel_w(ctx: &ControlContext, vel_w: f32, max_accel_angular: f32) -> f32 {
    let max = fabsf(max_accel_angular);
    match ctx.tracking.last_ref_vel_w {
        Some(last) => ((vel_w - last) / ctx.dt).clamp(-max, max),
        None => 0.0,
    }
}

fn set_reference(ctx: &mut ControlContext, traj_state: &Vector6f) {
    ctx.tracking.last_ref_pos_xy = Some(Vector2f::new(traj_state[0], traj_state[1]));
    ctx.tracking.last_ref_vel_w = Some(traj_state[5]);
}

/// Replan when there is no trajectory or `key` changed. The seed is the current
/// trajectory state when `seed_from_traj` and a trajectory exists, otherwise the state
/// estimate.
fn plan_if_needed<F>(
    ctx: &mut ControlContext,
    key: &[f32; COMMAND_KEY_LEN],
    seed_from_traj: bool,
    make_traj: F,
) -> Result<(), ControlsError>
where
    F: FnOnce(Vector6f) -> Result<TrackedTrajectory, ControlsError>,
{
    let t = &mut ctx.tracking;
    if t.trajectory.is_none() || t.prev_cmd.as_ref() != Some(key) {
        let seed = match t.trajectory.as_ref() {
            Some(traj) if seed_from_traj => traj.sample().0,
            _ => ctx.estimate.state,
        };
        match make_traj(seed) {
            Ok(new_traj) => t.trajectory = Some(new_traj),
            Err(e) => {
                t.trajectory = None;
                t.prev_cmd = None;
                return Err(e);
            }
        }
    }
    t.prev_cmd = Some(*key);
    Ok(())
}

/// Feedback + feed-forward tracking in the local frame from the trajectory reference
/// (global position/velocity/acceleration) and the state estimate.
///
/// XY: the reference velocity and acceleration are turned into the local frame at the
/// reference heading, then rotated by the heading error (reference minus estimate). The
/// position error gets P (magnitude-clamped), scaled by the anti-jitter ramp, turned
/// into the local frame at the estimated heading and added to the velocity; the
/// acceleration is scaled by the same ramp.
/// W: P on the orientation error (clamped) plus P on the angular velocity error against
/// the estimate, both scaled by the orientation anti-jitter ramp and added to the
/// reference angular velocity; the acceleration is scaled by the same ramp.
fn tracking_setpoints(
    ctx: &mut ControlContext,
    traj_state: Vector6f,
    traj_accel: Vector3f,
) -> BodySetpoints {
    let est = ctx.estimate.state;
    let heading = est.z;
    let traj_heading = traj_state[2];

    // XY
    let to_traj_local = z_rotation_mat(-traj_heading);
    let traj_vel_local = to_traj_local * Vector3f::new(traj_state[3], traj_state[4], 0.0);
    let traj_acc_local = to_traj_local * Vector3f::new(traj_accel.x, traj_accel.y, 0.0);
    let heading_err_rot = rotate2(traj_heading - heading);
    let mut vel_xy = heading_err_rot * Vector2f::new(traj_vel_local.x, traj_vel_local.y);
    let mut acc_xy = heading_err_rot * Vector2f::new(traj_acc_local.x, traj_acc_local.y);

    let fb_xy = ctx.params.tracking.pos_fb_xy;
    let [mut k_xy, max_xy, mut aj_xy] = [fb_xy[0], fb_xy[1], fb_xy[2]];
    if ctx.bypassed(stage_bypass::XY_FB) {
        k_xy = 0.0;
    }
    if ctx.bypassed(stage_bypass::ANTI_JITTER) {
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
    let fb_w = ctx.params.tracking.pos_fb_w;
    let [mut k_w, max_w, mut aj_w, mut k_vel_w] = [fb_w[0], fb_w[1], fb_w[2], fb_w[3]];
    if ctx.bypassed(stage_bypass::W_FB) {
        k_w = 0.0;
        k_vel_w = 0.0;
    }
    if ctx.bypassed(stage_bypass::ANTI_JITTER) {
        aj_w = 0.0;
    }
    let orient_err = remainderf(traj_heading - heading, 2.0 * PI);
    let pos_ctrl_w = (orient_err * k_w).clamp(-max_w, max_w);
    let scale_w = anti_jitter_scale(fabsf(orient_err), aj_w);
    let ang_vel_err = traj_state[5] - est[5];
    let vel_w = traj_state[5] + (pos_ctrl_w + ang_vel_err * k_vel_w) * scale_w;
    let acc_w = traj_accel.z * scale_w;

    let dbg = &mut ctx.tracking.debug;
    dbg.scale_xy = scale_xy;
    dbg.scale_w = scale_w;
    dbg.p_xy_local = p_xy_local;
    dbg.p_w = pos_ctrl_w * scale_w;
    dbg.rate_fb_w = ang_vel_err * k_vel_w * scale_w;

    BodySetpoints {
        vel: Vector3f::new(vel_xy.x, vel_xy.y, vel_w),
        accel: Vector3f::new(acc_xy.x, acc_xy.y, acc_w),
        vel_ref: Vector3f::new(vel_xy.x, vel_xy.y, traj_state[5] + pos_ctrl_w * scale_w),
    }
}

/// Linear 0..1 ramp over [0, thresh], 1 above it (and always 1 when the threshold is
/// disabled).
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
