//! Trajectory tracking calculations: feedback, feed-forward, trajectory
//! advance and divergence tests. Stateless; the caller owns the trajectory and
//! the filter states.

use super::params::{
    ControllerParams, DivergenceThresholds, FF_ACCEL_LOOKAHEAD_S, TRACKING_DIVERGENCE_RECOVERY_REST_WHEEL_VEL,
    TRAJ_RESET_ERROR_XY,
};
use super::ManeuverSetpoints;
use crate::trajectory::{TrackedTrajectory, Trajectory};
use crate::velocity_ramp::{VelocityFrame, VelocityRamp};
use crate::{Vector3f, Vector4f, Vector6f};
use core::f32::consts::PI;
use libm::{fabsf, hypotf, remainderf};

/// Smoothing factor of a first-order low-pass with corner `cutoff_hz`, sampled
/// every `dt` seconds: `y += (x - y) * alpha`.
pub fn lowpass_alpha(cutoff_hz: f32, dt: f32) -> f32 {
    let tau = 1.0 / (2.0 * PI * cutoff_hz);
    dt / (tau + dt)
}

/// One step of a first-order low-pass (see [`lowpass_alpha`]).
pub fn lowpass(y: f32, x: f32, alpha: f32) -> f32 {
    y + (x - y) * alpha
}

/// Heading used to rotate the global commanded velocity/accel into the local
/// frame for the wheel outputs: the estimate advanced by half a control
/// period, compensating the rotation during the period. `state` is the
/// global [x, y, theta, vx, vy, w] estimate.
pub fn output_heading(state: &Vector6f, dt: f32) -> f32 {
    state.z + state[5] * dt * 0.5
}

/// Linear 0..1 ramp over [0, thresh], 1 above it (and always 1 when the
/// threshold is disabled).
pub fn anti_jitter_scale(err_abs: f32, thresh: f32) -> f32 {
    if thresh <= 0.0 {
        1.0
    } else {
        (err_abs / thresh).clamp(0.0, 1.0)
    }
}

/// The XY tracking error is large enough (`TRAJ_RESET_ERROR_XY`) that the
/// position trajectory should restart from the estimate rather than be chased.
pub fn xy_reset_needed(traj: &TrackedTrajectory, state: &Vector6f) -> bool {
    let traj_pos = traj.sample().0;
    hypotf(traj_pos.x - state.x, traj_pos.y - state.y) > TRAJ_RESET_ERROR_XY
}

/// Sample a closed-loop trajectory, advance it by `dt`, and return the sampled
/// state with the feed-forward acceleration to track.
///
/// The acceleration is a mean rather than the instantaneous value: for
/// bang-bang trajectories XY is averaged over `FF_ACCEL_LOOKAHEAD_S`, and the
/// angular axis (all trajectories) over the step.
pub fn advance_tracked(traj: &mut TrackedTrajectory, dt: f32) -> (Vector6f, Vector3f) {
    let (traj_state, mut traj_accel) = traj.sample();
    // After this, traj.sample() returns the state at the start of the next tick.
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
    (traj_state, traj_accel)
}

/// Sample an open-loop trajectory and advance it by `dt`. The setpoints are the
/// trajectory's own velocity and acceleration, with no position feedback.
/// Accel and velocity-ramp trajectories first get `heading` (the estimate), so
/// robot-frame commands follow the robot's estimated frame.
pub fn advance_open_loop(traj: &mut TrackedTrajectory, heading: f32, dt: f32) -> ManeuverSetpoints {
    match traj {
        TrackedTrajectory::Accel(t) => t.set_body_heading(heading),
        TrackedTrajectory::VelocityRamp(t) => t.set_body_heading(heading),
        _ => {}
    }
    let (traj_state, traj_accel) = traj.sample();
    traj.tick(dt);
    ManeuverSetpoints {
        body_vel: traj_state.fixed_rows::<3>(3).into(),
        body_accel: traj_accel,
        rate_fb_w: 0.0,
    }
}

/// Feedback + feed-forward tracking: body setpoints from the trajectory sample
/// and the present-time estimate `state` (global).
///
/// Position error feeds the velocity setpoint; the acceleration output is the
/// trajectory feed-forward only. Both fade to zero inside the anti-jitter
/// thresholds so the outputs are exactly zero at rest. `yaw_rate_fb` is the
/// low-passed yaw rate for the angular rate feedback.
pub fn tracking_setpoints(
    params: &ControllerParams,
    traj_state: &Vector6f,
    traj_accel: &Vector3f,
    state: &Vector6f,
    yaw_rate_fb: f32,
) -> ManeuverSetpoints {
    let pos_estimate: Vector3f = state.fixed_rows::<3>(0).into();
    let traj_pos: Vector3f = traj_state.fixed_rows::<3>(0).into();
    let traj_vel: Vector3f = traj_state.fixed_rows::<3>(3).into();

    // XY: P on position, clamped in magnitude, then anti-jitter scaled.
    let fb_lin = params.pos_fb_linear;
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
    let fb_ang = params.pos_fb_angular;
    let [k_w, max_w, aj_w, k_vel_w] = [fb_ang.k, fb_ang.max, fb_ang.anti_jitter, fb_ang.k_vel];
    let err_w = remainderf(traj_pos.z - pos_estimate.z, 2.0 * PI);
    let pos_fb_w = (err_w * k_w).clamp(-max_w, max_w);
    let vel_fb_w = (traj_vel.z - yaw_rate_fb) * k_vel_w;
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

    ManeuverSetpoints {
        body_vel: vel_out,
        body_accel: accel_out,
        rate_fb_w: vel_fb_w * scale_w,
    }
}

/// Clamp a velocity-maneuver target: linear speed (as a vector) and angular.
pub fn limit_velocity_target(target: Vector3f, max_vel_linear: f32, max_vel_angular: f32) -> Vector3f {
    let mut target = target;
    let v = hypotf(target.x, target.y);
    if v > max_vel_linear {
        target.x *= max_vel_linear / v;
        target.y *= max_vel_linear / v;
    }
    target.z = target.z.clamp(-max_vel_angular, max_vel_angular);
    target
}

/// Velocity ramp toward `target` (in `frame`), seeded from `seed`.
pub fn plan_velocity_ramp(
    seed: Vector6f,
    heading: f32,
    frame: VelocityFrame,
    target: Vector3f,
    max_accel_linear: f32,
    max_accel_angular: f32,
    dt: f32,
) -> TrackedTrajectory {
    TrackedTrajectory::VelocityRamp(VelocityRamp::new(
        seed,
        heading,
        frame,
        target,
        max_accel_linear,
        max_accel_angular,
        dt,
    ))
}

/// Add P feedback on the angular rate error to open-loop setpoints (the
/// velocity maneuvers' only feedback). `k_vel_w` is
/// [`super::params::AngularPositionFeedback::k_vel`].
pub fn add_rate_feedback(setpoints: ManeuverSetpoints, k_vel_w: f32, yaw_rate_fb: f32) -> ManeuverSetpoints {
    let mut setpoints = setpoints;
    let rate_fb_w = (setpoints.body_vel.z - yaw_rate_fb) * k_vel_w;
    setpoints.body_vel.z += rate_fb_w;
    setpoints.rate_fb_w = rate_fb_w;
    setpoints
}

/// Trajectory-vs-estimate error exceeds a divergence threshold (e.g. a
/// collision knocked the robot off course).
pub fn tracking_diverged(traj_state: &Vector6f, state: &Vector6f, thresh: &DivergenceThresholds) -> bool {
    let traj_state_pos: Vector3f = traj_state.fixed_rows::<3>(0).into();
    let traj_state_vel: Vector3f = traj_state.fixed_rows::<3>(3).into();
    let pos_estimate: Vector3f = state.fixed_rows::<3>(0).into();
    let vel_estimate: Vector3f = state.fixed_rows::<3>(3).into();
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
    linear_pos_error > thresh.pos_linear
        || angular_pos_error > thresh.pos_angular
        || linear_vel_error > thresh.vel_linear
        || angular_vel_error > thresh.vel_angular
}

/// All wheels are below `TRACKING_DIVERGENCE_RECOVERY_REST_WHEEL_VEL`. Uses raw
/// encoder speeds, not the estimate, since divergence implies the estimate is
/// unreliable.
pub fn wheels_at_rest(wheel_vel: &Vector4f) -> bool {
    wheel_vel
        .iter()
        .all(|w| fabsf(*w) < TRACKING_DIVERGENCE_RECOVERY_REST_WHEEL_VEL)
}
