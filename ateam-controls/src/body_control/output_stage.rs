//! Feed-forward output stage: commanded body velocity and acceleration to wheel
//! velocity and current setpoints, within the per-wheel current budget.

use super::params::{
    BODY_ACCEL_CLAMP_ANGULAR, BODY_ACCEL_CLAMP_LINEAR, FRICTION_VEL_LPF_HZ,
    WHEEL_CURRENT_SLOPE_LIMIT_A_PER_S,
};
use crate::robot_model::RobotModel;
use crate::{z_rotation_mat, Vector2f, Vector3f, Vector4f};
use core::f32::consts::PI;
use libm::{fabsf, remainderf};

/// Wheel setpoints produced by [`OutputStage::update`].
#[derive(Clone, Copy, Default, Debug)]
pub struct WheelSetpoints {
    /// Wheel velocity setpoint (rad/s), including slip compensation.
    pub vel: Vector4f,
    /// Slope-limited wheel current feed-forward (A).
    pub current: Vector4f,
    /// Wheel torque for `current` (N*m).
    pub torque: Vector4f,
    /// Commanded body acceleration in the output (local) frame, before friction
    /// and efficiency.
    pub accel_local: Vector3f,
    /// Local-frame (motor-side) body acceleration the slope-limited wheel torques produce.
    pub accel_u_local: Vector3f,
    /// The acceleration was clamped or scaled down to fit the current budget.
    pub accel_limited: bool,
}

/// Inputs to [`OutputStage::update`].
#[derive(Clone, Copy, Debug)]
pub struct OutputInput {
    /// Heading (rad) rotating the global commands into the local frame: the
    /// estimate advanced half a period.
    pub output_heading: f32,
    /// Global commanded velocity.
    pub body_vel: Vector3f,
    /// Global commanded acceleration.
    pub body_accel: Vector3f,
    /// Part of `body_vel.z` that is yaw-rate feedback; kept out of the friction
    /// compensation input.
    pub rate_fb_w: f32,
    /// Per-wheel feed-forward current limits (A).
    pub current_limits: Vector4f,
    /// Wheel slip feed-forward ((rad/s)/A).
    pub slip_comp: f32,
}

/// Feed-forward output stage. Runs in the robot (local) frame:
///
/// 1. Friction compensation for the low-passed commanded velocity (yaw-rate
///    feedback excluded), plus the commanded acceleration, each divided by the
///    output efficiency ([`RobotModel::feedforward_local_accel`]).
/// 2. Kinematics to wheel currents, fit into the per-wheel current limits:
///    friction first, then the largest uniform scale of the acceleration.
/// 3. Wheel current slope limit.
/// 4. Wheel velocity setpoints from the commanded velocity, raised by the slip
///    compensation times the linear part of each wheel's feed-forward current.
#[derive(Clone, Copy)]
pub struct OutputStage {
    dt: f32,
    /// Low-passed local commanded velocity used only for friction compensation.
    friction_vel_local_filt: Vector3f,
    friction_vel_alpha: f32,
    /// Slope-limited wheel current output (A); the slope limiter's state.
    wheel_current: Vector4f,
}

impl OutputStage {
    pub fn new(dt: f32) -> Self {
        Self {
            dt,
            friction_vel_local_filt: Vector3f::zeros(),
            friction_vel_alpha: {
                let tau = 1.0 / (2.0 * PI * FRICTION_VEL_LPF_HZ);
                dt / (tau + dt)
            },
            wheel_current: Vector4f::zeros(),
        }
    }

    pub fn reset(&mut self) {
        self.friction_vel_local_filt = Vector3f::zeros();
        self.wheel_current = Vector4f::zeros();
    }

    /// Compute the wheel setpoints.
    pub fn update(&mut self, model: &RobotModel, input: &OutputInput) -> WheelSetpoints {
        let OutputInput {
            output_heading,
            body_vel,
            body_accel,
            rate_fb_w,
            current_limits,
            slip_comp,
        } = *input;
        let to_local = z_rotation_mat(-output_heading);
        let vel_local: Vector3f = to_local * body_vel;
        let accel_local: Vector3f = to_local * body_accel;
        // The commanded velocity carries the feedback terms (gyro / position noise); the steep
        // Coulomb ramp would pass that straight into the current, so low-pass it here.
        // Yaw-rate feedback is excluded: within the Coulomb ramp it acted as ~26 rad/s^2
        // per rad/s of gyro noise (angular accel jitter 2.1 -> 0.7 rad/s^2 without it).
        let vel_fric_local = vel_local - Vector3f::new(0.0, 0.0, rate_fb_w);
        self.friction_vel_local_filt +=
            (vel_fric_local - self.friction_vel_local_filt) * self.friction_vel_alpha;
        // Friction and acceleration parts of the feed-forward, each already divided
        // by the output efficiency ((acc + F_fric/m) / efficiency).
        let fric_accel_local =
            model.feedforward_local_accel(self.friction_vel_local_filt, Vector3f::zeros());
        let accel_ff_local = model.feedforward_local_accel(Vector3f::zeros(), accel_local);

        // Clamp the body-level acceleration before converting to wheel torques.
        let clamped_accel_local = Vector3f::new(
            accel_ff_local
                .x
                .clamp(-BODY_ACCEL_CLAMP_LINEAR, BODY_ACCEL_CLAMP_LINEAR),
            accel_ff_local
                .y
                .clamp(-BODY_ACCEL_CLAMP_LINEAR, BODY_ACCEL_CLAMP_LINEAR),
            accel_ff_local
                .z
                .clamp(-BODY_ACCEL_CLAMP_ANGULAR, BODY_ACCEL_CLAMP_ANGULAR),
        );
        let accel_clamped = clamped_accel_local != accel_ff_local;

        let mut wheel_vel = model.transform_vel2wheel_local() * (to_local * body_vel);

        // Fit the feed-forward into the per-wheel current budgets (thermally derated,
        // see thermal.rs) at the body level:
        // friction compensation first (it is what lets the robot move at all), then
        // the largest uniform scale s in [0, 1] of the acceleration vector for which
        // every wheel stays within the limit. Direction is preserved, and unlike
        // scaling the sum, saturation never eats the friction compensation.
        let accel_to_current =
            |a: &Vector3f| model.torques_to_currents(model.transform_accel2wheel_local() * a);
        let i_fric = accel_to_current(&fric_accel_local);
        let i_accel = accel_to_current(&clamped_accel_local);
        let limits = &current_limits;
        let mut fric_scale: f32 = 1.0;
        for i in 0..4 {
            if i_fric[i].abs() > limits[i] {
                fric_scale = fric_scale.min(limits[i] / i_fric[i].abs());
            }
        }
        let (fric_scale, accel_scale) = if fric_scale < 1.0 {
            (fric_scale, 0.0)
        } else {
            let mut s: f32 = 1.0;
            for i in 0..4 {
                let headroom = if i_accel[i] > 0.0 {
                    limits[i] - i_fric[i]
                } else {
                    limits[i] + i_fric[i]
                };
                if i_accel[i].abs() * s > headroom {
                    s = headroom / i_accel[i].abs();
                }
            }
            (1.0, s.clamp(0.0, 1.0))
        };
        let current_limited = fric_scale < 1.0 || accel_scale < 1.0;
        let target_currents = i_fric * fric_scale + i_accel * accel_scale;
        let max_step = WHEEL_CURRENT_SLOPE_LIMIT_A_PER_S * self.dt;
        for i in 0..4 {
            let step = (target_currents[i] - self.wheel_current[i]).clamp(-max_step, max_step);
            self.wheel_current[i] += step;
        }
        let torque = self.wheel_current * model.get_params().motor_torque_constant_nmpa;
        let accel_u_local: Vector3f = model.transform_wheel2accel_local() * torque;
        // Under linear load the wheel surface outruns the ground (omni rollers on
        // carpet), roughly in proportion to the wheel force. Without this the wheel
        // velocity loop holds the wheel at the kinematic setpoint and the body falls
        // behind. Rotation shows no such slip, so only the linear part counts.
        let applied_local = fric_accel_local * fric_scale + clamped_accel_local * accel_scale;
        let i_linear = accel_to_current(&Vector3f::new(applied_local.x, applied_local.y, 0.0));
        wheel_vel += i_linear * slip_comp;

        WheelSetpoints {
            vel: wheel_vel,
            current: self.wheel_current,
            torque,
            accel_local,
            accel_u_local,
            accel_limited: accel_clamped || current_limited,
        }
    }
}

/// Largest linear acceleration (m/s^2) the output stage can deliver along the
/// local direction `dir_local` while already moving that way: the same
/// friction-first fit as [`OutputStage`] (full Coulomb compensation, then the
/// largest acceleration that keeps every wheel within its feed-forward current
/// limit). Strongly direction dependent on an omni robot (robot 2: ~2.6 m/s^2
/// forward vs ~1.1 m/s^2 sideways at 3.5 A).
pub fn feasible_linear_accel(
    model: &RobotModel,
    current_limits: &Vector4f,
    dir_local: Vector2f,
) -> f32 {
    let n = dir_local.norm();
    if n < 1e-6 {
        return f32::INFINITY;
    }
    let u = Vector3f::new(dir_local.x / n, dir_local.y / n, 0.0);
    let m = model;
    let to_currents = |a: Vector3f| m.torques_to_currents(m.transform_accel2wheel_local() * a);
    let i_fric = to_currents(m.feedforward_local_accel(u * 0.5, Vector3f::zeros()));
    let i_unit = to_currents(m.feedforward_local_accel(Vector3f::zeros(), u));
    let limits = current_limits;
    let mut s = f32::INFINITY;
    for i in 0..4 {
        if fabsf(i_unit[i]) < 1e-6 {
            continue;
        }
        let headroom = if i_unit[i] > 0.0 {
            limits[i] - i_fric[i]
        } else {
            limits[i] + i_fric[i]
        };
        s = s.min(headroom / fabsf(i_unit[i]));
    }
    s.max(0.0)
}

/// Feasible linear acceleration for a straight move by `delta_xy` (global) while
/// the heading turns from `heading_from` to `heading_to`: the minimum of
/// [`feasible_linear_accel`] over headings sampled along the turn.
pub fn feasible_linear_accel_for_move(
    model: &RobotModel,
    current_limits: &Vector4f,
    delta_xy: Vector2f,
    heading_from: f32,
    heading_to: f32,
) -> f32 {
    const SAMPLES: usize = 5;
    let turn = remainderf(heading_to - heading_from, 2.0 * PI);
    let mut a = f32::INFINITY;
    for k in 0..SAMPLES {
        let h = heading_from + turn * (k as f32) / ((SAMPLES - 1) as f32);
        let (sn, cs) = (libm::sinf(h), libm::cosf(h));
        let local = Vector2f::new(
            cs * delta_xy.x + sn * delta_xy.y,
            -sn * delta_xy.x + cs * delta_xy.y,
        );
        a = a.min(feasible_linear_accel(model, current_limits, local));
    }
    a
}
