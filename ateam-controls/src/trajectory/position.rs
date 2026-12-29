use crate::trajectory::Trajectory;
use crate::{ControlsError, Vector3f, Vector6f, sqrtf, wrap_angle};
use core::f32::consts::{FRAC_1_SQRT_2, PI};

// Trajectory limits
pub const DEFAULT_MAX_VEL_LINEAR: f32 = 3.0; // m/s
pub const DEFAULT_MAX_VEL_ANGULAR: f32 = 5.0 * PI; // rad/s
pub const DEFAULT_MAX_ACCEL_LINEAR: f32 = 2.0; // m/s^2
pub const DEFAULT_MAX_ACCEL_ANGULAR: f32 = 10.0 * PI; // rad/s^2
/// Max error (rad) of the X/Y acceleration split angle found by the time-sync
/// bisection in `BangBangTraj3D::from_target_pos`. 0.01 rad takes 8 pairs of 1D
/// solves and keeps the accel direction step between replans to ~1% of max accel
/// and the arrival time penalty below 1%. Values below ~1.2e-5 rad are limited by
/// the bisection step table (`XY_SYNC_ROTATIONS`).
pub const DEFAULT_XY_TRAJ_SYNC_ANGLE_PRECISION: f32 = 0.01; // rad

/// Parameters controlling trajectory velocity/acceleration limits and error tolerances.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrajectoryParams {
    pub max_vel_linear: f32,
    pub max_vel_angular: f32,
    pub max_accel_linear: f32,
    pub max_accel_angular: f32,
    /// Max error (rad) of the X/Y acceleration split angle found by the time-sync
    /// bisection in `BangBangTraj3D::from_target_pos`. Smaller takes more 1D solves per
    /// plan; values below the bisection step table's resolution (~1.2e-5 rad) run the full table.
    pub xy_sync_angle_precision: f32,
}

impl Default for TrajectoryParams {
    fn default() -> Self {
        Self {
            max_vel_linear: DEFAULT_MAX_VEL_LINEAR,
            max_vel_angular: DEFAULT_MAX_VEL_ANGULAR,
            max_accel_linear: DEFAULT_MAX_ACCEL_LINEAR,
            max_accel_angular: DEFAULT_MAX_ACCEL_ANGULAR,
            xy_sync_angle_precision: DEFAULT_XY_TRAJ_SYNC_ANGLE_PRECISION,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
/// sdd1: t1 -> t2, sdd2: t2 -> t3, sdd3: t3 -> t4
pub struct BangBangTraj1D {
    pub sdd1: f32,
    pub sdd2: f32,
    pub sdd3: f32,
    pub t1: f32,
    pub t2: f32,
    pub t3: f32,
    pub t4: f32,
    /// Exact intended velocity at and after `t4`. Stored explicitly (rather than
    /// relying on the accumulated integration value) so that sampling/coasting
    /// past `t4` uses the precise terminal velocity instead of a float-error
    /// residual, which would otherwise integrate into unbounded position drift.
    pub sd_final: f32,
}

impl BangBangTraj1D {
    pub fn time_shift(&mut self, dt: f32) {
        self.t1 += dt;
        self.t2 += dt;
        self.t3 += dt;
        self.t4 += dt;
    }
}

#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct BangBangTraj3D {
    /// X dimension bang-bang trajectory component
    pub x: BangBangTraj1D,
    /// Y dimension bang-bang trajectory component
    pub y: BangBangTraj1D,
    /// Z dimension (theta) bang-bang trajectory component
    pub z: BangBangTraj1D,
    /// Tracked robot state `[x, y, θ, ẋ, ẏ, θ̇]` at the current t=0.
    pub state: Vector6f,
}

impl BangBangTraj3D {
    /// Compute optimal bang-bang trajectory to reach a target position from an initial state.
    pub fn from_target_pos(
        init_state: Vector6f,
        target_pos: Vector3f,
        params: TrajectoryParams,
    ) -> Result<Self, ControlsError> {
        let (x_traj, y_traj) = solve_xy_pos_synced(
            init_state,
            target_pos,
            params,
            params.xy_sync_angle_precision,
        )?;
        // Compute theta target via shortest angular path so the trajectory
        // wraps through +/- pi instead of going the long way around.
        let theta_target = init_state[2] + wrap_angle(target_pos[2] - init_state[2]);
        Ok(BangBangTraj3D {
            x: x_traj,
            y: y_traj,
            z: solve_1d_pos(
                init_state[2],
                init_state[5],
                theta_target,
                params.max_vel_angular,
                params.max_accel_angular,
            )?,
            state: init_state,
        })
    }

    /// Compute optimal bang-bang trajectory to reach a target velocity from an
    /// initial full state. Only the velocity components of `init_state` shape the
    /// profile; the full state seeds the trajectory's internal current state.
    pub fn from_target_vel(
        init_state: Vector6f,
        target_vel: Vector3f,
        params: TrajectoryParams,
    ) -> Result<Self, ControlsError> {
        let init_vel = Vector3f::new(init_state[3], init_state[4], init_state[5]);
        let diff = target_vel - init_vel;
        let diff_xy_mag = sqrtf(diff.x * diff.x + diff.y * diff.y);

        // Solve for optimal ratio of x and y accelerations using magnitude to avoid division by zero
        let (xdd, x_time, ydd, y_time) = if diff_xy_mag < 1e-9 {
            (0.0, 0.0, 0.0, 0.0)
        } else {
            let xdd = diff.x * params.max_accel_linear / diff_xy_mag;
            let ydd = diff.y * params.max_accel_linear / diff_xy_mag;
            let t = diff_xy_mag / params.max_accel_linear;
            (xdd, t, ydd, t)
        };
        // Set max z (theta) acceleration
        let (zdd, z_time) = if diff.z.abs() < 1e-9 {
            (0.0, 0.0)
        } else {
            let zdd = params.max_accel_angular * diff.z.signum();
            (zdd, diff.z / zdd)
        };
        Ok(BangBangTraj3D {
            x: BangBangTraj1D {
                sdd1: xdd,
                sdd2: 0.0,
                sdd3: 0.0,
                t1: 0.0,
                t2: x_time,
                t3: x_time,
                t4: x_time,
                sd_final: target_vel.x,
            },
            y: BangBangTraj1D {
                sdd1: ydd,
                sdd2: 0.0,
                sdd3: 0.0,
                t1: 0.0,
                t2: y_time,
                t3: y_time,
                t4: y_time,
                sd_final: target_vel.y,
            },
            z: BangBangTraj1D {
                sdd1: zdd,
                sdd2: 0.0,
                sdd3: 0.0,
                t1: 0.0,
                t2: z_time,
                t3: z_time,
                t4: z_time,
                sd_final: target_vel.z,
            },
            state: init_state,
        })
    }

    pub fn time_shift(&mut self, dt: f32) {
        self.x.time_shift(dt);
        self.y.time_shift(dt);
        self.z.time_shift(dt);
    }

    pub fn end_time(&self) -> f32 {
        self.x.t4.max(self.y.t4).max(self.z.t4)
    }

    /// Get the full state (position + velocity) at time `t`, evaluated from the
    /// trajectory's internal current state at internal time 0.
    pub fn state_at(&self, t: f32) -> Result<Vector6f, ControlsError> {
        let (x_f, xd_f) = eval_1d_state_at(self.x, self.state[0], self.state[3], 0.0, t)?;
        let (y_f, yd_f) = eval_1d_state_at(self.y, self.state[1], self.state[4], 0.0, t)?;
        let (z_f, zd_f) = eval_1d_state_at(self.z, self.state[2], self.state[5], 0.0, t)?;
        Ok(Vector6f::new(x_f, y_f, wrap_angle(z_f), xd_f, yd_f, zd_f))
    }

    /// Get the acceleration command at time `t`.
    pub fn accel_at(&self, t: f32) -> Result<Vector3f, ControlsError> {
        Ok(Vector3f::new(
            eval_1d_accel_at(self.x, t)?,
            eval_1d_accel_at(self.y, t)?,
            eval_1d_accel_at(self.z, t)?,
        ))
    }
}

impl Trajectory for BangBangTraj3D {
    fn tick(&mut self, dt: f32) {
        if let Ok(next) = self.state_at(dt) {
            self.state = next;
        }
        self.time_shift(-dt);
    }

    fn sample(&self) -> (Vector6f, Vector3f) {
        // accel should always be defined for t=0, but default to zero if something goes wrong
        let accel = self.accel_at(0.0).unwrap_or_default();
        (self.state, accel)
    }
}

// --- 1D helper functions ---

/// Evaluate the bang-bang acceleration at time `t` for a 1D trajectory segment.
pub(crate) fn eval_1d_accel_at(traj: BangBangTraj1D, t: f32) -> Result<f32, ControlsError> {
    if t >= traj.t4 {
        return Ok(0.0);
    }
    if t >= traj.t3 {
        return Ok(traj.sdd3);
    }
    if t >= traj.t2 {
        return Ok(traj.sdd2);
    }
    if t >= traj.t1 {
        return Ok(traj.sdd1);
    }
    Err(ControlsError::InvalidTime)
}

/// Takes the initial velocity sd0, the desired positive change in position ds, and the bang-bang acceleration sdd.
/// Returns the positive acceleration time T1, the negative acceleration time T2, and the peak velocity reached Vpeak.
/// `inv_sdd` is `1 / sdd`, shared by the caller to avoid repeated divisions.
fn triangular_profile(
    sd0: f32,
    ds: f32,
    sdd: f32,
    inv_sdd: f32,
) -> Result<(f32, f32, f32), ControlsError> {
    if sd0 < 0.0 || ds < 0.0 || sdd < 0.0 {
        return Err(ControlsError::InvalidInput);
    }

    let t2 = sqrtf((sdd * ds + 0.5 * sd0 * sd0) * inv_sdd * inv_sdd);
    // t1 >= 0 whenever braking from sd0 does not overshoot ds (checked by the caller);
    // a negative value is float rounding when ds is the braking distance.
    let t1 = (t2 - sd0 * inv_sdd).max(0.0);
    let vpeak = sdd * t2;
    Ok((t1, t2, vpeak))
}

/// Takes the initial velocity sd0, the desired positive change in position ds, the bang-bang acceleration sdd, and the max velocity constraint sd_max.
/// Returns the acceleration or deceleration time T1, the coasting time T2, the negative acceleration time T3, and the acceleration used for T1 (sdd1).
/// `inv_sdd` is `1 / sdd`, shared by the caller to avoid repeated divisions.
fn trapezoidal_profile(
    sd0: f32,
    ds: f32,
    sdd: f32,
    inv_sdd: f32,
    sd_max: f32,
) -> Result<(f32, f32, f32, f32), ControlsError> {
    if sd0 < 0.0 || ds <= 0.0 || sdd <= 0.0 || sd_max <= 0.0 {
        // allow sd0 to be zero
        return Err(ControlsError::InvalidInput);
    }

    // The first period of time can either be acceleration to max velocity or deceleration to max velocity
    let t1;
    let d1;
    let sdd1;
    if sd0 > sd_max {
        t1 = (sd0 - sd_max) * inv_sdd; // deceleration time
        d1 = sd_max * t1 + 0.5 * (sd0 - sd_max) * t1; // distance traveled during deceleration
        sdd1 = -sdd;
    } else {
        t1 = (sd_max - sd0) * inv_sdd; // acceleration time
        d1 = sd0 * t1 + 0.5 * (sd_max - sd0) * t1; // distance traveled during acceleration
        sdd1 = sdd;
    }
    let t3 = sd_max * inv_sdd; // breaking time
    let d3 = 0.5 * sd_max * t3; // distance traveled during the deceleration
    // Coast distance. It is >= 0 whenever the trapezoid applies (peak velocity >= sd_max,
    // and braking from sd0 does not overshoot ds); a negative value is float rounding,
    // e.g. when ds is exactly the braking distance from sd0 > sd_max.
    let d2 = (ds - d1 - d3).max(0.0);
    let t2 = d2 / sd_max; // coasting time
    Ok((t1, t2, t3, sdd1))
}

/// Returns the time it took to brake at deceleration `1 / inv_sdd` and the resulting position.
fn compute_brake(s0: f32, sd0: f32, inv_sdd: f32) -> (f32, f32) {
    let time_to_rest = sd0.abs() * inv_sdd.abs();
    let sf = s0 + 0.5 * sd0 * time_to_rest;
    (time_to_rest, sf)
}

/// Solve a one-dimensional constant-acceleration bang-bang that brings the
/// velocity from `sd0` to `sd_target`. Position is unconstrained (velocity-only
/// target); the profile is a single acceleration segment at `±sdd_max`.
pub(crate) fn solve_1d_vel(
    sd0: f32,
    sd_target: f32,
    sdd_max: f32,
) -> Result<BangBangTraj1D, ControlsError> {
    if sdd_max <= 0.0 {
        return Err(ControlsError::InvalidInput);
    }
    let diff = sd_target - sd0;
    if diff.abs() < 1e-9 {
        // Already at the target velocity: coast there exactly.
        return Ok(BangBangTraj1D {
            sd_final: sd_target,
            ..Default::default()
        });
    }
    let sdd = sdd_max * diff.signum();
    let t = diff / sdd; // always positive since sdd shares diff's sign
    Ok(BangBangTraj1D {
        sdd1: sdd,
        sdd2: 0.0,
        sdd3: 0.0,
        t1: 0.0,
        t2: t,
        t3: t,
        t4: t,
        sd_final: sd_target,
    })
}

/// (cos, sin) of the bisection step angles pi/2^(k+3) used by
/// `solve_xy_pos_synced`, so the split direction is rotated without trig calls.
/// Covers sync precisions down to pi/2^18 (~1.2e-5 rad).
const XY_SYNC_ROTATIONS: [(f32, f32); 16] = [
    (0.9238795, 0.38268343),
    (0.98078525, 0.19509032),
    (0.9951847, 0.09801714),
    (0.99879545, 0.049067676),
    (0.9996988, 0.024541229),
    (0.9999247, 0.012271538),
    (0.99998116, 0.0061358847),
    (0.9999953, 0.0030679568),
    (0.9999988, 0.0015339801),
    (0.9999997, 0.0007669903),
    (0.99999994, 0.00038349518),
    (1.0, 0.0001917476),
    (1.0, 9.58738e-05),
    (1.0, 4.79369e-05),
    (1.0, 2.396845e-05),
    (1.0, 1.1984225e-05),
];

const _: () = assert!(
    PI / 4.0 / (1u32 << XY_SYNC_ROTATIONS.len()) as f32 <= DEFAULT_XY_TRAJ_SYNC_ANGLE_PRECISION,
    "XY_SYNC_ROTATIONS is too short for DEFAULT_XY_TRAJ_SYNC_ANGLE_PRECISION"
);

/// Bisect the angle `alpha` that splits the linear velocity/acceleration limits
/// between X (cos alpha) and Y (sin alpha) so both axes finish at the same time,
/// to within `precision` rad. `alpha` is tracked as the unit vector
/// (cos alpha, sin alpha). If `precision` is finer than the last
/// `XY_SYNC_ROTATIONS` step, bisection stops at the end of the table.
fn solve_xy_pos_synced(
    init_state: Vector6f,
    target_pos: Vector3f,
    params: TrajectoryParams,
    precision: f32,
) -> Result<(BangBangTraj1D, BangBangTraj1D), ControlsError> {
    let (mut cos_alpha, mut sin_alpha) = (FRAC_1_SQRT_2, FRAC_1_SQRT_2);
    // Max angular error of `alpha` relative to the synchronizing direction.
    let mut error_bound = PI / 4.0;
    let mut step = 0;
    loop {
        let x_traj = solve_1d_pos(
            init_state[0],
            init_state[3],
            target_pos[0],
            cos_alpha * params.max_vel_linear,
            cos_alpha * params.max_accel_linear,
        )?;
        let y_traj = solve_1d_pos(
            init_state[1],
            init_state[4],
            target_pos[1],
            sin_alpha * params.max_vel_linear,
            sin_alpha * params.max_accel_linear,
        )?;
        if error_bound <= precision || step == XY_SYNC_ROTATIONS.len() {
            return Ok((x_traj, y_traj));
        }
        error_bound *= 0.5;
        let (cos_step, sin_step) = XY_SYNC_ROTATIONS[step];
        step += 1;
        // Rotate alpha by -/+ error_bound.
        (cos_alpha, sin_alpha) = if x_traj.t4 > y_traj.t4 {
            (
                cos_alpha * cos_step + sin_alpha * sin_step,
                sin_alpha * cos_step - cos_alpha * sin_step,
            )
        } else {
            (
                cos_alpha * cos_step - sin_alpha * sin_step,
                sin_alpha * cos_step + cos_alpha * sin_step,
            )
        };
    }
}

/// Solve one-dimensional bang-bang trajectory to reach target position `s_trg`.
pub(crate) fn solve_1d_pos(
    s0: f32,
    sd0: f32,
    s_trg: f32,
    sd_max: f32,
    sdd_max: f32,
) -> Result<BangBangTraj1D, ControlsError> {
    if sdd_max <= 0.0 || sd_max <= 0.0 {
        return Err(ControlsError::InvalidInput);
    }

    let inv_sdd_max = 1.0 / sdd_max;
    let mut traj = BangBangTraj1D::default();
    let mut s = s0;
    let mut sd = sd0;

    // First check if s will need to turn around (change sign in velocity):
    // a. the initial velocity points away from s_trg (or s is already at s_trg), or
    // b. braking at full deceleration overshoots s_trg.
    // Decided from the velocity direction and stopping distance rather than the braked
    // position, which can round to s0 itself for small velocities.
    if sd != 0.0 {
        let (brake_time, s_after_full_brake) = compute_brake(s, sd, inv_sdd_max);
        let ds0 = s_trg - s;
        let moving_toward = sd * ds0 > 0.0;
        let brake_dist = 0.5 * sd * sd * inv_sdd_max;
        if !moving_toward || brake_dist > ds0.abs() {
            // The trajectory requires a full brake to rest immediately to turn around
            traj.sdd1 = -sd.signum() * sdd_max; // acceleration should be in opposite direction of initial velocity
            traj.t2 += brake_time;
            traj.t3 += brake_time;
            traj.t4 += brake_time;
            s = s_after_full_brake;
            sd = 0.0;
            // The brake segment is merged with the following acceleration below, which
            // must then point the same way (back toward s_trg). If the braked position is
            // not past s_trg, the overshoot was float rounding: the brake alone ends at
            // the target.
            let ds = s_trg - s;
            if ds == 0.0 || ds.signum() == sd0.signum() {
                return Ok(traj);
            }
        }
    }

    // Solve triangular profile and check if unconstrained velocity is greater than sd_max
    let ds = s_trg - s;
    if ds == 0.0 {
        // At the target at rest.
        return Ok(traj);
    }
    let direction = ds.signum();
    let (t1, t2, vpeak) = triangular_profile(sd.abs(), ds.abs(), sdd_max, inv_sdd_max)?;
    if vpeak < sd_max {
        // accelerate towards target
        traj.sdd1 = direction * sdd_max; // NOTE: this could have already been set if brake to zero was added in the beginning of the trajectory, but the acceleration should be in the same direction here if that is the case
        traj.t2 += t1;
        traj.t3 += t1;
        traj.t4 += t1;

        // Skip the coasting time period
        // traj.sdd2 = 0.0;
        // traj.t3 += 0.0;
        // traj.t4 += 0.0;

        // brake towards target
        traj.sdd3 = -direction * sdd_max;
        traj.t4 += t2;
    } else {
        // Solve trapezoidal profile
        let (t1, t2, t3, sdd1) =
            trapezoidal_profile(sd.abs(), ds.abs(), sdd_max, inv_sdd_max, sd_max)?;

        // accelerate or decelerate to max velocity
        traj.sdd1 = direction * sdd1; // NOTE: this could have already been set if brake to zero was added in the beginning of the trajectory, but the acceleration should be in the same direction here if that is the case
        traj.t2 += t1;
        traj.t3 += t1;
        traj.t4 += t1;

        // coast
        traj.sdd2 = 0.0;
        traj.t3 += t2;
        traj.t4 += t2;

        // brake towards target
        traj.sdd3 = -direction * sdd_max;
        traj.t4 += t3;
    }

    Ok(traj)
}

/// Evaluate one-dimensional trajectory state (position, velocity) at time `t`.
pub(crate) fn eval_1d_state_at(
    traj: BangBangTraj1D,
    s: f32,
    sd: f32,
    current_time: f32,
    t: f32,
) -> Result<(f32, f32), ControlsError> {
    let mut s = s;
    let mut sd = sd;
    let mut current_time = current_time;

    if t < current_time {
        return Err(ControlsError::InvalidTime);
    }
    if traj.t1 > current_time {
        return Err(ControlsError::InvalidTime);
    }

    for (part_end_time, part_acceleration) in [
        (traj.t2, traj.sdd1),
        (traj.t3, traj.sdd2),
        (traj.t4, traj.sdd3),
    ] {
        if current_time < part_end_time {
            let time_in_part = if t < part_end_time {
                t - current_time
            } else {
                part_end_time - current_time
            };
            s += sd * time_in_part + 0.5 * part_acceleration * time_in_part * time_in_part; // v * t + 1/2 * a * t^2
            sd += part_acceleration * time_in_part; // a * t
            if t < part_end_time {
                return Ok((s, sd)); // reached the desired time
            } else {
                current_time = part_end_time;
            }
        }
    }
    // Coast at the exact intended terminal velocity for any remaining time past
    // the trajectory end. Using `traj.sd_final` (rather than the accumulated `sd`)
    // avoids integrating a float-error velocity residual into position drift.
    sd = traj.sd_final;
    s += sd * (t - current_time);
    Ok((s, sd))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Vector6f;
    use core::f32::consts::PI;
    use libm::fabsf;

    fn test_params() -> TrajectoryParams {
        TrajectoryParams {
            max_vel_linear: 3.0,
            max_vel_angular: 3.0 * PI,
            max_accel_linear: 2.0,
            max_accel_angular: 2.0 * PI,
            xy_sync_angle_precision: DEFAULT_XY_TRAJ_SYNC_ANGLE_PRECISION,
        }
    }

    #[test]
    fn pos_x() {
        let init = Vector6f::zeros();
        let target = Vector3f::new(1.0, 0.0, 0.0);
        let traj = BangBangTraj3D::from_target_pos(init, target, test_params()).unwrap();
        let end = traj.end_time();
        assert!(end > 0.0);
        let final_state = traj.state_at(end).unwrap();
        assert!((final_state[0] - 1.0).abs() < 1e-3);
        assert!((final_state[1]).abs() < 1e-3);
        assert!((final_state[2]).abs() < 1e-3);
    }

    #[test]
    fn pos_xy_sync_direction_within_precision() {
        // From rest, X and Y finish together when accel is split along the target direction.
        for (tx, ty) in [
            (2.0f32, 2.0f32),
            (1.0, 3.0),
            (3.0, 1.0),
            (2.0, 1.9),
            (-1.5, 0.4),
        ] {
            let traj = BangBangTraj3D::from_target_pos(
                Vector6f::zeros(),
                Vector3f::new(tx, ty, 0.0),
                test_params(),
            )
            .unwrap();
            let alpha = traj.y.sdd1.abs().atan2(traj.x.sdd1.abs());
            let ideal = ty.abs().atan2(tx.abs());
            assert!(
                fabsf(alpha - ideal) <= DEFAULT_XY_TRAJ_SYNC_ANGLE_PRECISION + 1e-4,
                "target ({tx}, {ty}): alpha {alpha} vs ideal {ideal}"
            );
        }
    }

    #[test]
    fn pos_xy_sync_stops_at_rotation_table_end() {
        // A precision finer than the table's last step still terminates and
        // lands within that step of the ideal direction, with a unit-length split.
        let last_step = PI / (1u32 << (XY_SYNC_ROTATIONS.len() + 2)) as f32;
        for (tx, ty) in [(2.0f32, 2.0f32), (1.0, 3.0), (3.0, 1.0), (-1.5, 0.4)] {
            let (x, y) = solve_xy_pos_synced(
                Vector6f::zeros(),
                Vector3f::new(tx, ty, 0.0),
                test_params(),
                0.0,
            )
            .unwrap();
            let alpha = y.sdd1.abs().atan2(x.sdd1.abs());
            let ideal = ty.abs().atan2(tx.abs());
            assert!(
                fabsf(alpha - ideal) <= last_step + 1e-5,
                "target ({tx}, {ty}): alpha {alpha} vs ideal {ideal}"
            );
            let norm = sqrtf(x.sdd1 * x.sdd1 + y.sdd1 * y.sdd1) / test_params().max_accel_linear;
            assert!(
                fabsf(norm - 1.0) < 1e-5,
                "target ({tx}, {ty}): |(cos, sin)| = {norm}"
            );
        }
    }

    #[test]
    fn pos_y() {
        let init = Vector6f::zeros();
        let target = Vector3f::new(0.0, 1.0, 0.0);
        let traj = BangBangTraj3D::from_target_pos(init, target, test_params()).unwrap();
        let end = traj.end_time();
        let final_state = traj.state_at(end).unwrap();
        assert!((final_state[0]).abs() < 1e-3);
        assert!((final_state[1] - 1.0).abs() < 1e-3);
        assert!((final_state[2]).abs() < 1e-3);
    }

    #[test]
    fn pos_z() {
        let init = Vector6f::zeros();
        let target = Vector3f::new(0.0, 0.0, 1.0);
        let traj = BangBangTraj3D::from_target_pos(init, target, test_params()).unwrap();
        let end = traj.end_time();
        let final_state = traj.state_at(end).unwrap();
        assert!((final_state[0]).abs() < 1e-3);
        assert!((final_state[1]).abs() < 1e-3);
        assert!((final_state[2] - 1.0).abs() < 1e-3);
    }

    #[test]
    fn pos_xyz() {
        let init = Vector6f::zeros();
        let target = Vector3f::new(1.0, 1.0, 1.0);
        let traj = BangBangTraj3D::from_target_pos(init, target, test_params()).unwrap();
        let end = traj.end_time();
        let final_state = traj.state_at(end).unwrap();
        assert!((final_state[0] - 1.0).abs() < 1e-3);
        assert!((final_state[1] - 1.0).abs() < 1e-3);
        assert!((final_state[2] - 1.0).abs() < 1e-3);
    }

    #[test]
    fn pos_negative() {
        let init = Vector6f::zeros();
        let target = Vector3f::new(-2.0, -1.5, -0.5);
        let traj = BangBangTraj3D::from_target_pos(init, target, test_params()).unwrap();
        let end = traj.end_time();
        let final_state = traj.state_at(end).unwrap();
        assert!((final_state[0] - (-2.0)).abs() < 1e-3);
        assert!((final_state[1] - (-1.5)).abs() < 1e-3);
        assert!((final_state[2] - (-0.5)).abs() < 1e-3);
    }

    #[test]
    fn pos_final_velocity_zero() {
        let init = Vector6f::zeros();
        let target = Vector3f::new(1.0, 0.5, 0.0);
        let traj = BangBangTraj3D::from_target_pos(init, target, test_params()).unwrap();
        let end = traj.end_time();
        let final_state = traj.state_at(end).unwrap();
        assert!((final_state[3]).abs() < 1e-3);
        assert!((final_state[4]).abs() < 1e-3);
        assert!((final_state[5]).abs() < 1e-3);
    }

    #[test]
    fn accel_symmetry() {
        let init = Vector6f::zeros();
        let target = Vector3f::new(1.0, 0.0, 1.0);
        let traj = BangBangTraj3D::from_target_pos(init, target, test_params()).unwrap();
        assert!((traj.x.sdd1 - (-traj.x.sdd3)).abs() < 1e-6);
        assert!((traj.z.sdd1 - (-traj.z.sdd3)).abs() < 1e-6);
    }

    #[test]
    fn accel_at_time_after_end() {
        let init = Vector6f::zeros();
        let target = Vector3f::new(1.0, 0.0, 0.0);
        let traj = BangBangTraj3D::from_target_pos(init, target, test_params()).unwrap();
        let end = traj.end_time();
        let accel = traj.accel_at(end + 1.0).unwrap();
        assert!(accel.x.abs() < 1e-6);
        assert!(accel.y.abs() < 1e-6);
        assert!(accel.z.abs() < 1e-6);
    }

    #[test]
    fn accel_at_time_start() {
        let init = Vector6f::zeros();
        let target = Vector3f::new(1.0, 0.0, 0.0);
        let traj = BangBangTraj3D::from_target_pos(init, target, test_params()).unwrap();
        let accel = traj.accel_at(0.0).unwrap();
        assert!(accel.x.abs() > 0.0);
    }

    #[test]
    fn time_shift_3d() {
        let init = Vector6f::zeros();
        let target = Vector3f::new(1.0, 0.0, 0.0);
        let mut traj = BangBangTraj3D::from_target_pos(init, target, test_params()).unwrap();
        let shift = 2.5;
        let initial_end = traj.end_time();
        traj.time_shift(shift);
        let shifted_end = traj.end_time();
        assert!((shifted_end - initial_end - shift).abs() < 1e-6);
    }

    #[test]
    fn time_shift_1d() {
        let init = Vector6f::zeros();
        let target = Vector3f::new(1.0, 0.5, 0.0);
        let mut traj = BangBangTraj3D::from_target_pos(init, target, test_params()).unwrap();
        let orig_t1 = traj.x.t1;
        let shift = 3.0;
        traj.x.time_shift(shift);
        assert!((traj.x.t1 - orig_t1 - shift).abs() < 1e-6);
    }

    #[test]
    fn already_at_target() {
        let init = Vector6f::zeros();
        let target = Vector3f::new(0.0, 0.0, 0.0);
        let traj = BangBangTraj3D::from_target_pos(init, target, test_params()).unwrap();
        assert!(traj.end_time().abs() < 1e-6);
    }

    #[test]
    fn vel_target() {
        let init_state = Vector6f::zeros();
        let target_vel = Vector3f::new(0.3, 0.0, 0.0);
        let traj = BangBangTraj3D::from_target_vel(init_state, target_vel, test_params()).unwrap();
        let end = traj.end_time();
        assert!(end > 0.0);
        assert!(traj.x.sdd1 > 0.0);
    }

    #[test]
    fn vel_already_at_target() {
        let init_state = Vector6f::new(0.0, 0.0, 0.0, 0.2, 0.0, 0.0);
        let vel = Vector3f::new(0.2, 0.0, 0.0);
        let traj = BangBangTraj3D::from_target_vel(init_state, vel, test_params()).unwrap();
        assert!(traj.end_time().abs() < 1e-6);
    }

    #[test]
    fn pos_no_drift_when_ticked_past_end() {
        // Regression: ticking a position trajectory far past its end must not let a
        // float-error velocity residual integrate into position drift.
        let init = Vector6f::zeros();
        let target = Vector3f::new(1.3, 0.7, 1.1);
        let mut traj = BangBangTraj3D::from_target_pos(init, target, test_params()).unwrap();
        let end = traj.end_time();
        let dt = 0.001;
        let n = ((end + 3.0) / dt) as usize;
        for _ in 0..n {
            traj.tick(dt);
        }
        let (st, _) = traj.sample();
        // Position holds the target exactly (no growing drift) and velocity is 0.
        assert!((st[0] - 1.3).abs() < 1e-3, "x drifted: {}", st[0]);
        assert!((st[1] - 0.7).abs() < 1e-3, "y drifted: {}", st[1]);
        assert!((st[2] - 1.1).abs() < 1e-3, "theta drifted: {}", st[2]);
        assert!(
            st[3].abs() < 1e-6 && st[4].abs() < 1e-6 && st[5].abs() < 1e-6,
            "residual velocity"
        );
    }

    #[test]
    fn vel_coasts_at_exact_target_past_end() {
        // A velocity trajectory must coast at exactly the target velocity past its
        // end, so position advances at the intended rate without residual error.
        let init = Vector6f::zeros();
        let target = Vector3f::new(0.6, 0.0, 0.0);
        let traj = BangBangTraj3D::from_target_vel(init, target, test_params()).unwrap();
        let end = traj.end_time();
        let a = traj.state_at(end + 1.0).unwrap();
        let b = traj.state_at(end + 2.0).unwrap();
        // Velocity is exactly the target at both samples.
        assert_eq!(a[3], 0.6);
        assert_eq!(b[3], 0.6);
        // Position advances by exactly target * 1s between the two samples.
        assert!(((b[0] - a[0]) - 0.6).abs() < 1e-5, "delta {}", b[0] - a[0]);
    }

    #[test]
    fn state_at_midpoint() {
        let init = Vector6f::zeros();
        let target = Vector3f::new(2.0, 0.0, 0.0);
        let traj = BangBangTraj3D::from_target_pos(init, target, test_params()).unwrap();
        let end = traj.end_time();
        let mid = end / 2.0;
        let mid_state = traj.state_at(mid).unwrap();
        assert!(mid_state[0] > 0.0);
        assert!(mid_state[0] < 2.0);
    }

    #[test]
    fn theta_wraps_around_pi() {
        let start_theta = 2.8_f32;
        let target_theta = -2.8_f32;
        let init = Vector6f::new(0.0, 0.0, start_theta, 0.0, 0.0, 0.0);
        let target = Vector3f::new(0.0, 0.0, target_theta);
        let traj = BangBangTraj3D::from_target_pos(init, target, test_params()).unwrap();
        let end = traj.end_time();
        assert!(end > 0.0);

        let n = 50;
        for i in 0..=n {
            let t = end * (i as f32) / (n as f32);
            let st = traj.state_at(t).unwrap();
            let theta = st[2];
            assert!(
                fabsf(theta) > PI / 2.0,
                "theta crossed through 0 at sample {} (t={}, theta={})",
                i,
                t,
                theta
            );
        }
    }

    #[test]
    fn theta_stays_within_pi_bounds() {
        let cases: &[(f32, f32)] = &[
            (0.0, 2.5),
            (0.0, -2.5),
            (2.8, -2.8),
            (-2.8, 2.8),
            (1.0, -1.0),
            (3.0, 0.5),
            (-3.0, -0.5),
        ];

        let params = test_params();
        let n = 100;

        for &(start, target_theta) in cases {
            let init = Vector6f::new(0.0, 0.0, start, 0.0, 0.0, 0.0);
            let target = Vector3f::new(0.0, 0.0, target_theta);
            let traj = BangBangTraj3D::from_target_pos(init, target, params).unwrap();
            let end = traj.end_time();

            for i in 0..=n {
                let t = end * (i as f32) / (n as f32);
                let st = traj.state_at(t).unwrap();
                let theta = st[2];
                assert!(
                    theta <= PI + 1e-3,
                    "theta > π: start={} target={} t={} theta={}",
                    start,
                    target_theta,
                    t,
                    theta
                );
                assert!(
                    theta >= -PI - 1e-3,
                    "theta < -π: start={} target={} t={} theta={}",
                    start,
                    target_theta,
                    t,
                    theta
                );
            }
        }
    }

    #[test]
    fn pos_overspeed_at_exact_braking_distance() {
        // Angular axis at the end of a turn, decelerating while above a velocity limit
        // that was just lowered: the remaining distance is the braking distance, so the
        // coast is zero and rounded slightly negative.
        let traj = solve_1d_pos(1.1645707, 5.052097, 1.5707927, 5.044235, 31.415928).unwrap();
        let (s, sd) = eval_1d_state_at(traj, 1.1645707, 5.052097, 0.0, traj.t4).unwrap();
        assert!(fabsf(s - 1.5707927) < 1e-4, "s {s}");
        assert!(fabsf(sd) < 1e-3, "sd {sd}");
    }

    #[test]
    fn pos_solves_at_braking_distance_boundary() {
        // Start exactly at the braking distance from the target, with the velocity limit
        // below, at, and above the initial speed; it must always solve, end at rest at the
        // target, and have no negative segment durations.
        let a = 7.0f32;
        for i in 0..2000 {
            let sd0 = 0.01 + 0.0025 * i as f32;
            let s0 = 0.3 * (i % 7) as f32 - 0.9 + 1e-4 * i as f32;
            let s_trg = s0 + sd0 * sd0 / (2.0 * a);
            for vmax in [sd0 * 0.999, sd0, sd0 * 1.001, sd0 * 2.0] {
                let traj = solve_1d_pos(s0, sd0, s_trg, vmax, a)
                    .unwrap_or_else(|e| panic!("{e:?} sd0 {sd0} vmax {vmax}"));
                assert!(traj.t1 <= traj.t2 && traj.t2 <= traj.t3 && traj.t3 <= traj.t4);
                let (s, sd) = eval_1d_state_at(traj, s0, sd0, 0.0, traj.t4).unwrap();
                assert!(
                    fabsf(s - s_trg) < 1e-3 * (1.0 + s_trg.abs()),
                    "s {s} trg {s_trg}"
                );
                assert!(fabsf(sd) < 1e-3 * (1.0 + sd0), "sd {sd}");
            }
        }
    }

    #[test]
    fn pos_small_velocity_toward_target_no_false_turnaround() {
        // The braking displacement of a tiny velocity is below the float resolution of
        // the position; the profile must still use the actual initial velocity.
        let (s0, sd0, s_trg, vmax, a) = (
            -0.16606951f32,
            -0.00079944235f32,
            -1.1701027f32,
            0.13714969f32,
            71.73768f32,
        );
        let traj = solve_1d_pos(s0, sd0, s_trg, vmax, a).unwrap();
        let (s, sd) = eval_1d_state_at(traj, s0, sd0, 0.0, traj.t4).unwrap();
        assert!(fabsf(s - s_trg) < 1e-4, "s {s}");
        assert!(fabsf(sd) < 1e-4, "sd {sd}");
        // Peak speed never exceeds the limit.
        let (_, sd_mid) = eval_1d_state_at(traj, s0, sd0, 0.0, traj.t2).unwrap();
        assert!(fabsf(sd_mid) <= vmax * 1.0001, "sd_mid {sd_mid}");
    }

    #[test]
    fn pos_rounding_turnaround_does_not_reverse() {
        // Stopping distance exceeds the remaining distance by one ulp, while the braked
        // position rounds to just short of the target: the brake alone must end there.
        let (s0, sd0, vmax, a) = (-0.7862508f32, 13.968931f32, 17.233046f32, 99.34539f32);
        let s_trg = 0.1958332f32;
        let traj = solve_1d_pos(s0, sd0, s_trg, vmax, a).unwrap();
        let (s, sd) = eval_1d_state_at(traj, s0, sd0, 0.0, traj.t4).unwrap();
        assert!(fabsf(s - s_trg) < 1e-4, "s {s}");
        assert!(fabsf(sd) < 1e-3, "sd {sd}");
    }
}
