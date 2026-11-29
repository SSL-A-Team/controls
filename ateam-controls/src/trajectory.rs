use crate::accel_trajectory::AccelTrajectory;
use crate::bangbang_trajectory::BangBangTraj3D;
use crate::linear_trajectory::LinearTrajectory;
use crate::pivot_trajectory::PivotTrajectory;
use crate::velocity_ramp::VelocityRamp;
use crate::{Vector3f, Vector6f};

/// A self-contained trajectory that owns its time state.
///
/// After construction, call `tick(dt)` each control period to advance the
/// trajectory's internal clock, then `sample()` to read the current state and
/// acceleration. Internally t = 0 always means "right now".
pub trait Trajectory {
    /// Advance the trajectory's internal clock by `dt` seconds.
    fn tick(&mut self, dt: f32);

    /// Sample the trajectory at the current internal time.
    ///
    /// Returns `(state, accel)` where:
    /// - `state` is `[x, y, θ, ẋ, ẏ, θ̇]` at t = 0 (current time).
    /// - `accel` is `[ẍ, ÿ, θ̈]` commanded at t = 0.
    fn sample(&self) -> (Vector6f, Vector3f);
}

/// All trajectory types the body controller can track.
///
/// Provides static dispatch over trajectory types that each implement the
/// `Trajectory` trait directly (owning their own state).
#[derive(Clone, Copy)]
pub enum TrackedTrajectory {
    BangBang(BangBangTraj3D),
    Pivot(PivotTrajectory),
    Linear(LinearTrajectory),
    Accel(AccelTrajectory),
    VelocityRamp(VelocityRamp),
}

impl Trajectory for TrackedTrajectory {
    fn tick(&mut self, dt: f32) {
        match self {
            Self::BangBang(t) => t.tick(dt),
            Self::Pivot(t) => t.tick(dt),
            Self::Linear(t) => t.tick(dt),
            Self::Accel(t) => t.tick(dt),
            Self::VelocityRamp(t) => t.tick(dt),
        }
    }

    fn sample(&self) -> (Vector6f, Vector3f) {
        match self {
            Self::BangBang(t) => t.sample(),
            Self::Pivot(t) => t.sample(),
            Self::Linear(t) => t.sample(),
            Self::Accel(t) => t.sample(),
            Self::VelocityRamp(t) => t.sample(),
        }
    }
}
