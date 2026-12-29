//! Reference trajectories the controller tracks, one per maneuver type: `position`
//! (bang-bang to a pose), `velocity` (velocity ramp), `acceleration` (constant acceleration),
//! `line` (move along a line) and `pivot` (orbit a point).

pub mod acceleration;
pub mod line;
pub mod pivot;
pub mod position;
pub mod velocity;

use crate::{Vector3f, Vector6f};
use acceleration::AccelTrajectory;
use line::LinearTrajectory;
use pivot::PivotTrajectory;
use position::BangBangTraj3D;
use velocity::VelocityRamp;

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

/// All trajectory types the controller can track.
///
/// Provides static dispatch over trajectory types that each implement the
/// `Trajectory` trait directly (owning their own state).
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
