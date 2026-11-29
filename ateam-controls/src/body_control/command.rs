//! Body controller commands.
//!
//! For limits, zero selects the default for that field (see the
//! `*Params::default()` of the trajectory the maneuver plans).

use crate::pivot_trajectory::PivotDirection;
use crate::Vector3f;

/// Drive to a global pose with a 3-axis bang-bang trajectory.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PositionCommand {
    pub x: f32,  // m
    pub y: f32,  // m
    pub theta: f32,  // rad
    pub max_vel_linear: f32,
    pub max_vel_angular: f32,
    pub max_accel_linear: f32,
    pub max_accel_angular: f32,
}

impl PositionCommand {
    pub fn pos(&self) -> Vector3f {
        Vector3f::new(self.x, self.y, self.theta)
    }
}

/// Ramp to a velocity, in the global or the robot frame.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct VelocityCommand {
    pub x: f32,  // m/s
    pub y: f32,  // m/s
    pub w: f32,  // rad/s
    pub max_accel_linear: f32,
    pub max_accel_angular: f32,
}

impl VelocityCommand {
    pub fn vel(&self) -> Vector3f {
        Vector3f::new(self.x, self.y, self.w)
    }
}

/// Constant acceleration, in the global or the robot frame.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AccelerationCommand {
    pub x: f32,  // m/s^2
    pub y: f32,  // m/s^2
    pub w: f32,  // rad/s^2
}

impl AccelerationCommand {
    pub fn accel(&self) -> Vector3f {
        Vector3f::new(self.x, self.y, self.w)
    }
}

/// Orbit limits shared by the pivot commands.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PivotLimits {
    pub max_vel_angular: f32,
    pub max_accel_angular: f32,
    pub orbit_radius: f32,
    /// Angle (rad) between the orbit tangent and the heading, toward the orbit
    /// center. Ignored when `compute_inset_angle` is set.
    pub inset_angle: f32,
    pub direction: PivotDirection,
    /// Derive the inset from the peak angular velocity instead of `inset_angle`.
    pub compute_inset_angle: bool,
}

/// Pivot (orbit the ball) to a global heading.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HeadingPivotCommand {
    pub theta: f32,  // rad
    pub limits: PivotLimits,
}

/// Pivot (orbit the ball) to face a global point.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PointPivotCommand {
    pub target_x: f32,  // m
    pub target_y: f32,  // m
    pub limits: PivotLimits,
}

/// Line and limits shared by the line commands.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LineSpec {
    /// A point the line passes through (m).
    pub start_x: f32,
    pub start_y: f32,
    /// Line direction (need not be normalized).
    pub dir_x: f32,
    pub dir_y: f32,
    /// Target velocity along the line (m/s).
    pub line_velocity: f32,
    pub max_vel_colinear: f32,
    pub max_vel_perp: f32,
    pub max_vel_angular: f32,
    pub max_accel_colinear: f32,
    pub max_accel_perp: f32,
    pub max_accel_angular: f32,
    /// Perpendicular distance (m) to the line below which colinear motion starts.
    pub colinear_start_thresh: f32,
}

/// Follow a line holding a global heading.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HeadingLineCommand {
    pub line: LineSpec,
    pub theta: f32,  // rad
}

/// Follow a line facing a global point.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PointLineCommand {
    pub line: LineSpec,
    pub target_x: f32,  // m
    pub target_y: f32,  // m
}

/// Maneuver to run. A change of variant restarts the maneuver; the active
/// trajectory is kept, so the new maneuver replans from it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum ManeuverCommand {
    /// Motors off (coast).
    #[default]
    Off,
    /// Active brake.
    EStopBrake,
    GlobalPosition(PositionCommand),
    GlobalVelocity(VelocityCommand),
    LocalVelocity(VelocityCommand),
    /// Integrated into a trajectory and tracked closed loop.
    GlobalAcceleration(AccelerationCommand),
    LocalAcceleration(AccelerationCommand),
    /// Integrated into a trajectory and commanded without position feedback.
    GlobalAccelerationOpenLoop(AccelerationCommand),
    /// Like `GlobalAccelerationOpenLoop`; rotated by the estimated heading each tick.
    LocalAccelerationOpenLoop(AccelerationCommand),
    HeadingPivot(HeadingPivotCommand),
    PointPivot(PointPivotCommand),
    HeadingLine(HeadingLineCommand),
    PointLine(PointLineCommand),
}

/// Full body controller command: the maneuver plus the game-state overrides.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BodyCommand {
    pub maneuver: ManeuverCommand,
    /// SSL HALT: maneuvers are held and the wheels actively braked.
    pub halt: bool,
    /// SSL STOP: linear speed is limited to `STOP_STATE_LINEAR_SPEED_LIMIT`.
    pub stop: bool,
    /// Emergency stop: the wheels are actively braked (the maneuver keeps running).
    pub emergency_stop: bool,
}
