//! Motion maneuvers, one per body control mode. Each turns its command (plain values,
//! with 0 for "default" on the limits) into local-frame setpoints every tick using the
//! tracking helpers of [`ControlContext`].

// The maneuver commands are passed as plain values.
#![allow(clippy::too_many_arguments)]

pub mod global_acceleration;
pub mod global_acceleration_open_loop;
pub mod global_position;
pub mod global_velocity;
pub mod heading_line;
pub mod heading_pivot;
pub mod local_acceleration;
pub mod local_acceleration_open_loop;
pub mod local_velocity;
pub mod point_line;
pub mod point_pivot;

pub use crate::controller::context::{ControlContext, ManeuverSetpoints};
use crate::trajectory::line::LinearParams;
use crate::trajectory::pivot::{PivotDirection, PivotParams};

pub trait Maneuver {
    /// Maneuver can only run with active vision. While vision is inactive and
    /// this maneuver is commanded, the body controller holds it and active-brakes.
    const REQUIRES_VISION: bool = false;

    /// Clear the maneuver's own state (it is left, or held by the body controller).
    fn reset(&mut self) {}
}

/// Length of a maneuver command key, see [`command_key`].
pub const COMMAND_KEY_LEN: usize = 16;

/// Maneuver ids for [`command_key`]: commands of different maneuvers never compare equal.
pub(crate) mod id {
    pub const GLOBAL_POSITION: f32 = 1.0;
    pub const GLOBAL_VELOCITY: f32 = 2.0;
    pub const LOCAL_VELOCITY: f32 = 3.0;
    pub const GLOBAL_ACCELERATION: f32 = 4.0;
    pub const LOCAL_ACCELERATION: f32 = 5.0;
    pub const GLOBAL_ACCELERATION_OPEN_LOOP: f32 = 6.0;
    pub const LOCAL_ACCELERATION_OPEN_LOOP: f32 = 7.0;
    pub const HEADING_PIVOT: f32 = 8.0;
    pub const POINT_PIVOT: f32 = 9.0;
    pub const HEADING_LINE: f32 = 10.0;
    pub const POINT_LINE: f32 = 11.0;
}

/// Identity of a maneuver command for replan detection (`ControlContext::run_traj_track`):
/// the maneuver id followed by the command values as given, zero padded. Two keys are
/// equal when the maneuver and every value are equal.
pub(crate) fn command_key(id: f32, values: &[f32]) -> [f32; COMMAND_KEY_LEN] {
    let mut key = [0.0; COMMAND_KEY_LEN];
    key[0] = id;
    key[1..=values.len()].copy_from_slice(values);
    key
}

/// `value`, or `default` when it is 0.
pub(crate) fn or_default(value: f32, default: f32) -> f32 {
    if value != 0.0 { value } else { default }
}

/// Key value of a pivot direction.
pub(crate) fn direction_key(direction: PivotDirection) -> f32 {
    match direction {
        PivotDirection::Forward => 0.0,
        PivotDirection::Backward => 1.0,
    }
}

/// Build [`PivotParams`] from the fields common to both pivot commands, falling
/// back to the per-field defaults when a limit is left at zero. The inset angle is used
/// as given (0 points the robot along the orbit tangent).
pub(crate) fn build_pivot_params(
    max_angular_vel: f32,
    max_angular_acc: f32,
    orbit_radius: f32,
    inset_angle: f32,
    direction: PivotDirection,
) -> PivotParams {
    let default_params = PivotParams::default();
    PivotParams {
        max_vel_angular: if max_angular_vel != 0.0 {
            max_angular_vel
        } else {
            default_params.max_vel_angular
        },
        max_accel_angular: if max_angular_acc != 0.0 {
            max_angular_acc
        } else {
            default_params.max_accel_angular
        },
        orbit_radius: if orbit_radius != 0.0 {
            orbit_radius
        } else {
            default_params.orbit_radius
        },
        inset_angle,
        direction,
    }
}

/// Build [`LinearParams`] from the limit fields common to both line commands,
/// falling back to the per-field defaults when a limit is left at zero.
pub(crate) fn build_linear_params(
    max_vel_colinear: f32,
    max_vel_perp: f32,
    max_vel_angular: f32,
    max_accel_colinear: f32,
    max_accel_perp: f32,
    max_accel_angular: f32,
    colinear_start_thresh: f32,
) -> LinearParams {
    let d = LinearParams::default();
    LinearParams {
        max_vel_colinear: if max_vel_colinear != 0.0 {
            max_vel_colinear
        } else {
            d.max_vel_colinear
        },
        max_vel_perp: if max_vel_perp != 0.0 {
            max_vel_perp
        } else {
            d.max_vel_perp
        },
        max_vel_angular: if max_vel_angular != 0.0 {
            max_vel_angular
        } else {
            d.max_vel_angular
        },
        max_accel_colinear: if max_accel_colinear != 0.0 {
            max_accel_colinear
        } else {
            d.max_accel_colinear
        },
        max_accel_perp: if max_accel_perp != 0.0 {
            max_accel_perp
        } else {
            d.max_accel_perp
        },
        max_accel_angular: if max_accel_angular != 0.0 {
            max_accel_angular
        } else {
            d.max_accel_angular
        },
        colinear_start_thresh_linear: if colinear_start_thresh != 0.0 {
            colinear_start_thresh
        } else {
            d.colinear_start_thresh_linear
        },
    }
}
