use crate::ControlsError;
use crate::controller::context::ControlContext;
use crate::controller::{WheelOutput, tracking};
use crate::maneuvers::{Maneuver, build_pivot_params, command_key, direction_key, id};
use crate::trajectory::TrackedTrajectory;
use crate::trajectory::pivot::{PivotDirection, PivotTrajectory};

/// Pivots around a point in front of the robot until it reaches a heading.
pub struct HeadingPivotManeuver;

impl HeadingPivotManeuver {
    pub fn new() -> Self {
        Self
    }

    /// `global_theta`: target heading (rad).
    /// Limits of 0 use the defaults. `inset_angle` (rad) is the angle between the orbit
    /// tangent and the heading, toward the orbit center.
    pub fn update(
        &mut self,
        ctx: &mut ControlContext,
        global_theta: f32,
        max_angular_vel: f32,
        max_angular_acc: f32,
        orbit_radius: f32,
        inset_angle: f32,
        direction: PivotDirection,
    ) -> Result<WheelOutput, ControlsError> {
        let key = command_key(
            id::HEADING_PIVOT,
            &[
                global_theta,
                max_angular_vel,
                max_angular_acc,
                orbit_radius,
                inset_angle,
                direction_key(direction),
            ],
        );
        let traj_params = build_pivot_params(
            max_angular_vel,
            max_angular_acc,
            orbit_radius,
            inset_angle,
            direction,
        );
        let setpoints = tracking::track(ctx, &key, traj_params.max_accel_angular, |seed| {
            let traj = PivotTrajectory::from_target_heading(seed, global_theta, traj_params)?;
            Ok(TrackedTrajectory::Pivot(traj))
        })?;
        Ok(tracking::wheel_setpoints(ctx, setpoints))
    }
}

impl Default for HeadingPivotManeuver {
    fn default() -> Self {
        Self::new()
    }
}

impl Maneuver for HeadingPivotManeuver {}
