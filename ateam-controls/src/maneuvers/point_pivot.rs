use crate::ControlsError;
use crate::controller::context::ControlContext;
use crate::controller::{WheelOutput, tracking};
use crate::maneuvers::{Maneuver, build_pivot_params, command_key, direction_key, id};
use crate::trajectory::TrackedTrajectory;
use crate::trajectory::pivot::{PivotDirection, PivotTrajectory};

/// Pivots around a point in front of the robot until it faces a target point.
pub struct PointPivotManeuver;

impl PointPivotManeuver {
    pub fn new() -> Self {
        Self
    }

    /// `target_x`, `target_y`: field point (m) to face after the pivot.
    /// Limits of 0 use the defaults. `inset_angle` (rad) is the angle between the orbit
    /// tangent and the heading, toward the orbit center.
    pub fn update(
        &mut self,
        ctx: &mut ControlContext,
        target_x: f32,
        target_y: f32,
        max_angular_vel: f32,
        max_angular_acc: f32,
        orbit_radius: f32,
        inset_angle: f32,
        direction: PivotDirection,
    ) -> Result<WheelOutput, ControlsError> {
        let key = command_key(
            id::POINT_PIVOT,
            &[
                target_x,
                target_y,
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
            let traj = PivotTrajectory::from_target_point(seed, target_x, target_y, traj_params)?;
            Ok(TrackedTrajectory::Pivot(traj))
        })?;
        Ok(tracking::wheel_setpoints(ctx, setpoints))
    }
}

impl Default for PointPivotManeuver {
    fn default() -> Self {
        Self::new()
    }
}

impl Maneuver for PointPivotManeuver {}
