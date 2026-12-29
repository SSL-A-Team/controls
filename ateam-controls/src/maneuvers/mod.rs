//! Motion maneuvers. A maneuver gets the whole controller state (`ControlContext`) every
//! tick and returns the motor mode and wheel setpoints; the commanded maneuvers take
//! their command as plain values (0 for "default" on the limits) and plan and track a
//! trajectory with `controller::tracking`. `ActiveManeuver` holds the running maneuver
//! and decides between the stop states (off, brakes) and the commanded maneuver.

// The maneuver commands are passed as plain values.
#![allow(clippy::too_many_arguments)]

/// Time without a command before the robot brakes to rest and turns its motors off (s).
pub const COMMAND_TIMEOUT_S: f32 = 0.5;

/// Maneuver selection parameters.
#[derive(Clone, Copy, Debug)]
pub struct ManeuverParams {
    /// Time without a command before the caller reports no command (s).
    pub command_timeout_s: f32,
}

impl Default for ManeuverParams {
    fn default() -> Self {
        Self {
            command_timeout_s: COMMAND_TIMEOUT_S,
        }
    }
}

pub mod brake;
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

use crate::controller::context::ControlContext;
use crate::controller::tracking;
use crate::controller::{MotorMode, WheelOutput};
use crate::trajectory::line::LinearParams;
use crate::trajectory::pivot::{PivotDirection, PivotParams};
use crate::{ControlsError, Vector4f};
use brake::BrakeManeuver;
use global_acceleration::GlobalAccelerationManeuver;
use global_acceleration_open_loop::GlobalAccelerationOpenLoopManeuver;
use global_position::GlobalPositionManeuver;
use global_velocity::GlobalVelocityManeuver;
use heading_line::HeadingLineManeuver;
use heading_pivot::HeadingPivotManeuver;
use local_acceleration::LocalAccelerationManeuver;
use local_acceleration_open_loop::LocalAccelerationOpenLoopManeuver;
use local_velocity::LocalVelocityManeuver;
use point_line::PointLineManeuver;
use point_pivot::PointPivotManeuver;

pub trait Maneuver {
    /// The maneuver only runs with active vision: it is not started without vision, and
    /// the robot brakes to rest when vision is lost while it runs.
    const REQUIRES_VISION: bool = false;
}

/// A commanded maneuver.
pub enum CommandedManeuver {
    GlobalPosition(GlobalPositionManeuver),
    GlobalVelocity(GlobalVelocityManeuver),
    LocalVelocity(LocalVelocityManeuver),
    GlobalAcceleration(GlobalAccelerationManeuver),
    LocalAcceleration(LocalAccelerationManeuver),
    GlobalAccelerationOpenLoop(GlobalAccelerationOpenLoopManeuver),
    LocalAccelerationOpenLoop(LocalAccelerationOpenLoopManeuver),
    HeadingPivot(HeadingPivotManeuver),
    PointPivot(PointPivotManeuver),
    HeadingLine(HeadingLineManeuver),
    PointLine(PointLineManeuver),
}

/// The running maneuver and the progression between the stop states and the commanded
/// maneuvers (`select`). Starts in `Off`, the state before any command.
#[derive(Default)]
pub enum ActiveManeuver {
    /// Motors off.
    #[default]
    Off,
    /// Brake while commanded (emergency stop, halt).
    HoldBrake(BrakeManeuver),
    /// Brake until the wheels are at rest, then `Off`.
    BrakeToRest(BrakeManeuver),
    /// A commanded maneuver, with the caller's id of its mode.
    Commanded(u8, CommandedManeuver),
}

impl ActiveManeuver {
    /// Pick this tick's maneuver. Run once per tick, after the state estimate and before
    /// `update`. The first rule that applies:
    ///
    /// 1. `off` (motors off commanded, or a hardware stop): `Off`.
    /// 2. Braking to rest: continue until the wheels are at rest, then `Off`.
    /// 3. `no_command` (none received yet, or timed out): `Off` stays `Off`, anything
    ///    else brakes to rest.
    /// 4. `brake` (emergency stop, halt): `HoldBrake`.
    /// 5. The commanded maneuver, mode `mode`, built by `construct` when it starts (or the
    ///    mode changes). It starts only when its vision requirement is met (`Off` waits
    ///    in `Off`, a brake brakes to rest). While it runs, losing required vision or
    ///    diverging from its trajectory brakes to rest.
    ///
    /// Entering a stop state resets the trajectory and output stage; switching between
    /// commanded maneuvers keeps the trajectory (continuous handoff).
    pub fn select(
        &mut self,
        ctx: &mut ControlContext,
        off: bool,
        brake: bool,
        no_command: bool,
        mode: u8,
        requires_vision: bool,
        construct: impl FnOnce() -> CommandedManeuver,
    ) {
        if off {
            return self.enter(ctx, Self::Off);
        }
        if let Self::BrakeToRest(b) = self {
            if b.at_rest(&ctx.params.brake) {
                self.enter(ctx, Self::Off);
            }
            return;
        }
        if no_command {
            if !matches!(self, Self::Off) {
                self.enter_brake_to_rest(ctx);
            }
            return;
        }
        if brake {
            if !matches!(self, Self::HoldBrake(_)) {
                let b = BrakeManeuver::new(&ctx.params.brake);
                self.enter(ctx, Self::HoldBrake(b));
            }
            return;
        }
        let vision_ok = !requires_vision || ctx.state_estimator.vision_active();
        match self {
            Self::Commanded(m, _) if *m == mode => {
                if !vision_ok || tracking::diverged(ctx) {
                    log_warn!("braking to rest: vision lost or tracking diverged");
                    self.enter_brake_to_rest(ctx);
                }
            }
            Self::Off if !vision_ok => {}
            _ if !vision_ok => self.enter_brake_to_rest(ctx),
            _ => self.enter(ctx, Self::Commanded(mode, construct())),
        }
    }

    /// Brake to rest from any state (e.g. after a maneuver error), then `Off`.
    pub fn enter_brake_to_rest(&mut self, ctx: &mut ControlContext) {
        let b = BrakeManeuver::new(&ctx.params.brake);
        self.enter(ctx, Self::BrakeToRest(b));
    }

    fn enter(&mut self, ctx: &mut ControlContext, next: Self) {
        if !matches!(next, Self::Commanded(..)) {
            ctx.reset_trajectory();
            ctx.reset_output();
        }
        *self = next;
    }

    /// Run the active maneuver. The commanded maneuver is run by `commanded`, which
    /// passes it its command.
    pub fn update(
        &mut self,
        ctx: &mut ControlContext,
        commanded: impl FnOnce(
            &mut CommandedManeuver,
            &mut ControlContext,
        ) -> Result<WheelOutput, ControlsError>,
    ) -> Result<WheelOutput, ControlsError> {
        match self {
            Self::Off => Ok((MotorMode::Off, Vector4f::zeros(), Vector4f::zeros())),
            Self::HoldBrake(b) | Self::BrakeToRest(b) => Ok(b.update(ctx)),
            Self::Commanded(_, m) => commanded(m, ctx),
        }
    }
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

/// Identity of a maneuver command for replan detection (`tracking::track`):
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

#[cfg(test)]
mod tests {
    use super::*;

    const MODE: u8 = 11;

    fn velocity() -> CommandedManeuver {
        CommandedManeuver::GlobalVelocity(GlobalVelocityManeuver::new())
    }

    /// One tick: select, then run the stop states (the commanded maneuver is not run).
    fn tick(
        active: &mut ActiveManeuver,
        ctx: &mut ControlContext,
        (off, brake, no_command, requires_vision): (bool, bool, bool, bool),
    ) -> WheelOutput {
        active.select(ctx, off, brake, no_command, MODE, requires_vision, velocity);
        active
            .update(ctx, |_, _| {
                Ok((
                    MotorMode::VelocityCurrent,
                    Vector4f::zeros(),
                    Vector4f::zeros(),
                ))
            })
            .unwrap()
    }

    const RUN: (bool, bool, bool, bool) = (false, false, false, false);
    const NO_COMMAND: (bool, bool, bool, bool) = (false, false, true, false);

    #[test]
    fn starts_off_and_stays_off_without_commands() {
        let mut ctx = ControlContext::new(0.001);
        let mut active = ActiveManeuver::default();
        let (mode, _, _) = tick(&mut active, &mut ctx, NO_COMMAND);
        assert_eq!(mode, MotorMode::Off);
        assert!(matches!(active, ActiveManeuver::Off));
    }

    #[test]
    fn vision_required_maneuver_waits_in_off() {
        let mut ctx = ControlContext::new(0.001);
        let mut active = ActiveManeuver::default();
        tick(&mut active, &mut ctx, (false, false, false, true));
        assert!(matches!(active, ActiveManeuver::Off));
        tick(&mut active, &mut ctx, RUN);
        assert!(matches!(active, ActiveManeuver::Commanded(MODE, _)));
    }

    #[test]
    fn timeout_while_moving_brakes_to_rest_then_off() {
        let mut ctx = ControlContext::new(0.001);
        let mut active = ActiveManeuver::default();
        tick(&mut active, &mut ctx, RUN);
        ctx.estimate.wheel_vel = Vector4f::from_element(200.0);
        let (mode, vel, current) = tick(&mut active, &mut ctx, NO_COMMAND);
        assert!(matches!(active, ActiveManeuver::BrakeToRest(_)));
        assert_eq!(mode, MotorMode::VelocityCurrent);
        assert_eq!(vel, Vector4f::zeros());
        assert!(current.iter().all(|c| *c < 0.0));
        // Commands back mid-brake: the brake finishes first.
        tick(&mut active, &mut ctx, RUN);
        assert!(matches!(active, ActiveManeuver::BrakeToRest(_)));
        ctx.estimate.wheel_vel = Vector4f::zeros();
        tick(&mut active, &mut ctx, NO_COMMAND);
        tick(&mut active, &mut ctx, NO_COMMAND);
        assert!(matches!(active, ActiveManeuver::Off));
    }

    #[test]
    fn hold_brake_until_released_then_off_overrides() {
        let mut ctx = ControlContext::new(0.001);
        let mut active = ActiveManeuver::default();
        tick(&mut active, &mut ctx, (false, true, false, false));
        assert!(matches!(active, ActiveManeuver::HoldBrake(_)));
        tick(&mut active, &mut ctx, RUN);
        assert!(matches!(active, ActiveManeuver::Commanded(MODE, _)));
        tick(&mut active, &mut ctx, (true, false, false, false));
        assert!(matches!(active, ActiveManeuver::Off));
    }
}
