//! Motion maneuvers. The commanded maneuvers plan and track a trajectory; the active brake
//! drives the wheels directly. `ActiveManeuver` holds the running one and handles the
//! transitions between motors off, braking and the commanded maneuver.

pub mod acceleration;
pub mod brake;
pub mod line;
pub mod pivot;
pub mod position;
pub mod velocity;

use crate::controller::context::ControlContext;
use crate::controller::{WheelSetpoints, tracking};
use crate::trajectory::acceleration::AccelFrame;
use crate::trajectory::line::LinearParams;
use crate::trajectory::pivot::PivotParams;
use crate::trajectory::position::TrajectoryParams;
use crate::trajectory::velocity::VelocityFrame;
use crate::{ControlsError, Vector2f, Vector3f};
use acceleration::AccelerationManeuver;
use brake::BrakeManeuver;
use core::mem::discriminant;
use line::LineManeuver;
use pivot::PivotManeuver;
use position::PositionManeuver;
use velocity::VelocityManeuver;

/// Time without a command before the robot brakes to rest and turns its motors off (s).
pub const COMMAND_TIMEOUT_S: f32 = 0.5;

/// Maneuver selection parameters.
#[derive(Clone, Copy, Debug)]
pub struct ManeuverParams {
    /// Time without a command before the robot brakes to rest (s).
    pub command_timeout_s: f32,
}

impl Default for ManeuverParams {
    fn default() -> Self {
        Self {
            command_timeout_s: COMMAND_TIMEOUT_S,
        }
    }
}

/// The heading of a line or pivot maneuver: a fixed heading, or facing a field point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum HeadingTarget {
    /// Field heading (rad).
    Heading(f32),
    /// Field point (m) to face.
    FacePoint(Vector2f),
}

/// A commanded maneuver and its command. A command that differs from the previous
/// tick's replans the maneuver's trajectory (seeded from the current trajectory).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Command {
    /// Move to a field pose [x, y, theta] (m, rad) within `limits`.
    Position {
        target: Vector3f,
        limits: TrajectoryParams,
    },
    /// Ramp to a velocity [x, y, w] (m/s, rad/s) in `frame` at the acceleration limits
    /// (m/s^2, rad/s^2).
    Velocity {
        frame: VelocityFrame,
        velocity: Vector3f,
        max_accel_linear: f32,
        max_accel_angular: f32,
    },
    /// Integrate an acceleration [x, y, w] (m/s^2, rad/s^2) in `frame`, tracked closed
    /// loop or driven open loop.
    Acceleration {
        frame: AccelFrame,
        closed_loop: bool,
        accel: Vector3f,
    },
    /// Move along the line through `start` (m) in direction `dir` at `line_velocity`
    /// (m/s).
    Line {
        start: Vector2f,
        dir: Vector2f,
        line_velocity: f32,
        heading: HeadingTarget,
        limits: LinearParams,
    },
    /// Pivot around a point in front of the robot to a heading.
    Pivot {
        heading: HeadingTarget,
        params: PivotParams,
    },
}

impl Command {
    /// The maneuver only runs with active vision: it is not started without vision, and
    /// the robot brakes to rest when vision is lost while it runs.
    pub fn requires_vision(&self) -> bool {
        matches!(self, Self::Position { .. } | Self::Line { .. })
    }
}

/// What the robot should do this tick.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Request {
    /// Motors off (commanded, or a hardware stop).
    Off,
    /// Brake while requested (emergency stop, SSL halt).
    Brake,
    /// Run the commanded maneuver.
    Run(Command),
}

/// A running commanded maneuver.
pub enum CommandedManeuver {
    Position(PositionManeuver),
    Velocity(VelocityManeuver),
    Acceleration(AccelerationManeuver),
    Line(LineManeuver),
    Pivot(PivotManeuver),
}

impl CommandedManeuver {
    fn new(command: &Command) -> Self {
        match command {
            Command::Position { .. } => Self::Position(PositionManeuver::new()),
            Command::Velocity { .. } => Self::Velocity(VelocityManeuver::new()),
            Command::Acceleration { .. } => Self::Acceleration(AccelerationManeuver::new()),
            Command::Line { .. } => Self::Line(LineManeuver::new()),
            Command::Pivot { .. } => Self::Pivot(PivotManeuver::new()),
        }
    }

    fn update(
        &mut self,
        ctx: &mut ControlContext,
        replan: bool,
        command: &Command,
    ) -> Result<WheelSetpoints, ControlsError> {
        match (self, *command) {
            (Self::Position(m), Command::Position { target, limits }) => {
                m.update(ctx, replan, target, limits)
            }
            (
                Self::Velocity(m),
                Command::Velocity {
                    frame,
                    velocity,
                    max_accel_linear,
                    max_accel_angular,
                },
            ) => m.update(
                ctx,
                replan,
                frame,
                velocity,
                max_accel_linear,
                max_accel_angular,
            ),
            (
                Self::Acceleration(m),
                Command::Acceleration {
                    frame,
                    closed_loop,
                    accel,
                },
            ) => m.update(ctx, replan, frame, closed_loop, accel),
            (
                Self::Line(m),
                Command::Line {
                    start,
                    dir,
                    line_velocity,
                    heading,
                    limits,
                },
            ) => m.update(ctx, replan, start, dir, line_velocity, heading, limits),
            (Self::Pivot(m), Command::Pivot { heading, params }) => {
                m.update(ctx, replan, heading, params)
            }
            // `ActiveManeuver` constructs the maneuver for its command.
            _ => Err(ControlsError::InvalidInput),
        }
    }
}

/// Why the robot brakes to rest.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BrakeCause {
    /// No command was received or it timed out.
    NoCommand,
    /// The commanded maneuver requires vision and it was lost.
    VisionLost,
    /// The robot got too far from the trajectory.
    TrackingDiverged,
    /// The controller or the maneuver returned an error.
    Error,
}

/// The running maneuver. Starts in `Off`, the state before any command.
#[derive(Default)]
pub enum ActiveManeuver {
    /// Motors off.
    #[default]
    Off,
    /// Brake while requested (emergency stop, halt).
    HoldBrake(BrakeManeuver),
    /// Brake until the wheels are at rest, then `Off`.
    BrakeToRest {
        brake: BrakeManeuver,
        cause: BrakeCause,
    },
    /// A commanded maneuver with its command and whether the command changed this tick.
    Commanded {
        command: Command,
        replan: bool,
        maneuver: CommandedManeuver,
    },
}

impl ActiveManeuver {
    /// Pick this tick's maneuver from `request` (`None`: no command). Run once per tick, after the state
    /// estimate and before `update`. The first rule that applies:
    ///
    /// 1. `Off`: motors off.
    /// 2. Braking to rest: continue until the wheels are at rest, then `Off`.
    /// 3. No command: `Off` stays `Off`, anything else brakes to rest.
    /// 4. `Brake`: `HoldBrake`.
    /// 5. `Run`: the commanded maneuver, which starts only when its vision requirement is
    ///    met. Losing required vision or diverging from the trajectory brakes to rest.
    pub fn select(&mut self, ctx: &mut ControlContext, request: Option<&Request>) {
        let command = match request {
            Some(Request::Off) => return self.enter(ctx, Self::Off),
            _ if matches!(self, Self::BrakeToRest { .. }) => {
                if let Self::BrakeToRest { brake, .. } = self
                    && brake.at_rest(&ctx.params.brake)
                {
                    self.enter(ctx, Self::Off);
                }
                return;
            }
            None => {
                if !matches!(self, Self::Off) {
                    self.enter_brake_to_rest(ctx, BrakeCause::NoCommand);
                }
                return;
            }
            Some(Request::Brake) => {
                if !matches!(self, Self::HoldBrake(_)) {
                    let b = BrakeManeuver::new(&ctx.params.brake);
                    self.enter(ctx, Self::HoldBrake(b));
                }
                return;
            }
            Some(Request::Run(command)) => *command,
        };
        let vision_ok = !command.requires_vision() || ctx.state_estimator.vision_active();
        match self {
            Self::Commanded {
                command: last,
                replan,
                ..
            } if discriminant(last) == discriminant(&command) => {
                if !vision_ok {
                    log_warn!("vision lost - braking to rest");
                    self.enter_brake_to_rest(ctx, BrakeCause::VisionLost);
                } else if tracking::diverged(ctx) {
                    log_warn!("tracking diverged - braking to rest");
                    self.enter_brake_to_rest(ctx, BrakeCause::TrackingDiverged);
                } else {
                    *replan = *last != command;
                    *last = command;
                }
            }
            Self::Off if !vision_ok => {}
            _ if !vision_ok => self.enter_brake_to_rest(ctx, BrakeCause::VisionLost),
            _ => self.enter(
                ctx,
                Self::Commanded {
                    command,
                    replan: true,
                    maneuver: CommandedManeuver::new(&command),
                },
            ),
        }
    }

    /// Brake to rest from any state (e.g. after a maneuver error), then `Off`.
    pub fn enter_brake_to_rest(&mut self, ctx: &mut ControlContext, cause: BrakeCause) {
        let brake = BrakeManeuver::new(&ctx.params.brake);
        self.enter(ctx, Self::BrakeToRest { brake, cause });
    }

    fn enter(&mut self, ctx: &mut ControlContext, next: Self) {
        if !matches!(next, Self::Commanded { .. }) {
            ctx.reset_trajectory();
            ctx.reset_output();
        }
        *self = next;
    }

    /// Run the active maneuver.
    pub fn update(&mut self, ctx: &mut ControlContext) -> Result<WheelSetpoints, ControlsError> {
        match self {
            Self::Off => Ok(WheelSetpoints::OFF),
            Self::HoldBrake(brake) | Self::BrakeToRest { brake, .. } => Ok(brake.update(ctx)),
            Self::Commanded {
                command,
                replan,
                maneuver,
            } => maneuver.update(ctx, *replan, command),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Vector4f;
    use crate::controller::MotorMode;

    fn velocity(x: f32) -> Request {
        Request::Run(Command::Velocity {
            frame: VelocityFrame::Global,
            velocity: Vector3f::new(x, 0.0, 0.0),
            max_accel_linear: 1.0,
            max_accel_angular: 1.0,
        })
    }

    fn position() -> Request {
        Request::Run(Command::Position {
            target: Vector3f::new(1.0, 0.0, 0.0),
            limits: TrajectoryParams::default(),
        })
    }

    fn tick(
        active: &mut ActiveManeuver,
        ctx: &mut ControlContext,
        r: impl Into<Option<Request>>,
    ) -> WheelSetpoints {
        active.select(ctx, r.into().as_ref());
        active.update(ctx).unwrap()
    }

    fn replan(active: &ActiveManeuver) -> bool {
        matches!(active, ActiveManeuver::Commanded { replan: true, .. })
    }

    #[test]
    fn starts_off_and_stays_off_without_commands() {
        let mut ctx = ControlContext::new(0.001);
        let mut active = ActiveManeuver::default();
        let out = tick(&mut active, &mut ctx, None);
        assert_eq!(out.mode, MotorMode::Off);
        assert!(matches!(active, ActiveManeuver::Off));
    }

    #[test]
    fn vision_required_maneuver_waits_in_off() {
        let mut ctx = ControlContext::new(0.001);
        let mut active = ActiveManeuver::default();
        tick(&mut active, &mut ctx, position());
        assert!(matches!(active, ActiveManeuver::Off));
        tick(&mut active, &mut ctx, velocity(0.5));
        assert!(matches!(active, ActiveManeuver::Commanded { .. }));
    }

    #[test]
    fn replans_only_when_the_command_changes() {
        let mut ctx = ControlContext::new(0.001);
        let mut active = ActiveManeuver::default();
        tick(&mut active, &mut ctx, velocity(0.5));
        assert!(replan(&active));
        tick(&mut active, &mut ctx, velocity(0.5));
        assert!(!replan(&active));
        tick(&mut active, &mut ctx, velocity(0.6));
        assert!(replan(&active));
    }

    #[test]
    fn timeout_while_moving_brakes_to_rest_then_off() {
        let mut ctx = ControlContext::new(0.001);
        let mut active = ActiveManeuver::default();
        tick(&mut active, &mut ctx, velocity(0.5));
        ctx.estimate.wheel_vel = Vector4f::from_element(200.0);
        let out = tick(&mut active, &mut ctx, None);
        assert!(matches!(active, ActiveManeuver::BrakeToRest { .. }));
        assert_eq!(out.mode, MotorMode::VelocityCurrent);
        assert_eq!(out.vel, Vector4f::zeros());
        assert!(out.current.iter().all(|c| *c < 0.0));
        // Commands back mid-brake: the brake finishes first.
        tick(&mut active, &mut ctx, velocity(0.5));
        assert!(matches!(active, ActiveManeuver::BrakeToRest { .. }));
        // The wheels dip when the brake starts, then roll again.
        for wheel_vel in [0.0, 8.0] {
            ctx.estimate.wheel_vel = Vector4f::from_element(wheel_vel);
            for _ in 0..10 {
                tick(&mut active, &mut ctx, None);
                assert!(matches!(active, ActiveManeuver::BrakeToRest { .. }));
            }
        }
        ctx.estimate.wheel_vel = Vector4f::zeros();
        for _ in 0..ctx.params.brake.rest_ticks {
            tick(&mut active, &mut ctx, None);
            assert!(matches!(active, ActiveManeuver::BrakeToRest { .. }));
        }
        tick(&mut active, &mut ctx, None);
        assert!(matches!(active, ActiveManeuver::Off));
    }

    fn brake_cause(active: &ActiveManeuver) -> Option<BrakeCause> {
        match active {
            ActiveManeuver::BrakeToRest { cause, .. } => Some(*cause),
            _ => None,
        }
    }

    #[test]
    fn braking_to_rest_reports_its_cause() {
        let mut ctx = ControlContext::new(0.001);

        let mut active = ActiveManeuver::default();
        tick(&mut active, &mut ctx, velocity(0.5));
        tick(&mut active, &mut ctx, None);
        assert_eq!(brake_cause(&active), Some(BrakeCause::NoCommand));

        let mut active = ActiveManeuver::default();
        tick(&mut active, &mut ctx, velocity(0.5));
        tick(&mut active, &mut ctx, position());
        assert_eq!(brake_cause(&active), Some(BrakeCause::VisionLost));

        let mut active = ActiveManeuver::default();
        tick(&mut active, &mut ctx, velocity(0.5));
        // as in the maneuvers that track a position
        ctx.tracking.open_loop = false;
        ctx.estimate.state.x = 10.0;
        tick(&mut active, &mut ctx, velocity(0.5));
        assert_eq!(brake_cause(&active), Some(BrakeCause::TrackingDiverged));
    }

    #[test]
    fn hold_brake_until_released_then_off_overrides() {
        let mut ctx = ControlContext::new(0.001);
        let mut active = ActiveManeuver::default();
        tick(&mut active, &mut ctx, Request::Brake);
        assert!(matches!(active, ActiveManeuver::HoldBrake(_)));
        tick(&mut active, &mut ctx, velocity(0.5));
        assert!(matches!(active, ActiveManeuver::Commanded { .. }));
        tick(&mut active, &mut ctx, Request::Off);
        assert!(matches!(active, ActiveManeuver::Off));
    }
}
