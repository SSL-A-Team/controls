//! The controller with its command handling: timeout, reset, and braking on errors.

use super::context::ControlContext;
use super::{ImuSample, MotorMode, WheelSetpoints, control_update};
use crate::maneuver::{ActiveManeuver, BrakeCause, Request};
use crate::state_estimation::VisionSample;
use crate::{ControlsError, Vector4f};

/// A command, in effect until the next one arrives or it times out.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ControlCommand {
    pub request: Request,
    /// Reset the controller every tick until the next command, even after a timeout.
    pub reset: bool,
    /// Apply the SSL stop state linear speed limit.
    pub stop_state: bool,
    /// Close the wheel velocity loop. Without it the wheels are driven by current only.
    pub wheel_vel_enabled: bool,
}

/// The controller, the active maneuver and the last command with its age.
pub struct BodyController {
    pub ctx: ControlContext,
    pub maneuver: ActiveManeuver,
    last_command: Option<ControlCommand>,
    ticks_since_command: u32,
    commanded: bool,
    waiting_for_vision: bool,
}

impl BodyController {
    pub fn new(dt_s: f32) -> Self {
        Self {
            ctx: ControlContext::new(dt_s),
            maneuver: ActiveManeuver::Off,
            last_command: None,
            ticks_since_command: 0,
            commanded: false,
            waiting_for_vision: false,
        }
    }

    /// Store a command that arrived this tick.
    pub fn receive(&mut self, command: ControlCommand) {
        self.last_command = Some(command);
        self.ticks_since_command = 0;
    }

    /// Forget the last command, as if it had timed out.
    pub fn clear_command(&mut self) {
        self.last_command = None;
    }

    /// Reset the estimator, trajectory, outputs and maneuver. Parameters and the last
    /// command are kept.
    pub fn reset(&mut self) {
        self.ctx.reset();
        self.maneuver = ActiveManeuver::Off;
    }

    /// The last tick ran on a command (one was received and had not timed out).
    pub fn commanded(&self) -> bool {
        self.commanded
    }

    /// The last tick kept the motors off because the commanded maneuver requires vision
    /// and there is none.
    pub fn waiting_for_vision(&self) -> bool {
        self.waiting_for_vision
    }

    /// Run one control tick. `external_stop` turns the motors off regardless of the
    /// command. An error is returned along with setpoints that brake to rest.
    pub fn tick(
        &mut self,
        external_stop: bool,
        t_us: u64,
        vision: Option<VisionSample>,
        wheel_vel: Vector4f,
        imu: ImuSample,
    ) -> (WheelSetpoints, Option<ControlsError>) {
        if self.last_command.is_some_and(|c| c.reset) {
            self.reset();
        }
        let timeout_ticks = (self.ctx.params.maneuver.command_timeout_s / self.ctx.dt) as u32;
        let command = self
            .last_command
            .filter(|_| self.ticks_since_command < timeout_ticks);
        self.commanded = command.is_some();
        self.ticks_since_command = self.ticks_since_command.saturating_add(1);

        let request = if external_stop {
            Some(Request::Off)
        } else {
            command.map(|c| c.request)
        };
        let Self {
            ctx,
            maneuver,
            waiting_for_vision,
            ..
        } = self;
        ctx.hard_limits.linear_speed = command
            .filter(|c| c.stop_state)
            .map(|_| ctx.params.tracking.stop_state_linear_speed_limit);

        let mut error = None;
        let result = control_update(ctx, t_us, vision, wheel_vel, imu, |ctx| {
            maneuver.select(ctx, request.as_ref());
            maneuver.update(ctx).or_else(|e| {
                error = Some(e);
                Ok(brake_to_rest(ctx, maneuver))
            })
        });
        let mut setpoints = result.unwrap_or_else(|e| {
            error = Some(e);
            brake_to_rest(ctx, maneuver)
        });
        if setpoints.mode == MotorMode::VelocityCurrent
            && command.is_some_and(|c| !c.wheel_vel_enabled)
        {
            setpoints.mode = MotorMode::Current;
        }
        ctx.output.setpoints = setpoints;
        *waiting_for_vision = matches!(maneuver, ActiveManeuver::Off)
            && matches!(request, Some(Request::Run(c)) if c.requires_vision())
            && !ctx.state_estimator.vision_active();
        (setpoints, error)
    }
}

fn brake_to_rest(ctx: &mut ControlContext, maneuver: &mut ActiveManeuver) -> WheelSetpoints {
    maneuver.enter_brake_to_rest(ctx, BrakeCause::Error);
    maneuver.update(ctx).unwrap_or(WheelSetpoints::OFF)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Vector3f;
    use crate::maneuver::{Command, HeadingTarget};
    use crate::trajectory::pivot::PivotParams;
    use crate::trajectory::velocity::VelocityFrame;

    const DT: f32 = 0.001;

    fn velocity(max_accel_linear: f32) -> ControlCommand {
        ControlCommand {
            request: Request::Run(Command::Velocity {
                frame: VelocityFrame::Local,
                velocity: Vector3f::new(2.0, 0.0, 0.0),
                max_accel_linear,
                max_accel_angular: 10.0,
            }),
            reset: false,
            stop_state: false,
            wheel_vel_enabled: true,
        }
    }

    struct Runner {
        c: BodyController,
        t_us: u64,
        wheel_vel: Vector4f,
    }

    impl Runner {
        fn new() -> Self {
            Self {
                c: BodyController::new(DT),
                t_us: 0,
                wheel_vel: Vector4f::zeros(),
            }
        }

        fn tick(&mut self, external_stop: bool) -> (WheelSetpoints, Option<ControlsError>) {
            self.t_us += 1000;
            self.c.tick(
                external_stop,
                self.t_us,
                None,
                self.wheel_vel,
                ImuSample::default(),
            )
        }
    }

    #[test]
    fn command_runs_until_the_timeout_then_brakes_to_rest() {
        let mut r = Runner::new();
        assert_eq!(r.tick(false).0, WheelSetpoints::OFF);
        assert!(!r.c.commanded());

        assert!(r.c.ctx.set_command_timeout(0.1));
        let timeout_ticks = (r.c.ctx.command_timeout() / DT) as u32;
        for _ in 0..2 {
            r.c.receive(velocity(2.0));
            for _ in 0..timeout_ticks {
                r.tick(false);
                assert!(r.c.commanded());
                assert!(matches!(r.c.maneuver, ActiveManeuver::Commanded { .. }));
            }
        }
        r.wheel_vel = Vector4f::repeat(200.0);
        let (out, err) = r.tick(false);
        assert!(!r.c.commanded());
        assert!(err.is_none());
        assert!(matches!(r.c.maneuver, ActiveManeuver::BrakeToRest { .. }));
        assert!(out.current.x < 0.0);
    }

    #[test]
    fn clearing_the_command_brakes_to_rest() {
        let mut r = Runner::new();
        r.c.receive(velocity(2.0));
        r.tick(false);
        r.c.clear_command();
        r.tick(false);
        assert!(!r.c.commanded());
        assert!(matches!(r.c.maneuver, ActiveManeuver::BrakeToRest { .. }));
    }

    #[test]
    fn reset_is_held_until_the_next_command() {
        let mut r = Runner::new();
        r.c.receive(ControlCommand {
            reset: true,
            ..velocity(2.0)
        });
        let timeout_ticks = (r.c.ctx.command_timeout() / DT) as u32;
        for _ in 0..timeout_ticks + 10 {
            r.tick(true);
            assert!(matches!(r.c.maneuver, ActiveManeuver::Off));
        }
        // Past the timeout the maneuver is still cleared rather than braked to rest.
        r.c.maneuver
            .enter_brake_to_rest(&mut r.c.ctx, BrakeCause::NoCommand);
        r.tick(false);
        assert!(matches!(r.c.maneuver, ActiveManeuver::Off));

        r.c.receive(velocity(2.0));
        r.tick(false);
        assert!(matches!(r.c.maneuver, ActiveManeuver::Commanded { .. }));
    }

    #[test]
    fn external_stop_overrides_the_command() {
        let mut r = Runner::new();
        r.c.receive(velocity(2.0));
        r.tick(false);
        assert_eq!(r.tick(true).0, WheelSetpoints::OFF);
        assert!(matches!(r.c.maneuver, ActiveManeuver::Off));
    }

    #[test]
    fn waits_for_vision_only_when_the_command_requires_it() {
        let position = ControlCommand {
            request: Request::Run(Command::Position {
                target: Vector3f::new(0.5, 0.0, 0.0),
                limits: Default::default(),
            }),
            ..velocity(2.0)
        };
        let mut r = Runner::new();
        r.tick(false);
        assert!(!r.c.waiting_for_vision());
        r.c.receive(position);
        assert_eq!(r.tick(false).0, WheelSetpoints::OFF);
        assert!(r.c.waiting_for_vision());
        // stopped for another reason
        r.tick(true);
        assert!(!r.c.waiting_for_vision());
        r.c.receive(velocity(2.0));
        r.tick(false);
        assert!(!r.c.waiting_for_vision());
    }

    #[test]
    fn stop_state_limits_the_speed_while_the_command_is_live() {
        let mut r = Runner::new();
        let limit = r.c.ctx.params.tracking.stop_state_linear_speed_limit;
        r.c.receive(ControlCommand {
            stop_state: true,
            ..velocity(2.0)
        });
        r.tick(false);
        assert_eq!(r.c.ctx.hard_limits.linear_speed, Some(limit));
        r.c.receive(velocity(2.0));
        r.tick(false);
        assert_eq!(r.c.ctx.hard_limits.linear_speed, None);
        r.c.receive(ControlCommand {
            stop_state: true,
            ..velocity(2.0)
        });
        r.tick(false);
        r.c.clear_command();
        r.tick(false);
        assert_eq!(r.c.ctx.hard_limits.linear_speed, None);
    }

    #[test]
    fn wheel_velocity_loop_can_be_disabled() {
        let mut r = Runner::new();
        for (wheel_vel_enabled, mode) in [
            (true, MotorMode::VelocityCurrent),
            (false, MotorMode::Current),
        ] {
            for request in [velocity(2.0).request, Request::Brake] {
                r.c.receive(ControlCommand {
                    request,
                    wheel_vel_enabled,
                    ..velocity(2.0)
                });
                assert_eq!(r.tick(false).0.mode, mode);
                assert_eq!(r.c.ctx.output.setpoints.mode, mode);
            }
        }
    }

    #[test]
    fn maneuver_error_brakes_to_rest() {
        let mut r = Runner::new();
        r.wheel_vel = Vector4f::repeat(200.0);
        r.c.receive(ControlCommand {
            request: Request::Run(Command::Pivot {
                heading: HeadingTarget::Heading(1.0),
                params: PivotParams {
                    orbit_radius: -1.0,
                    ..Default::default()
                },
            }),
            ..velocity(2.0)
        });
        let (out, err) = r.tick(false);
        assert!(err.is_some());
        assert!(matches!(
            r.c.maneuver,
            ActiveManeuver::BrakeToRest {
                cause: BrakeCause::Error,
                ..
            }
        ));
        assert!(out.current.x < 0.0);
        assert_eq!(r.c.ctx.output.setpoints, out);
    }
}
