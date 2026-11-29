# controls

This repository holds shared code and analysis tools for the A-Team motion control stack.

The shared code is written primarily in Rust with C interface bindings.

## Contents

* **ateam-controls** — Primary Rust crate for control algorithms
* **ateam-controls-c** — C-compatible library and headers
* **analysis** — Robot calibration routines and ROS motion test scripts
* **cpp_tests** — Tests for the C-compatible bindings

## Body controller

`ateam_controls::body_control::BodyController` is the complete robot motion
controller run by the control-board firmware: buffered-EKF state estimation,
maneuvers (position, velocity, acceleration, pivot, line), trajectory tracking
feedback, the feed-forward output stage (friction, efficiency, current budget,
slip compensation), wheel thermal derating, and supervision (vision hold,
divergence recovery, active brake). It is hardware independent, so the same
code runs on a host for simulation and tests.

Each control period (1 ms), call `tick(&BodyCommand, &SensorInput)` with the
command and the sensor readings, and apply the returned `WheelOutput`:

* `WheelMode::Drive`: wheel velocity setpoints plus current feed-forward.
* `WheelMode::Brake`: current only, with the wheel velocity loop off.
* `WheelMode::Off`: motors off.

The robot clock (`SensorInput::t_us`) must advance by the period every tick.
Vision samples carry their capture time on the vision host's clock.

Parameters (`ControllerParams`, `RobotPhysicalParams`, EKF noise) have
validating setters. See `ateam-controls/tests/body_controller_sim.rs` for a
closed-loop host simulation. C and C++ users get the same API through
`ateam_controls_body_controller_*` in `ateam_controls.h`.

The firmware only converts radio packets to `BodyCommand`, fills `SensorInput`,
drives the motors and packs telemetry (`control-board/src/motion`).

## Dependencies

### For Rust users
* [nix](https://nixos.org/)

### For C++ users
* [Rust](https://rust-lang.org/)
  * `curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh`
* [CMake](https://cmake.org/)
  * `apt install cmake`

### For Python / analysis users
* [uv](https://docs.astral.sh/uv/)
  * `curl -LsSf https://astral.sh/uv/install.sh | sh`

## Building and Testing

### Rust

```bash
nix develop
cargo build --workspace
cargo test --workspace
```

### C++

```bash
cmake -B build .
cmake --build build
cd build
ctest
```

### Python

```bash
uv sync
source .venv/bin/activate
```

## Analysis

Telemetry is viewed in Foxglove. The scripts in `analysis/` drive the robot and
record telemetry for calibration and testing. They need a sourced ROS2 workspace
and are run from the `controls` directory (logs go to `analysis/data/`).

- `calibration/` — per-setup and per-robot calibration routines (vision latency,
  vision noise, output efficiency and friction, wheel slip). See
  [`analysis/calibration/README.md`](analysis/calibration/README.md).
- `ros_scripts/small_move_test.py` — short position moves with a fast safety
  monitor (tether box, speed, telemetry/vision loss). The other tests build on it.
- `ros_scripts/vel_test.py`, `theta_ramp_test.py`, `maneuver_test.py`,
  `joy_pos_test.py`, `replan_test.py` — velocity, angular-ramp, pivot/line,
  joystick position-mode and replanning tests.
- `ros_scripts/telem_record.py` — record extended telemetry to an `.npz`.
- `hf_capture_decode.py` — decode the 1 kHz control-loop capture from an RTT log
  (control board built with `--features hf-capture`).
