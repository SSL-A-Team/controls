# Robot 2 motion capture, 15-16 Dec 2026: how to read this data

This folder holds everything recorded for the TDP paper (controller architecture and performance) and the
robot simulator. Robot 2 drove on the small square vision patch (1.375 x 1.12 m, centered at the field origin,
from ROS `/field`), radio only. Start here, then:

* `MANIFEST.md` / `manifest.json`: every recording, with its purpose, the exact driver command, bag, QA file,
  duration, rates and check results.
* `CAPTURE_PLAN.md`: the test plan and a results table per recording (the quick-look findings).
* `report/tonight_report.html`: a summary report with figures.
* `logs/capture_log.jsonl`: every kept, discarded and verified attempt, in order.

## Folder layout

| Path | Contents |
|---|---|
| `bags/<NN_experiment>/<name>_<YYYYMMDD_HHMMSS>/` | one ROS 2 bag per recording: zstd MCAP, `metadata.yaml`, `git.txt` (firmware/controls commit and full diff at recording time) |
| `bags/99_partial/` | partial bags stopped by the operator (not kept recordings) |
| `qa/<kind>/*.npz` | per-recording QA view written by the driver script (see below); `qa/position/` are repositioning moves, not data |
| `report/tonight_report.html` | quick-look summary report (self-contained, figures embedded) |
| `report/plots/*.png` | the figures, listed below |
| `params/params_*.json` | firmware and bridge parameters read over the radio at each session start/restart |
| `logs/capture_log.jsonl`, `logs/runs/*.log` | the attempt log, and driver / recorder console output per recording |
| `tools/bag_extract.py` | ROS-free bag to numpy extractor |
| `SHA256SUMS` | checksums: `sha256sum -c --quiet SHA256SUMS` |

Experiment groups under `bags/`: `01_rest_hold`, `02_star`, `03_straightaway` (forward, sideways,
diagonal), `04_rotate_translate`, `05_spin`, `06_sweep_position`, `07_sweep_velocity`, `08_sweep_heading`,
`09_latency`, `10_game`.

## Plots (`report/plots/`)

| File | Shows |
|---|---|
| `accel_limits_summary.png` | achieved/planned acceleration and peak heading deviation vs the planner accel cap, per direction (forward, sideways, diagonal, star); ratios are midpoints of the per-leg ranges |
| `bode_forward.png` | forward position-mode frequency response at the 3.0 m/s^2 cap (2 trials) |
| `bode_fwd_side_split.png` | forward and sideways response split into firmware planner vs controller+robot |
| `sweep_best_worst.png` | time-domain best and worst sweep points |
| `sweep_lowf_fwd.png` | low-frequency forward sweep |
| `sweep_live.png` | small-signal sweep at 2 Hz (0.5 s period, ~7 mm): target, firmware trajectory and robot estimate; the robot motion exceeds the drive, the noise-limited regime above ~1.4 Hz |

## Reading a bag without ROS

The bags embed their message definitions, so no ROS workspace is needed:

```bash
pip install mcap mcap-ros2-support numpy
python3 tools/bag_extract.py bags/01_rest_hold/hold_20261215_224156 -r 2 -o hold.npz   # flat arrays, ~1 s per bag
```

`tools/bag_extract.py` (also `controls/analysis/calibration/bag_extract.py`) writes
`ext__*` (extended telemetry), `cmd__*` (motion commands) and `basic__*` (battery) arrays, each group
with a `<group>__t_bag` host receive time. Use `--samples` to keep the 20 kHz motor current windows.
To decode other topics, iterate `mcap.reader.make_reader(f, decoder_factories=[mcap_ros2.decoder.DecoderFactory()])`
`.iter_decoded_messages(topics=[...])`.

With the A-Team ROS workspace sourced, `ros2 bag play` / `ros2 bag info` also work.

## Topics in each bag

| Topic | Rate | Contents |
|---|---|---|
| `/robot_feedback/extended/robot2` | 100 Hz (+1 frame per applied vision measurement) | the main data: estimator, planner, controller, per-motor telemetry (below) |
| `/robot_motion_commands/robot2` | ~100 Hz | host commands: mode, target pose or velocity, and the planner limits `limit_vel/acc_linear/angular` |
| `/robot_feedback/basic/robot2` | ~100 Hz | battery %, error flags |
| `/robot_feedback/connection/robot*` | | radio link status |
| `/vision_messages` | ~30 Hz per camera | raw SSL-Vision detections |
| `/blue_team/robot*`, `/yellow_team/robot*`, `/ball` | 100 Hz | host vision filter output (robot 2 is the track with visible = true) |
| `/referee_messages`, `/field` | | game controller and field geometry |
| `/rosout` | | node logs (includes the firmware's "control loop scheduling lagged" errors) |

## Extended telemetry: data dictionary

Units are SI unless the field name says otherwise (`_ma` = mA, `_mv` = mV, `_us` = microseconds, `_drads` =
0.1 rad/s). Vectors are [x, y, theta]. Field frame = global (vision) frame; body frame = robot frame,
x forward, y left. Wheels are always ordered front-left, back-left, back-right, front-right.

| Field (`body_control_telemetry.`) | Frame | Meaning |
|---|---|---|
| `timestamp_us_lo/hi` (top level) | robot clock | robot time of the control tick: `hi * 2^32 + lo` |
| `body_control_mode` | | 0 off, 1 estop/active brake, 10 global position, 11 global velocity |
| `imu_gyro_w` | body | yaw rate (rad/s) as used by the estimator |
| `imu_accel_xy` | body | accelerometer **after** bias correction (m/s^2, after the 40 Hz IMU LPF) |
| `imu_accel_bias_xy` | body | estimator's accel bias; **raw accel = `imu_accel_xy + imu_accel_bias_xy`** |
| `vision_pos`, `vision_update`, `vision_old`, `vision_insert_age_us` | field | vision measurement applied this tick, whether it was fresh or too old, and its age at insertion |
| `pos_ekf`, `vel_ekf` | field | Kalman filter state at the delayed (vision-buffered) horizon |
| `pos_est` | field | current pose estimate (predicted to now) |
| `vel_est` | **body** | current velocity estimate, rotated into the body frame |
| `traj_pos`, `traj_vel` | field | firmware planner setpoint this tick |
| `traj_accel` | **body** | commanded body acceleration (after rotation compensation) |
| `vel_u` | field | controller velocity output |
| `accel_u` | body | acceleration the (slope-limited) wheel torques produce |
| `wheel_ff_current_ma[4]` | wheels | feed-forward current sent per wheel, after the per-wheel clamp (6.65 A) |
| `ff_current_clamped`, `active_brake`, `motors_off` | | which output stage drove the wheels this tick |

Per motor (`front_left_motor.` etc.): `current_telemetry.current_setpoint_ma` (feed-forward + speed loop,
after motor limits; speed-loop share = setpoint - FF), `current_samples_ma[20]` (20 kHz window),
`velocity_telemetry.vel_setpoint_rads` / `wheel_vel_rads` (encoder), `hall_vel_est_drads`, `bus_voltage_mv`,
`motor_voltage_cmd_mv`, `torque_limited`, `master_error` and the other error/reset flags.

## Clocks and segmenting experiments

* Bag times (`log_time`, `t_bag`) are host **wall clock** at receive.
* QA npz `t_host` and every time in the QA metadata (move `t_start`/`t_end`, sweep `sine_t0`, game `targets`)
  are host **monotonic** clock. To put them on the bag's time axis, match rows by robot time: the QA `t_robot`
  column equals the bag's `timestamp_us * 1e-6`.
* Commands in the bag also mark every move: a change of `cmd__pose_*` or the limits is a new target.

QA npz files: `data` + `columns` (the `telem_record.py` column names, e.g. `x, y, th, vx_l, vy_l, traj_pos_x,
cur0..3, iff0..3, acc_bias_x`), `moves` (JSON per-move log) and `meta` (JSON run metadata: area, limits,
directions, segments, targets). Load with `controls/analysis/calibration/common.py` `load()` / `read_meta()`,
or plain `np.load(f, allow_pickle=True)` and `json.loads(str(d['meta']))`.

## Code and revisions

* Branch `dev/nick/perf` in `firmware` (with submodules `controls`, `software-communication`) and in
  `ateam_ws/src/software` (host radio bridge). Each bag's `git.txt` has the exact commits and diffs it was
  recorded with.
* Firmware branch base: `dev/nick/radio-yield`; controls base: `dev/will/fitting_metho_update`.
* Drivers and analysis: `controls/analysis/calibration/` (`run_capture.py` plan, `star_profile.py`,
  `straightaway.py`, `spin.py`, `capture.py` (hold, latency, sweeps), `game_drive.py`, `verify_bag.py`,
  `make_manifest.py`).

## Caveats

* `star2_amax25` and `star2_amax30` each contain two stars (the file-name date rolled over at midnight, so
  trial 1 re-ran inside the trial-2 recording). Split them using the move log in the QA npz.
* 15 to 25 "control loop scheduling lagged" errors per bag are real firmware timing on this branch.
* The host bridge sends commands on a 60 Hz tick and times out after 100 ms (then BCM_OFF). Recordings with a
  mid-drive timeout were discarded.
* Velocity mode (BCM_GLOBAL_VELOCITY) has no heading hold, so those sweeps ran at half the position-mode caps.
* Sideways 1.75 and 2.0 m/s^2 have one out-and-back each, and diagonal 2.5 is a single run (aggressive, deliberately).
