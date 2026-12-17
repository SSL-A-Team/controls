# Robot 2 motion characterisation: capture session report (15-16 Dec 2026)

This report records everything learned in the 15-16 Dec 2026 capture session, so the work can be picked up
without the original conversation. It covers the goal, what was built and recorded, every quantitative result,
the operational lessons, and how to regenerate the figures.

Related documents:
- `analysis/CAPTURE_PLAN.md`: the test plan and the per-recording results table.
- `analysis/CAPTURE_DATA_README.md`: the data dictionary; it is also `README.md` in the data folder.

## 1. Goal

One radio-only, untethered capture of robot 2 on the small square vision patch (1.375 x 1.12 m, centred at the
field origin, read from ROS `/field`). It served two purposes, and the data can't easily be re-recorded:

1. **TDP paper.** Characterise the controller architecture and its performance:
   - motor currents versus the motion they produce;
   - how much acceleration is achievable before trajectories degrade;
   - realistic bandwidth;
   - directional differences, with enough trials for statistically meaningful conclusions.
2. **Simulator.** Measure everything needed to make simulated motion match the real robot: achievable bandwidth,
   jitter at rest, latency, noise, and "truth-level" signals, so that the on-board computation (estimator bias
   correction, feed-forward currents) can be reconstructed offline.

## 2. Headline outcomes

| Quantity | Result |
|---|---|
| Clean forward/back acceleration | 3.0 m/s^2. Heading degrades from 3.5; everything degrades at 4.0 (accel ratio 0.74-0.89, braking 0.60-0.94, cross-track 178 mm) |
| Clean sideways acceleration | about 1.5 m/s^2. Heading error grows from the start (3.6 / 9.2 / 15.5 deg at 1.0 / 1.25 / 1.5); translation fails at 1.75-2.0 |
| Diagonal (45 deg) | clean at 1.5. At 2.0 the 225 deg legs lose heading (19-33 deg) while the 45 deg legs hold; degraded at 2.5 |
| Star, all 12 directions | clean through 2.0 (accel ratio 1.05-1.08); 0.94-0.98 at 2.5; 0.69-0.81 at 3.0 |
| Forward vs sideways | about 2:1 to 2.5:1 at matching heading error |
| Heading acceleration | clean through 100 rad/s^2 (peak 17.2 rad/s), with braking saturation starting at 100; 80 rad/s^2 is the safe operating cap; 120 degrades |
| Forward position-mode bandwidth (3.0 m/s^2 cap) | gain flat within +/-1 dB to 4 Hz; phase reaches -90 deg at about 2.5 Hz |
| Where the phase lag comes from | the firmware trajectory planner chasing a moving target (42 of 44 deg at 1 Hz); controller+robot adds <= 2 deg up to 1.6 Hz forward |
| Command to telemetry round trip | p50 36 ms, p95 61 ms, max 184 ms |
| Telemetry | 100.0 Hz, robot tick median 9 ms, no gaps > 30 ms |
| Rest noise | gyro sigma 1.6 mrad/s; vision sigma about 0.2 mm, 0.1 deg |
| Closed-loop hold jitter | x / y sigma 0.5 / 1.4 mm, heading sigma 0.1 deg |
| Game-style point-to-point at 1.5 m/s^2 | 13.5-16 mm rms tracking against the plan; arrivals within 3 mm median |

The planner's acceleration limit is isotropic (one value for every direction), so the robot's practical
all-direction limit is the sideways one, about 1.5 m/s^2. Forward-only motion can use 3.0.

## 3. Where everything is

**Data** (git-ignored, 1.3 GB). The working copy is `controls/analysis/data/capture_bags/s2_15DEC2026/`, backed up
to the MOSDART USB drive as `TDPBags_15DEC2026/`. Start with its `README.md`. Layout:

```
README.md  MANIFEST.md  manifest.json  CAPTURE_PLAN.md  SHA256SUMS
bags/01_rest_hold  02_star  03_straightaway  04_rotate_translate  05_spin  06_sweep_position
     07_sweep_velocity  08_sweep_heading  09_latency  10_game  99_partial      (one ROS 2 MCAP bag per recording)
qa/<kind>/*.npz        per-recording QA view written by the driver scripts (what the analysis code reads)
report/                tonight_report.html (quick-look report) and plots/*.png
params/                firmware and bridge parameter snapshots
logs/                  capture_log.jsonl (every kept/discarded attempt) and runs/*.log
tools/bag_extract.py   ROS-free bag to numpy extractor
```

- Totals: 59 kept recordings plus 2 partial bags. `MANIFEST.md` lists each one with its purpose, exact driver
  command, bag, QA file, duration, rates and verification note.
- The session 1 `.npz` data (`analysis/data/capture_15DEC2026/`) is superseded. The only thing unique in it is a
  single 4.5 m/s^2 star, which was left out of the backup on purpose.

**Code.** Branch `dev/nick/perf`, pushed in all four repos:

| Repo | Commits | What |
|---|---|---|
| `firmware` (base `dev/nick/radio-yield`) | `bf42968e` and controls bumps | control-board sets the new extended-telemetry fields |
| `firmware/controls` (base `dev/will/fitting_metho_update` `d7f9eba`, includes Will's unmerged work) | `90c4c4d` ... `c0ff082` | estimator `get_accel_bias()`; all capture/analysis tooling and docs |
| `firmware/software-communication` | `d7509d2` | packet fields (`body_control.h`); extended telemetry is now 572 B (limit 576) |
| `ateam_ws/src/software` (base `firmware-main`) | `3f5acd6b` | bumps the bridge's software-communication submodule to the same packet |

The packet change must stay identical in the firmware and `ateam_ws` copies of software-communication. If they
differ, the bridge rejects extended telemetry with "Incorrect data length".

## 4. Telemetry added for truth-level reconstruction

Extended telemetry (100 Hz, plus one frame per applied vision measurement) gained these fields:
- **`imu_accel_bias_xy[2]`**: the estimator's learned accelerometer bias. `imu_accel_xy` is bias-corrected, so
  **raw accel = `imu_accel_xy + imu_accel_bias_xy`**. Before this change the raw value couldn't be recovered.
- **`wheel_ff_current_ma[4]`**: the feed-forward current actually sent to each wheel, after the per-wheel clamp
  (6.65 A). The motor's `current_setpoint_ma` is feed-forward plus the wheel speed loop, so **speed-loop
  share = setpoint - FF**. This is the "ideal robot" current.
- **`active_brake`, `motors_off`, `ff_current_clamped`**: which output stage drove the wheels on each tick.

Frames (easy to get wrong):

| Frame | Fields |
|---|---|
| field | `pos_est`, `pos_ekf`/`vel_ekf`, `traj_pos`/`traj_vel`, `vel_u` |
| body | `vel_est`, `traj_accel`, `accel_u`, IMU |

Wheel order is always front-left, back-left, back-right, front-right. The full data dictionary, clocks and
alignment are in `CAPTURE_DATA_README.md`.

Not observable over the radio:
- the 1.6 kHz IMU stream before the 40 Hz accelerometer low-pass;
- the 1 kHz control loop between telemetry frames (the `hf-capture` feature needs a debug probe).

## 5. Tooling built (`analysis/calibration/` unless noted)

| Script | Role |
|---|---|
| `run_capture.py` | session driver: `plan()` holds every recording; one bag per recording; QA checks; keep/discard; `--only BLOCK`, `--gate`, `--min-battery N`; skips recordings already kept |
| `capture_bag.sh` | starts a zstd MCAP bag of every relevant topic, plus `git.txt` |
| `verify_bag.py` | post-run bag check: rate, gaps, arrival jitter, `motors_off`/brake/errors, battery |
| `supervise_capture.sh`, `supervise_ladder.py` | auto-verify each bag and release the gate; ladders stop when a level degrades |
| `star_profile.py` | 12-direction star at the area centre; `--fit-files` analyses stars and straightaways (accel/braking ratio, cross-track, heading, overshoot, saturation) |
| `straightaway.py` | longest legs (area diagonals, 1.35 m) in chosen robot-frame directions; `--dtheta-deg` turns during each leg |
| `spin.py` | +/-170 deg spins in place, angular accel ladder |
| `capture.py` | `hold`, `latency`, `sweep` (position or `--vel` velocity mode); `sweep_report()` fits ratio/lag per point, splits planner vs controller+robot, checks against vision |
| `game_drive.py` | game-style random point-to-point; `--analyze` tracking report |
| `make_manifest.py` | writes MANIFEST.md / manifest.json for a session folder |
| `bag_extract.py` | ROS-free bag to npz (`pip install mcap mcap-ros2-support numpy`) |
| `capture_plots.py` | regenerates this report's figures (section 9) |
| `ros_scripts/small_move_test.py` | the motion node every script uses: untethered `SafetyLimits` (`TDP_AREA`, `TDP_MAX_SPEED`, `TDP_MAX_GYRO`), settle at ends, gentle approach, velocity sine |
| `ros_scripts/telem_record.py` | telemetry-to-npz columns, including the truth fields |

**Running a session.** Bring up the stack:

```bash
ros2 launch ateam_bringup bringup_physical_core.launch.py ui_debug:=true use_multicast:=true gc_use_multicast:=true
```

Then run the driver:

```bash
python3 analysis/calibration/run_capture.py --session analysis/data/capture_bags/<session> --only <block> --gate
```

Release the gate with `touch <session>/go`, or end the session with `touch <session>/stop`.

## 6. Results in detail

### 6.1 Rest and hold
- **Rest, motors off, 120 s:**
  - telemetry 100.0 Hz, worst gap 18 ms;
  - arrival spread 4.7 ms (median minus p5) and 11 ms (p95 minus p5);
  - gyro sigma 1.6 mrad/s, corrected accel sigma about 0.008 m/s^2;
  - vision sigma about 0.2 mm and 0.1 deg, about 22-23 vision updates applied per second.
- **Active hold, 30 s:**
  - position sigma x / y 0.5 / 1.4 mm (peak-to-peak 2.5 / 5.3 mm); heading sigma 0.10 deg (peak-to-peak 0.5 deg);
  - velocity-estimate sigma 4 / 10 mm/s;
  - per-wheel FF current sigma 0.35-0.53 A; raw accel sigma 0.20 / 0.52 m/s^2.
  - The hold isn't electrically quiet: the controller keeps working against the 1-2 mm error.

### 6.2 Forward/back straightaways
Each level is one 4-move recording (8 legs, both diagonals, both senses) on 1.35 m legs.

| Cap (m/s^2) | Planned peak | Achieved peak (mean) | Accel ratio | Braking ratio | Cross-track | Heading dev. | Time at 6.65 A |
|---|---|---|---|---|---|---|---|
| 1.0 | 1.16 | 1.22 (1.17) | 1.00-1.05 | 0.92-0.98 | <=19 mm | <=0.6 deg | 0% |
| 1.5 | 1.42 | 1.48 (1.44) | 1.00-1.04 | 0.92-0.99 | <=22 mm | <=1.2 deg | 0% |
| 2.0 | 1.64 | 1.67 (1.62) | 1.01-1.05 | 0.95-0.99 | <=22 mm | <=2.3 deg | 0% |
| 2.5 | 1.84 | 1.85 (1.81) | 0.99-1.05 | 0.97-1.05 | <=30 mm | <=5.1 deg | 0% |
| 3.0 | 2.01 | 2.02 (1.96) | 0.96-1.09 | 0.97-1.09 | <=29 mm | <=6.7 deg | 3% |
| 3.5 | 2.18 | 2.16 (2.06) | 0.87-1.03 | 0.96-1.06 | <=49 mm | **<=15.6 deg** | 9% |
| 4.0 | 2.33 | **2.10 (2.00)** | **0.74-0.89** | **0.60-0.94** | **<=178 mm** | <=26.8 deg | 12% |

### 6.3 Sideways straightaways

| Cap (m/s^2) | Peak (plan) | Accel ratio | Braking ratio | Cross-track | Heading dev. | Time at 6.65 A |
|---|---|---|---|---|---|---|
| 1.0 (2 runs) | 1.06-1.19 (1.16) | 0.96-1.02 | 0.95-1.03 | <=32 mm | <=3.6 deg | 0% |
| 1.25 | | 0.99-1.03 | | | 9.2 deg | |
| 1.5 | 1.28-1.41 (1.42) | 0.95-1.00 | 0.99-1.03 | <=29 mm | **<=15.5 deg** | 1% |
| 1.75 (1 out-and-back) | | 0.86-0.88 | 0.96-1.08 | <=57 mm | <=23.5 deg | |
| 2.0 (1 out-and-back) | 1.23-1.48 (1.64) | **0.70-0.78** | **0.15-0.78** | **<=189 mm** | <=24.5 deg | 13% |

Sideways, heading hold is the first thing to go, well before current saturation is significant.

### 6.4 Current saturation (a wheel's total setpoint hitting the 6.65 A motor limit)

| Straightaway | Legs saturating | Share of accel phase | Share of braking phase | First hit | FF at its clamp |
|---|---|---|---|---|---|
| Fwd 1.0-2.0 | 0/8 | 0% | 0% | | 0% |
| Fwd 2.5 | 2/8 | 0.3% | 0.2% | 0.67-0.72 s, 1.6-1.8 m/s (end of accel), FL+FR | 0% |
| Fwd 3.0 | 7/8 | 10% | 0% | 0.12-0.49 s, 0.24-1.39 m/s | 0% |
| Fwd 3.5 | 8/8 | 28% | 1.4% | 0.09-0.28 s | 4% |
| Fwd 4.0 | 8/8 | 35% | 7.3% | 0.07-0.23 s | 14% |
| Side 1.0 | 0/8 | 0% | 0% | | 0% |
| Side 1.25 | 2/8 | 0.7% | 0.1% | 0.8 s, 0.9-1.1 m/s | 0% |
| Side 1.5 | 8/8 | 2.6% | 0.1% | 0.58-0.92 s | 0% |
| Side 1.75 | 2/2 | 7.6% | 0% | 0.34-0.54 s | 0% |
| Side 2.0 | 2/2 | 15% | 11% | 0.16-0.29 s | 0% |

- **Onset:** forward at 2.5, sideways at 1.25.
- **When:** almost entirely while accelerating. At the first saturating level it is brief, near peak speed. One
  level higher it moves earlier, to 0.1-0.3 s into the leg.
- **Cause:** the wheel **speed loop**, not the feed-forward. It adds a median 1.2-1.9 A (forward) and 2.0-3.2 A
  (sideways) on top of FF, which points to more slip or model error sideways.
- **What it explains:** the translation loss at the top levels. It doesn't explain the early sideways heading drift.

### 6.5 Diagonal (45 deg) straightaways and stars
- **Diagonal:** clean at 1.5. At 2.0 the 225 deg legs lose heading (19-33 deg) while the 45 deg legs hold.
  Degraded at 2.5 (accel ratio median 0.75).
- **Stars** (12 directions, 0.46 m spokes, peak about 1 m/s), 3 trials each:

  | Cap (m/s^2) | Accel ratio | Braking ratio | Heading dev. |
  |---|---|---|---|
  | 1.0-2.0 | 1.05-1.08 | 0.93-0.96 | |
  | 2.5 | 0.94-0.98 | | 2.6-3.0 deg |
  | 3.0 | 0.69-0.81 | | 6.8 deg |

  The worst spokes are sideways.
- **Session 1 single stars:**

  | Cap (m/s^2) | Accel ratio | Braking ratio | Cross-track | Heading dev. |
  |---|---|---|---|---|
  | 1.5 | 1.01 | 0.92 | 11 mm | 1.0 deg |
  | 3.0 | 0.82 | 0.72 | 21 mm | 5.8 deg |
  | 4.5 | 0.63 | 0.38 | 36 mm | 8.2 deg |

### 6.6 Spin (heading) ladder, +/-170 deg turns

| alpha (rad/s^2) | Saturated, accel | Saturated, braking | Max FF | Notes |
|---|---|---|---|---|
| 5-60 | 0% | 0% | 2.9-4.1 A | |
| 80 | 0% | 0% | 5.5 A | total setpoint peaks at 6.44 A, just under the limit |
| 100 | 0% | 7.7% | 6.05 A | clean ratio (min 1.00), overshoot doubles to 6.7 deg; peak 17.2 rad/s |
| 120 | 13% | 32% | 6.63 A | ratio min 0.86, braking 0.85-0.97, overshoot 15.6 deg |

Unlike translation, heading saturates first while **braking**, consistent with back-EMF and speed-loop demand at
the reversal. The bus held 21.9-22.6 V.

### 6.7 Bandwidth sweeps
**Sweep design.**
- The target is `home + p2p * 0.5 (1 - cos wt)`, at periods 4 to 0.35 s.
- Amplitude = 2 * cap / w^2, capped at 300 mm peak-to-peak.
- Each sweep runs at least 4 cycles and at least 8 s; the first cycle is dropped before fitting.
- Each point is a lock-in fit of ratio and lag. Every point is also checked against raw vision (the "vision
  residual").

**Small-signal series** (`sweep1_small`): one shared 0.75 m/s^2 target cap for 0 / 45 / 90 deg, with a
1.5 m/s^2 / 1.5 m/s planner.

| Freq (Hz) | Forward ratio / lag | 45 deg ratio / lag | Sideways ratio / lag | Vision residual |
|---|---|---|---|---|
| 0.25 | 1.00 / 8 deg | 1.01 / 8 deg | 1.01 / 8 deg | 3-5% |
| 0.5 | 1.00 / 16 deg | 0.99 / 18 deg | 0.99 / 14 deg | 5-8% |
| 0.67 | 1.01 / 19 deg | 1.02 / 17 deg | 0.99 / 18 deg | 8-18% |
| 1.0 | 1.10 / 22 deg | 1.17 / 20 deg | 0.97 / 20 deg | 20-36% |
| 1.43 | 1.53 / 20 deg | 1.16 / 29 deg | 1.52 / 17 deg | 38-49% |
| 2.0 | 2.00 / 38 deg | 1.81 / 40 deg | 2.21 / 45 deg | 69-106% |
| 2.86 | 2.51 / 85 deg | 2.85 / 84 deg | 2.48 / 90 deg | 92-164% |

- **Up to about 0.7 Hz:** linear and direction-independent, with a steady 80-90 ms delay.
- **Above about 1.4 Hz:** the 2-5 mm drive is smaller than the motion the controller produces while chasing,
  so these points are noise, not a linear response.
- **Amplitude needed:** at least about 75 mm peak-to-peak at 1 Hz.
- **Root cause:** a shared acceleration cap can't give clean high-frequency data for every direction.

**Large-signal and follow-up sweeps:**
- **Forward at 3.0 m/s^2** (`sweep{1,2}_fwd30`, heading planner 80 rad/s^2, plus `sweep1_dense` at
  1.6-4.0 Hz with 20 s each):
  - gain flat within +/-1 dB to 4 Hz; -90 deg at about 2.5 Hz;
  - trials repeat within about 0.07 in ratio and about 9 deg;
  - planner (target to trajectory) vs controller+robot (trajectory to pose): the planner accounts for 42 of 44
    deg at 1 Hz; controller+robot lag is <= 2 deg to 1.6 Hz and 37 deg at 4 Hz;
  - points at 2.5 Hz and above are noise-limited (vision residual 84-249%).
- **Sideways at 1.5 m/s^2** (`sweep1_side15`): controller+robot lags more (6-12 deg at 0.5-1 Hz) and peaks at
  +2.8 dB at 2 Hz, confirmed by vision.
- **1 Hz amplitude linearity** (`sweep1_lin1hz`, 19 / 38 / 76 / 152 mm):
  - amplitudes of 76 mm and up agree (ratio 0.90-0.92);
  - planner lag grows with amplitude (20 to 43 deg);
  - 19-38 mm are noise-dominated.
- **Low-frequency forward** (`sweep_lowf_fwd`): 0.25 Hz, 300 mm, ratio 0.994, lag 7.8 deg (87 ms).
- **Velocity mode** (`BCM_GLOBAL_VELOCITY`, planner bypassed, at half the position caps):
  - Forward has much less lag: 17 / 42 / 90 deg at 1 / 2 / 4 Hz, against 43 / 80 / 127 in position mode.
  - But gain overshoots, confirmed by vision: forward 1.04-1.20 at <= 1 Hz, rising to 1.45-1.73 at 2-4 Hz;
    sideways 1.18-1.52, rising to 2.3-3.0.
  - Heading drifts 2-10 deg peak-to-peak per sweep, because velocity mode has **no heading hold**. At
    3.0 m/s^2 / 2.5 Hz, yaw kicks grew into a 4.3 rad/s spin and tripped; that is why the velocity caps were
    halved.
- **Heading** (`sweep1_hdg80`, at the 80 rad/s^2 cap; 120 deg peak-to-peak up to 1.43 Hz, 15 deg at 4 Hz; XY held
  to 4-5 mm):
  - clean to 4 Hz (vision residual <= 17%, no saturation);
  - total ratio 0.92-1.00; lag 12 / 30 / 59 / 86 / 105 deg at 0.25 / 1 / 2 / 3 / 4 Hz, almost all planner;
  - controller+robot lag <= 5.5 deg, with mild peaking of 1.08-1.25 at 2.5-4 Hz.

### 6.8 Latency (`latency1`)
- Method: the robot holds while a tag in the commands changes; the round trip is the time until telemetry echoes
  it. 595 of 595 tags were echoed over 60 s.
- Round trip: p5 26 ms, p50 36 ms, p95 61 ms, max 184 ms.
- This includes the bridge's 60 Hz send tick and the 100 Hz telemetry tick.

### 6.9 Translate while rotating
Diagonal legs turning 170 deg during each leg, at 3 rad/s and 10 rad/s^2.

| Legs | Accel ratio | Cross-track | Path tracking rms | Heading vs plan rms | Peak speed | Max gyro | Current sat. |
|---|---|---|---|---|---|---|---|
| 1.5, no rotation | 1.00-1.04 | 22 mm | 14 mm | 1.7 deg | 1.48 m/s | 2.3 rad/s | 0% |
| 1.5, turning 170 deg | 0.88-0.95 | 71 mm | 37 mm | 2.7 deg | 1.43 m/s | 3.6 rad/s | 1% |
| 2.5, no rotation | 0.99-1.05 | 30 mm | 25 mm | 1.8 deg | 1.85 m/s | 1.9 rad/s | 0% |
| 2.5, turning 170 deg | 0.87-1.09 | 54 mm | 37 mm | 5.6 deg | 1.70 m/s | 4.7 rad/s | 4% |

Turning costs 2.5-3x the path-tracking error. At 2.5 m/s^2 heading error triples, and the centripetal limit cuts
peak speed by about 8%.

### 6.10 Game-style point-to-point (`game_drive.py`)
- **Setup:** 90 s per trial, 74-80 random targets: large (>= 0.6 m), medium (0.2-0.6 m) and small (2-20 cm).
  - 21-34 targets per trial were sent mid-move, but only once the robot's stopping point was inside the area.
  - 40% of targets had a heading change of up to 120 deg, at 30 rad/s^2.
- **At 2.0 m/s^2 (one trial):** 23 mm rms against the plan (p95 52, max 135 mm), heading rms 2.5 deg.
  - Forward moves stayed tight: 14 mm median peak error.
  - Sideways moves lost tracking: 61 mm median, 121 mm worst, up to 20 deg heading.
  - Turns and mid-move retargets each roughly double the per-move error.
- **At 1.5 m/s^2 (3 trials):** this is the recommended all-direction limit.

  | Metric | Value |
  |---|---|
  | Tracking against the plan | rms 13.5 / 13.7 / 16.2 mm; p95 28-36 mm; max 63-84 mm |
  | Heading | rms 1.0-1.4 deg |
  | Arrivals | 3.1-3.3 mm median, 11 mm worst |
  | Time to within 2 cm | large moves 1.2-1.3 s, medium 0.8-0.9 s, small 0.4-0.6 s |
  | Peak speed | 1.17-1.31 m/s |
  | Current saturation | none |

## 7. Simulator parameters (measured)

| Quantity | Value | Source |
|---|---|---|
| Telemetry | 100 Hz, robot dt median 9 ms, max 18 ms | every bag |
| Host arrival jitter | p95 about 13 ms; rare stalls to about 170 ms | `verify_bag` |
| Command to telemetry round trip | p5 26 / p50 36 / p95 61 / max 184 ms | `latency1` |
| Bridge | command send tick 60 Hz; 100 ms command timeout, then BCM_OFF | bridge |
| Gyro noise at rest | sigma 1.6 mrad/s | `rest_off` |
| Accel noise at rest | sigma about 0.008 m/s^2 (corrected) | `rest_off` |
| Vision noise / rate | sigma about 0.2 mm, 0.1 deg; about 22 Hz applied | `rest_off` |
| Hold jitter | x 0.5 / y 1.4 mm, heading 0.1 deg (sigma) | `hold` |
| Current limits | FF clamp 6.63-6.65 A per wheel; motor setpoint limit 6.65 A | telemetry |
| Accel limits | section 6.2-6.6 | ladders |
| Frequency response | section 6.7: model the planner separately; the controller+robot is nearly transparent forward to about 1.6 Hz | sweeps |
| Battery | the session spans 84% down to 15%, bus about 22 V | `basic` |

Friction, efficiency and encoder lag weren't fitted yet, but they can be derived from the straightaway,
spin and rest data without new runs.

## 8. Statistics
- One recording per straightaway level is enough: the 8 legs are the samples.
  - The one level recorded twice (sideways 1.0) differed by less than one standard error on every metric.

    | Metric | Run 1 (mean of 8 legs) | Run 2 | Difference | Leg std |
    |---|---|---|---|---|
    | Accel ratio | 0.987 | 0.993 | +0.006 | 0.018 |
    | Braking ratio | 0.990 | 0.992 | +0.002 | 0.030 |
    | Peak speed (m/s) | 1.121 | 1.120 | -0.001 | 0.049 |
    | Cross-track (mm) | 19.6 | 18.8 | -0.7 | 6.5 |
    | Heading dev. (deg) | 1.93 | 1.96 | +0.03 | 0.72 |

  - Each level's legs cover both diagonals, both senses and out-and-back, so field-frame effects (carpet,
    slope) average out.
  - The degradation effects are large next to the noise: accel ratio drops 0.15-0.30 against a leg spread of
    0.02-0.03, and heading error grows 5-25 deg against 0.7 deg.
- **Caveat:** the legs share one battery state, motor temperature and stretch of carpet. Report n = 8 legs from one
  session. Between-day or between-robot variance needs another session.
- **Thin onset levels:** sideways 1.75 and 2.0 and diagonal 2.5 have a single run each, deliberately, because
  they are aggressive.

## 9. Recreating the figures

```bash
cd firmware/controls
python3 analysis/calibration/capture_plots.py --session <data folder, e.g. /media/<usb>/TDPBags_15DEC2026> --out /tmp/plots
```

It reads `<session>/qa/`. Three of the figures are byte-identical to the originals (`accel_limits_summary`,
`bode_forward`, `bode_fwd_side_split`); the others differ only in time-window padding.

| Figure | Source data | Shows |
|---|---|---|
| `accel_limits_summary.png` | the quick-look ratios embedded in the script (midpoints of per-leg ranges, from sections 6.2-6.5) | accel ratio and heading deviation vs cap, per direction |
| `bode_forward.png` | `sweep1_small`, `sweep1_fwd30` | forward gain/phase, small vs large signal |
| `bode_fwd_side_split.png` | `sweep{1,2}_fwd30`, `sweep1_dense`, `sweep1_side15` | total vs controller+robot response, planner lag, forward vs sideways |
| `sweep_best_worst.png` | `sweep1_small` | 0.25 Hz clean vs 2.86 Hz noise-limited, with vision |
| `sweep_lowf_fwd.png` | `sweep1_lowf` (recording `sweep_lowf_fwd`) | 0.25 Hz 300 mm forward sweep: position, velocity, wheel currents |
| `sweep_detail_45deg.png` | `sweep1_small` | 45 deg sweep at 2 Hz, x component: robot moves about 2x the drive (originally captured live as `sweep_live.png`) |

To regenerate the analysis numbers:
- Straightaways and stars: `star_profile.py --fit-files '<session>/qa/straight/*.npz'` (or `qa/star/`).
- Sweeps: `python3 -c "import capture; print(capture.sweep_report('<npz>'))"` from `analysis/calibration`.
- Game: `game_drive.py --analyze <session>/qa/game/*.npz`.
- Bags: `bag_extract.py` (or `verify_bag.py`).

## 10. Operational lessons (for the next capture)
- **Referee:** launch with `gc_use_multicast:=true`. Without referee packets the bridge's game state is HALT and
  the firmware active-brakes every command.
- **Field area:** read it from `/field` (latched). The "patch" entry in `areas.json` was stale.
- **One bag per recording, in its own process session:** an interrupted test script killed a shared session
  bag in session 1. Stop recorders with SIGTERM; background jobs ignore SIGINT.
- **Keep stopped bags:** never delete them automatically. A user-requested keep was lost once; they are now
  kept as `*_stopped`.
- **Host command stalls:** the Python command stream occasionally stalls for 200-340 ms, which trips the bridge's
  100 ms timeout (BCM_OFF). The driver detects mid-drive `motors_off` and re-runs; the cause is still unknown
  (garbage collection was ruled out).
- **Ends of moves:** hold until steady before the dwell. A fixed dwell timed from the target change cut long
  legs short.
- **Untethered safety:** trips actively brake for 1.5 s before BCM_OFF; there is no heading limit. The wheel-speed
  trip is a 300 rad/s runaway catch only, because the encoder model commands about 2x the kinematic wheel speed
  when FF clamps.
- **Retargeting while moving:** only retarget once the stopping point (`v|v|/2a` per axis) is inside the area.
- **Dates in file names roll over at midnight**, which re-ran a trial. `star2_amax25` and `star2_amax30` each
  hold two stars; split them using the QA move log.
- **Firmware timing:** 15-25 "control loop scheduling lagged" errors per bag are real firmware timing on this
  branch.
- **Parameter snapshots:** 6 of 29 radio parameters don't respond, so a snapshot takes about 60 s; take one per
  session, not per bag.

## 11. Open items
- Fit the simulator plant (friction, efficiency, wheel current to acceleration, delay) from the existing data.
- Regenerate paper figures from the bags with per-leg statistics (mean +/- 95% CI) instead of the quick-look
  midpoints.
- Not recorded:
  - small-signal sweep repeat (`sweep2_small`);
  - cruise straightaways (`--vmax 1.2`);
  - controller ablation (needs the `stage-test` firmware);
  - between-day repeats.
- Root-cause the host command stalls, or raise the bridge's 100 ms timeout for test runs.
