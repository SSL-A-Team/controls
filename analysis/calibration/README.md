# Calibration routines

For the full step-by-step setup of a new robot or vision setup (flashing, checks,
these calibrations, acceptance, reference values) see `ROBOT_BRINGUP.md` in the
firmware repo root. This file details the scripts.

Each script drives the robot through tether-safe test moves (the `ros_scripts` tests
and their safety monitor), records telemetry, and prints the value to use.
To roll out a value, set the firmware constant listed below and flash **all** robots.
The scripts can also try candidate values live over radio parameters (lost on reboot)
to compare them before you commit a number.

| Value | Scope | Script | Firmware constant | Current |
|---|---|---|---|---|
| Vision latency (camera exposure -> robot) | field setup | `vision_latency.py` | `DEFAULT_VISION_MIN_LATENCY_US` (`ateam-controls/src/defaults.rs`) | 56 ms |
| Vision measurement noise (EKF R) | field setup | `vision_noise.py` | `DEFAULT_EKF_VISION_VAR_M`, `DEFAULT_EKF_VISION_VAR_RAD` (std squared, `defaults.rs`) | 10 mm, 0.01 rad |
| Linear output efficiency, Coulomb friction | robot | `efficiency_friction.py` | `DEFAULT_PHYS_EFFICIENCY_XY`, `DEFAULT_PHYS_COULOMB_XY` (`defaults.rs`) | 0.72, 3.97 N (robot 2, Dec 2: fit 0.90 / 3.97 N; 0.72 tracked best in A/B) |
| Encoder (wheel velocity response) model | robot | `encoder_model_fit.py` | `ENC_MODEL_K`, `ENC_MODEL_T` (`control-board/src/motion/params/controller_params.rs`) | K 1.0 / 0.95, T 0.05 / 0.095 s per m/s (untuned starting point) |

Checks (no value to set):

- `imu_rest_check.py`: gyro bias, noise and drift at rest (recalibrate the IMU if it fails).
- `vision_age_smoke.py`: the reported vision age (`vision_insert_age_us`) is plausible.
- `star_profile.py`: acceleration and tracking vs travel direction (port of kenobi's
  `TdpMotionPlay` star, TDP 2027 F1/F2): achieved vs planned vs model-feasible accel and
  braking per robot-frame direction, cross-track and heading deviation. Same batch flags as
  `efficiency_friction.py` (`--amax`, `--trials`, `--out-dir`, `--record-only`, `--resume`,
  `--no-pause`, `--fit-files`), plus `--config` to group firmware ablations, `--extra-angles`
  for chosen directions, and `--radius` per `--amax` or `auto` (room to reach `--vmax`).
  Plots: `star_profile_plots.py DATA_DIRS` (same selection flags as the efficiency plots;
  `--by robot config day radius run` picks what is compared; polar envelope vs model,
  unrolled accel/braking, ratio, deviation, settle, summary, trials; `--err ci95|std|minmax`).
- `move_set_check.py`: acceptance move set (forward / sideways / diagonal + 90° at
  `--amax` levels): tracking, time to 5 mm, final error, `torque_limited`, trips.

All current values were measured on robot 2 (Nov 12-13 and Dec 2 2026) and are used
for every robot.

Not calibrated by these scripts:

- **IMU bias** (gyro/accel offsets): stored on each robot in flash. Hold ENTER while
  powering on (robot upright and still) to calibrate; hold BACK to erase.
- **Accelerometer bias drift**: learned automatically at standstill by the state estimator.
- Mass, inertia, wheel geometry, motor constant: nominal values in `defaults.rs`.

## Setup

1. Robot on the field, tethered or free, with room to move ±0.2 m and turn ±60°
   around its home position. Every test stops the robot if it leaves ±0.25 m / ±95° of
   home, goes too fast, or loses telemetry or vision.
2. **Extended telemetry on** (control board DIP switch 0). The scripts record the
   extended telemetry stream.
3. Vision running and the robot seen. Radio bridge running with the wheel velocity loop
   enabled (the default):

   ```
   ros2 launch ateam_bringup bringup_physical_core.launch.py
   ```

4. Run from the `controls` directory (the tests write logs to `analysis/data/`), with
   the workspace sourced:

   ```
   source /opt/ros/jazzy/setup.bash; source ~/workspace/ateam_ws/install/setup.bash
   cd controls
   ```

Every script takes `--home=x,y,theta` (an absolute position to move from and return to)
and `--heading-ref theta` (the heading the ±95° limit is measured from, normally the
home heading), plus `-r ROBOT_ID` (default 2) and `--amax` (default 3 m/s²; use 1.5 on
carpet, where 3 m/s² slips the wheels). Examples below use home (0, 0, π).
A script run takes 1-3 minutes; each validation candidate takes about 1 minute per repeat.

## Order

Do the field-setup values first (once per camera setup, on any one robot), then the
robot values. Robot values depend on a correct state estimate.

### 1. Vision latency (setup)

```
python3 analysis/calibration/vision_latency.py --home=0,0,3.14 --heading-ref 3.14
```

Two fast ±70° rotations. The script compares vision heading with gyro- and
encoder-integrated heading and prints the shift between them (it reads the firmware's
current latency and EKF delay from `defaults.rs`; pass `--min-latency-ms` /
`--ekf-delay-ms` if the robot runs something else). Within ±3 ms is already right.
Otherwise set `DEFAULT_VISION_MIN_LATENCY_US` to the recommendation, check the
printed max age stays below `DEFAULT_VISION_MAX_AGE_ACCEPTANCE_US` (and
`DEFAULT_EKF_BUFF_LEN` above it, 1 ms per frame), flash, and run again to confirm.

Redo this whenever cameras, camera settings, the vision PC or SSL-Vision change.

### 2. Vision noise / EKF R (setup)

```
python3 analysis/calibration/vision_noise.py --home=0,0,3.14 --heading-ref 3.14 \
    --r-values 0.05,0.1 0.01,0.01 0.003,0.005
```

Prints vision noise at rest, then for each R (the vision std of radio parameter
`EKF_MEASUREMENT_STD`, `lin_m,ang_rad`; its ZUPT std is kept) the real-time estimate error against vision while moving and at rest.
Choose the largest R whose moving error is close to the best: smaller R trusts vision
more, which hurts with noisy or multi-camera vision. The at-rest error should be about 1 mm with a near-zero
mean offset; a constant offset points at a bias, not R. Set the two variances
(std squared) in `defaults.rs`.

### 3. Efficiency and friction (robot)

```
python3 analysis/calibration/efficiency_friction.py --home=0,0,3.14 --heading-ref 3.14
python3 analysis/calibration/efficiency_friction.py --home=0,0,3.14 --heading-ref 3.14 \
    --skip-fit --validate 3.97,0.097,0,0,0.72,0.72 3.97,0.097,0,0,0.90,0.72
```

The fit uses forward, sideways and diagonal moves:
`m·a = efficiency·F_motor − k(direction)·coulomb`. Efficiency transfers directly. The
fitted Coulomb force covers only what the model captures, so validate it (on robot 2,
Dec 2: fit 3.97 N / 0.90; 3.97 N with efficiency 0.72 tracked best). `--validate` sets each
candidate (`coulomb_lin, coulomb_ang, viscous_lin, viscous_ang, efficiency_lin, efficiency_ang`,
set as radio parameters `FRICTION_MODEL` and `EFFICIENCY`)
and reports trajectory tracking over the move set; use the default `--repeats 2` or
more, and treat differences under ~1 mm as noise.

Two fits are printed. `ols` (least squares, the original fit) treats the motor force as
exact; in closed loop the controller's response to disturbances also lands in it, which
pulls efficiency and Coulomb down, most at low accelerations (regression dilution: fits
that fall with `--amax`). `iv` (instrumental variables) uses the planned acceleration as
the instrument and removes most of that; use it. `--method iv|ols|both` picks what is
reported.

Batch recording (several accelerations and repeats, fit later). The moves of a recording
run in one process; a move that trips on stale vision is re-run once vision is steady
(`--retries`, default 2), and each file keeps its run metadata and per-move log (tripped
attempts are left out of the fit):

```
python3 analysis/calibration/efficiency_friction.py -r 1 --home=-0.465,-0.10,0 --heading-ref 0 \
    --area=-0.515,0,1.03,1.32,0 --amax 0.5 1.0 1.5 --trials 5 \
    --out-dir 'analysis/data/efffric_{date}' --suffix _testpatch --record-only --resume --no-pause
python3 analysis/calibration/efficiency_friction.py --fit-files 'analysis/data/efffric_13DEC2026/r*.npz' \
    --csv analysis/data/efffric_13DEC2026/summary.csv
```

`--area` keeps the moves inside a field rectangle (`cx,cy,length,width[,yaw_deg]`) instead
of the tether box. `--resume` skips recordings that are already complete. `--no-pause`
skips the Enter prompt between recordings; a recording that lost vision is re-run once,
and repeated failures or a safety trip still ask. `--fit-files` prints per-recording fits,
then per robot / day / acceleration the pooled fit and the n, mean, std, var, min, median
and max of the single-recording fits; `--csv` also writes them (plus `*_recordings.csv`).

Plots: `efficiency_friction_plots.py DATA_DIRS` (folders or globs; selection
`--robots`, `--amax`, `--trials`, `--days`, `--complete-only`; `--err ci95|std|minmax`,
`--method iv|ols|both`, `--plots`, `--out-dir`, `--format png|pdf|svg`, `--show`):

| Plot | Shows |
|---|---|
| `params` | efficiency and Coulomb vs acceleration per robot, iv vs ols, one column per session |
| `direction` | efficiency and friction along travel for forward / sideways / diagonal moves |
| `slip` | encoder / KF distance per direction (wheel slip; diagonal is less reliable) |
| `friction_v` | friction force vs speed, accelerating and braking apart (flat = Coulomb, slope = viscous) |
| `fit_check` | measured vs predicted force along travel |
| `trials` | single-recording fits in recording order (repeatability, drift) |

```
python3 analysis/calibration/efficiency_friction_plots.py analysis/data/efffric_13DEC2026 \
    --robots 1 4 --amax 0.5 1.0 --out-dir /tmp/effric_plots
```

How the fit works, on one recording: `efficiency_friction_explain.py` (`--recording`,
`--move N`, `--direction`; same selection flags for `window_sweep`; `--windows` for the
filter plots):

| Plot | Shows |
|---|---|
| `anatomy` | one move: position (KF + vision fixes), velocity (KF, planned, encoders), acceleration (filtered, planned, raw, IMU if recorded), force (motor, measured and predicted m·a); fitted samples, vision gaps and trips shaded |
| `filter_overlay` | acceleration for several Savitzky-Golay windows vs the raw double difference |
| `filter_response` | filter gain vs an ideal second derivative, and the spectrum of the planned motion |
| `lag` | delay of measured acceleration, motor force (and IMU) behind the planned acceleration |
| `force_balance` | m·a vs motor force along travel, accelerating vs braking, ols and iv lines |
| `iv_stages` | the first-stage and reduced-form regressions whose slope ratio is the iv efficiency |
| `residuals` | unexplained force over time and by time since the last vision fix |
| `window_sweep` | efficiency and Coulomb vs filter window over several recordings |

Acceleration is the Savitzky-Golay (cubic, 15 samples) second derivative of the vision
position. The same filter is applied to the motor force and the planned acceleration
(integrated, then differentiated by the same filter), so both sides of the fit see the same
bandwidth. Before 13 Dec only the acceleration was filtered, which pulled efficiency down
3–7 % at window 15 and up to 25 % at window 61. With matched filtering, windows 7 to 25 give
the same fit within about 1 %; 41 and 61 still read a few percent low.

`efficiency_friction.py --record-imu` also records the raw IMU accelerometer (`imu_ax`,
`imu_ay`, robot frame, bias not removed), appended after the usual columns; the explain
plots draw it when present. Recordings without it load unchanged (`"imu_ax" in g`).

Reference values (13 Dec 2026, foam test patch, iv, amax 1.0, matched filter): efficiency
1.02 / 0.82 / 0.91 and Coulomb 4.08 / 4.88 / 3.96 N for robots 1 / 3 / 4; on hard carpet
(8 Dec, all accelerations) 1.00 / 0.95 / 1.04 and 2.36 / 4.12 / 3.02 N. Friction on foam is the
surface (about the same forward on every robot); wheel wear shows as lower efficiency and
more slip.

## Rolling out

1. Edit the constants above, then build and flash every robot from the firmware root:
   `nix develop --command make control-board--control--run` (flash through `make` so
   the motor board images are updated too).
2. Spot-check one robot with the regression tests (`ros_scripts/small_move_test.py`,
   `replan_test.py`, `theta_ramp_test.py`).

## Troubleshooting

- *"no telemetry recorded"*: extended telemetry DIP switch off, or the bridge is not
  receiving; check `ros2 topic hz /robot_feedback/extended/robotN`.
- *Moves skipped / "no telemetry/vision"*: the bridge or vision stopped publishing.
  Restarting the bridge launch has fixed this. (Scripts that start one process per move
  could also miss telemetry intermittently while it was flowing; `efficiency_friction.py`
  now runs all moves in one process.)
- *Frequent "vision stale" trips on one robot*: compare the robots' vision update rates
  (`vis_upd` in the recordings; 13 Dec: robots 1 and 3 ~19 Hz with dropouts, robot 4 26 Hz
  without). Check that robot's pattern detection in the vision processor.
- *Tests trip on "telemetry stale"*: Wi-Fi stalls longer than 0.8 s; rerun.
- Recordings are saved to `--out` (default `/tmp/calib.npz`). `vision_latency.py
  --no-run` and `efficiency_friction.py --no-run` re-analyze a saved recording.

## References

Background for the efficiency / friction fit and its plots. Details beyond what is cited
here (authors, venues) were taken from the linked pages; check the papers before quoting
them.

Omnidirectional robots: slip and friction

- R. L. Williams II et al., "Dynamic model with slip for wheeled omnidirectional robots",
  IEEE Transactions on Robotics and Automation, 2002. Slip model, measured friction
  coefficients and the force needed to cause slip; roller discontinuities matter even at
  low speed and acceleration.
  https://people.ohio.edu/williams/html/PDF/IEEETRA02.pdf
- A. S. Conceição, A. P. Moreira, P. J. Costa, experimental dynamic parameter
  identification of a four-wheel omnidirectional (RoboCup) robot: viscous and Coulomb
  friction and inertia by three identification methods. SciTePress, 2006.
  https://www.scitepress.org/Papers/2006/12208/12208.pdf
- "Simplified Wheel Slip Modeling and Estimation for Omnidirectional Vehicles", KU Leuven.
  Low-complexity slip model validated on three surfaces.
  https://lirias.kuleuven.be/bitstream/20.500.12942/715545/2/Simplified_Wheel_Slip_Modeling_and_Estimation_for_Omnidirectional_Vehicles.pdf
- "Modeling and friction estimation for wheeled omnidirectional mobile robots", Robotica.
  Friction in the force balance at the centre of mass, coefficients by least squares.
  https://www.cambridge.org/core/journals/robotica/article/abs/modeling-and-friction-estimation-for-wheeled-omnidirectional-mobile-robots/85796F5CF60310022D35CB792EF80254
- "Investigation of longitudinal friction characteristics of an omnidirectional wheel via
  LuGre model", Robotica, 2021. Single-wheel rig; effect of lateral on longitudinal friction.
  https://www.cambridge.org/core/journals/robotica/article/investigation-of-longitudinal-friction-characteristics-of-an-omnidirectional-wheel-via-lugre-model/1A5E7370077DA4B9CCF7B11F25BFD83F

Friction identification (estimators, closed loop, friction-velocity curves)

- IEEE/ASME Transactions on Mechatronics, 2020 (early access): Coulomb + viscous friction
  identified with the instrumental variable (IV) method; notes least squares, maximum
  likelihood and IV as the usual estimators.
  https://iris.polito.it/retrieve/handle/11583/2839166/382766/TMECH2020_EarlyAccess.pdf
- IEEE CDC 2008: static friction parameters from friction-velocity curves built from
  several closed-loop experiments (the basis of the `friction_v` plot).
  https://skoge.folk.ntnu.no/prost/proceedings/cdc-2008/data/papers/1304.pdf

The regression-dilution argument for the `iv` fit (noise and feedback in the regressor
bias least squares toward zero; an instrument correlated with the regressor but not with
the noise removes it) is the standard errors-in-variables result; no friction-specific
source was found for it.

Direction-dependent acceleration (`star_profile.py` and `star_profile_plots.py`)

- J. Wu, R. L. Williams II et al., "Velocity and acceleration cones" for omnidirectional
  robots (Ohio University RoboCup robot), ASME Journal of Dynamic Systems, Measurement,
  and Control. Kinematic velocity cone and two acceleration cones, one from actuator
  saturation and one from wheel slip, validated experimentally. The model envelope in the
  `envelope` plot is the actuator-saturation limit (per-wheel FF current clamp).
  https://people.ohio.edu/williams/html/PDF/JDSMCWu.pdf
- Cornell RoboCup robot, American Control Conference 2005: the acceleration envelope, the
  boundary of all feasible (ẍ, ÿ, θ̈) from per-wheel friction limits, including weight
  transfer at high acceleration.
  https://folk.ntnu.no/skoge/prost/proceedings/acc05/PDFs/Papers/0891_FrC13_2.pdf
- O. Purwin, R. D'Andrea, trajectory generation for four-wheeled omnidirectional vehicles
  (Cornell RoboCup), 2006: friction-limited vehicle, maximum acceleration available over
  the whole velocity range.
  https://www.dynsyslab.org/archive/OptCont2008/www.idsc.ethz.ch/Courses/Archives/Optimal_Control/optimal_control_2008/TrajectoryGeneration2.pdf
- International Journal of Advanced Robotic Systems (SAGE), 2008: anisotropy of
  omnidirectional robots, i.e. maximum velocity, maximum acceleration and energy use vary
  with travel direction (the forward / sideways ratio in the `summary` plot).
  https://journals.sagepub.com/doi/10.5772/6228
- K. M. Lynch, F. C. Park, Modern Robotics, §13.2: feasible twists of an omniwheel base
  form a polytope set by per-wheel limits (the geometric picture behind the envelope).
  https://modernrobotics.northwestern.edu/?p=151
- TIGERs Mannheim, Extended Team Description Papers 2023 and 2026 (RoboCup SSL): robot
  motion as two 1D bang-bang trajectories per field axis (2023); velocity and acceleration
  limits estimated from vision of past and live matches (2026, §3).
  https://ssl.robocup.org/wp-content/uploads/2023/04/2023_ETDP_TIGERs.pdf
  https://ssl.robocup.org/wp-content/uploads/2026/04/2026_ETDP_TIGERs-Mannheim.pdf

No SSL paper with a measured acceleration-vs-direction polar plot was found; drawing the
measurements over the model envelope in polar form, and unrolled on a direction axis for
the error bars, follows the envelope / cone representation above.
