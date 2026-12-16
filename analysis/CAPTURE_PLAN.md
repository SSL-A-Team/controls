# Robot motion capture plan (TDP paper + simulator model)

One-shot capture for (1) the TDP: controller architecture and performance, motor currents
vs. achieved motion, the acceleration at which trajectories degrade, closed-loop bandwidth
and directional differences, with repeated trials for statistics; and (2) a simulator that
reproduces the real robot: noise and jitter at rest, latency, bandwidth, friction /
efficiency / slip, and the raw signals needed to replay the on-board estimation.

Everything runs **untethered over the radio only**, on the vision field the ROS stack
reports (`/field`, read at run time; currently 1.375 x 1.12 m centered at the origin).

## 1. Truth data: what is recorded

Every session is bagged with `analysis/calibration/capture_bag.sh NAME 2` (zstd MCAP,
`analysis/data/capture_bags/`): all robot feedback (basic, extended, error, connection),
motion commands, raw SSL-Vision and referee, vision-filter robots/ball, `/field`, parameter
events, `/rosout`, plus firmware/bridge parameter snapshots at start and end and the git
revisions (`git.txt`). The bag is the ground truth; the per-script `.npz` files are
convenience views of the same data. Message receive times in the bag are the host clock.

Extended telemetry (100 Hz + one extra frame per applied vision measurement) carries, per
control tick snapshot:

| Signal | Use |
|---|---|
| `timestamp_us` (robot clock) | sample timing, jitter, loss, clock offset |
| `imu_gyro_w`, `imu_accel_xy` (bias-corrected), **`imu_accel_bias_xy`** | raw accel = corrected + bias; replay the estimator exactly |
| `vision_pos`, `vision_update`, `vision_old`, `vision_insert_age_us` | vision as fused, its age at insertion |
| `pos_ekf`/`vel_ekf` (buffered horizon), `pos_est`/`vel_est` (now) | estimator output |
| `traj_pos/vel/accel`, `vel_u`, `accel_u` | planner and controller stages |
| **`wheel_ff_current_ma[4]`** | feed-forward current actually sent per wheel (after the per-wheel clamp) |
| **`active_brake`, `motors_off`, `ff_current_clamped`** | which output stage commanded the wheels |
| per motor: `current_setpoint_ma` (FF + speed loop, after motor limits), `current_samples_ma[20]` (20 kHz window), `vel_setpoint`, encoder and hall speed, `bus_voltage`, `motor_voltage_cmd`, `torque_limited`, errors | what the motors were asked for vs. what they did; speed-loop share = setpoint - FF |
| power and kicker status | battery state over the session |

Bold = added for this capture (software-communication `body_control.h`; packet 572 B).
Parameter snapshots record the IMU accel LPF cutoff, friction, efficiency, EKF noise /
delay, vision timing and the rest of the radio parameters in effect.

Not observable over the radio (state in the plan): the 1.6 kHz IMU stream before the 40 Hz
accel LPF (telemetry samples the filtered value at ~100 Hz), and the 1 kHz loop between
telemetry frames (`hf-capture` needs a probe).

## 2. Setup and preflight (every session)

1. Bringup: `ros2 launch ateam_bringup bringup_physical_core.launch.py ui_debug:=true use_multicast:=true gc_use_multicast:=true`
   **`gc_use_multicast:=true` is required**: without referee packets the bridge's game
   state defaults to HALT and the firmware active-brakes every command.
2. Game controller in FORCE_START (no HALT/STOP; STOP caps the speed).
3. Extended telemetry DIP switch on; robot on the field, seen by vision; battery > 70 %.
4. Start the bag (`capture_bag.sh dN_<name> 2`), check `/robot_feedback/extended/robot2`
   is ~100 Hz and the new fields are populated (`imu_accel_bias_xy` non-zero).
5. Untethered safety (small_move_test with `TDP_AREA`, set by every script): position
   inside the field lines, KF speed < 2.5 m/s (3.5 straightaways), gyro < 4 rad/s, wheel
   current setpoint < 6.8 A, wheel speed < 300 rad/s (runaway catch only: the encoder
   model commands ~2x kinematic wheel speed when the FF current clamps), motor errors,
   vision/telemetry staleness. A trip actively brakes 1.5 s, then BCM_OFF. At each end of a move the robot is
   held until steady (1 cm, 5 cm/s, 0.25 rad/s, 0.3 s), then dwells; straightaway repositioning
   runs at 1.5 m/s^2, 1.0 m/s.

## 3. Experiments

Acceleration is capped at **3.0 m/s^2** (one 4.5 m/s^2 star kept as a degradation point).
Trials of a condition are interleaved with the other conditions and the move order is
shuffled per trial (seeded), so battery, motor heat and carpet drift spread over all
conditions instead of biasing one.

| ID | Experiment | Command | Conditions | Trials | Purpose |
|---|---|---|---|---|---|
| R1 | Rest, motors off, 120 s | `ros_scripts/telem_record.py -r 2 --duration 120` | robot still, no commands | 1 | IMU noise/bias, vision noise, telemetry rate/jitter/loss (sim) |
| R2 | Position hold, motors on | `capture.py hold --duration 30 --trials 1` | field center, heading pi | 1 | hold jitter, wheel speed/current noise when controlled (sim) |
| L1 | Round-trip latency | `capture.py latency --duration 60` | hold; command tag changes every 50-150 ms | 3 | command -> robot -> host latency distribution, telemetry loss (sim) |
| S1 | Star | `star_profile.py --home center --heading-ref 3.14 --directions 12 --radius auto --vmax 2 --shuffle` | amax 1.0, 1.5, 2.0, 2.5, 3.0 (+1 x 4.5) | 3 each | directional acceleration/braking envelope vs. model, tracking, degradation onset (paper) |
| S2 | Straightaways | `straightaway.py --amax 1.5 2.0 2.5 3.0 --directions 1 --shuffle` | field diagonals (1.35 m legs, peak 1.6-2.0 m/s); forward out, backward back, both diagonals from either end (4 moves); more directions after review | 1 each (first pass) | top-speed tracking per direction; robot- vs field-frame effects (paper, sim) |
| S3 | Straightaways, cruise | `straightaway.py --amax 2 --vmax 1.2` | constant-speed sections | 3 | steady-state speed tracking, friction vs. speed (sim) |
| B1 | Bandwidth sweeps | `capture.py sweep --dirs 0 45 90 w` | periods 4 ... 0.35 s; amplitude keeps target accel <= 2 m/s^2 (15 rad/s^2) | 3 | closed-loop frequency response per direction and heading (paper, sim) |
| C1 | Efficiency / friction fit moves | `efficiency_friction.py --record-only --trials 3` | forward / sideways / diagonal | 3 | sim friction and efficiency parameters |
| C2 | Encoder model, vision latency, vision noise | `encoder_model_fit.py`, `vision_latency.py`, `vision_noise.py` (record with `--out`) | as scripted | 1-3 | sim encoder lag, vision delay and noise |

Order within a session: preflight -> R1 (first session only) -> S1 -> S2 -> B1 -> L1 ->
R2 -> S3 -> C1/C2, re-checking the battery between experiments (swap below ~60 %).

Between-day variance: repeat S1 at 1.5 and 3.0 and S2 at 3.0 (3 trials each) on two more
days; report day-to-day spread separately from trial-to-trial spread.

## 4. Keep / discard rules

A recording is **kept** only if it is complete (every move finished, no safety trip, no
vision/telemetry dropout) and the robot was commanded the whole time (`motors_off` never set
between the first and last move, `active_brake` only after a trip). Otherwise it is deleted
and re-run from the start (`--resume` re-records incomplete files). Every kept / discarded
recording and its time window is logged in `analysis/data/capture_<date>/session_log.jsonl`,
so the matching span of the session bag can be excluded.

## 5. Analysis entry points

* Star and straightaways: `star_profile.py --fit-files '<dir>/r*.npz' --csv ... --plot ...`
  (achieved / planned acceleration and braking per direction vs. the model envelope at the
  FF clamp, peak speed, cross-track and heading deviation, overshoot, current limiting).
* Bandwidth: `capture.py analyze-sweep <files>` (amplitude ratio, phase lag and delay per
  direction and frequency, mean +- std over trials).
* Latency: `capture.py analyze-latency <files>` (RTT percentiles, echo loss, telemetry rate,
  gaps and arrival jitter).
* Rest / hold: `common.load()` on the npz; raw accel = `acc_x/y + acc_bias_x/y`.
* Anything else from the bag (vision camera timing, command rate, bridge parameters).

## 6. Session 2 (15 Dec 2026, 22:39-23:11): bagged re-record

`analysis/data/capture_bags/s2_15DEC2026/`, one bag per recording, driven by
`run_capture.py --gate` with `supervise_capture.sh` running `verify_bag.py` on every bag before the
next recording (`capture_log.jsonl` has every kept / discarded / verified entry). Heading 0
wherever the experiment allows (rest, hold, star).

| Recording | Result |
|---|---|
| rest_off (120 s), hold (30 s) | verified |
| star{1,2,3}_amax{10,15,20} | verified, 12/12 spokes each; acc/plan 1.05-1.08, dec/plan 0.93-0.96 |
| straight_fwd_amax{10,15,20} | verified, 4/4 moves, full 1.35 m legs; acc/plan 1.02-1.04 |
| straight_fwd_amax{25,30,35,40} | verified, 4/4; peak 1.8 / 2.0 / 2.2 / 2.3 m/s; tracking holds to 3.0, degrades from 3.5 (heading dev 15.6 deg) and clearly at 4.0 (acc/plan 0.79, dec/plan 0.81) |
| straight_side_amax{10,15} | verified, 4/4, full legs; acc/plan 0.97-0.99, heading dev up to 5.9 deg at 1.5 |
| straight_side_amax125 (1.25 m/s^2), straight_side_amax10_r2 (repeat of 1.0) | verified, 4/4 each; 1.25: acc/plan 0.99-1.03, heading dev 9.2 deg; 1.0 repeat matches the first 1.0 run (heading dev 2.7 vs 3.6 deg) |
| straight_diag_amax{15,20,25} | verified, 4/4; clean at 1.5; at 2.0 the 225 deg legs lose heading (19-33 deg) while 45 deg holds; degraded at 2.5 (acc/plan median 0.75) |
| star{1,2,3}_amax{25,30} | verified, 12/12; acc/plan 0.94-0.98 at 2.5, 0.69-0.81 at 3.0. star2_amax{25,30} bags also hold an extra trial-1 star (midnight file-name date rollover) |
| sweep1_small | verified; 0/45/90 deg at a shared 0.75 m/s^2 target cap, periods 4-0.35 s; linear and direction-independent to ~0.7 Hz (ratio 0.99-1.02, 80-90 ms delay); above ~1.4 Hz the 2-5 mm drive is below the chase-excited motion (not a linear response) |
| spin_alpha{05..120} | verified, +/-170 deg turns, 8 legs each; clean through 100 rad/s^2 (peak 17.2 rad/s; braking starts to saturate at 100); degraded at 120 (acc/plan min 0.86, overshoot 15.6 deg) |
| sweep_lowf_fwd, sweep{1,2}_fwd30, sweep1_dense, sweep1_side15, sweep1_lin1hz | verified. Forward (3.0 m/s^2 cap, heading planner 80 rad/s^2): gain flat within +-1 dB to 4 Hz, phase -90 deg at ~2.5 Hz, trials repeat within ~0.07 ratio / ~9 deg. Most of the lag is the firmware planner chasing the moving target (42 of 44 deg at 1 Hz); controller+robot lag <= 2 deg to 1.6 Hz, 37 deg at 4 Hz. Sideways (1.5 m/s^2): controller+robot lags more (6-12 deg at 0.5-1 Hz) and peaks +2.8 dB at 2 Hz (vision-confirmed). 1 Hz linearity: amplitudes >= 76 mm agree (ratio 0.90-0.92); planner lag grows with amplitude (20 -> 43 deg, 19 -> 152 mm); 19-38 mm are noise-dominated. Points >= 2.5 Hz are noise-limited (vision residual 84-249%). |
| sweep1_vel_fwd15, sweep1_vel_side075 | verified; velocity mode (BCM_GLOBAL_VELOCITY) at half the position caps (no heading hold: at 3.0 m/s^2 / 2.5 Hz yaw kicks grew into a 4.3 rad/s spin and tripped). Much less lag than position mode (forward 17/42/90 deg at 1/2/4 Hz vs 43/80/127) but gain overshoots, vision-confirmed: forward 1.04-1.20 at <= 1 Hz rising to 1.45-1.73 at 2-4 Hz; sideways 1.18-1.52 at <= 1 Hz rising to 2.3-3.0 at 2-4 Hz. Heading drifts 2-10 deg p2p per sweep. |
| latency1 | verified; host command -> robot -> telemetry echo round trip over 60 s, 595/595 tags echoed: p5 26 ms, p50 36 ms, p95 61 ms, max 184 ms (includes the bridge's 60 Hz send tick and the 100 Hz telemetry tick); telemetry 100 Hz, no gaps |
| sweep1_hdg80 | verified; heading sine at the 80 rad/s^2 cap (120 deg p2p to 1.43 Hz, 15 deg at 4 Hz), XY held to 4-5 mm. Clean to 4 Hz (vision residual <= 17%, no saturation): total ratio 0.92-1.00, lag 12/30/59/86/105 deg at 0.25/1/2/3/4 Hz, almost all planner; controller+robot lag <= 5.5 deg to 4 Hz with mild peaking (1.08-1.25 at 2.5-4 Hz) |
| straight_rot170_amax15 | verified, 4/4; diagonal legs turning 170 deg during each leg at 1.5 m/s^2: acc/plan 0.88-0.95 (1.00-1.04 without rotation), cross-track up to 71 mm (22), path tracking rms 37 mm (14), heading vs plan 2.7 deg rms, gyro to 3.6 rad/s. at 2.5 m/s^2 (straight_rot170_amax25): acc/plan 0.87-1.09 (0.99-1.05 without rotation), cross-track up to 54 mm (30), path tracking rms 37 mm (25), heading vs plan 5.6 deg rms (1.8), peak 1.70 m/s (1.85), gyro to 4.7 rad/s, 4% current saturation |
| straight_side_amax18 (1.75 m/s^2) | verified, one out-and-back: acc/plan 0.86-0.88, braking 0.96-1.08, cross-track up to 57 mm, heading dev up to 23.5 deg |
| straight_side_amax20 | verified, one out-and-back only (aggressive): acc/plan 0.70-0.78, braking 0.15-0.78, cross-track up to 189 mm, heading dev up to 24.5 deg, FF at the 6.65 A limit |
| game1_amax20, game{1,2,3}_amax15 | verified; game-style point-to-point (`game_drive.py`): 90 s each, 74-80 random targets (large >= 0.6 m, medium, small 2-20 cm), 21-34 sent mid-move, 40% with heading changes up to 120 deg, 30 rad/s^2. At 2.0 m/s^2 sideways moves lose tracking (peak error median 61 mm, worst 121 mm, heading to 20 deg; forward 14 mm), so the 3 repeated trials run at 1.5 m/s^2: tracking vs plan rms 13.5 / 13.7 / 16.2 mm (2.0: 23.0), p95 28-36 mm (52), max 63-84 mm (135); heading rms 1.0-1.4 deg (2.5); arrivals within 3.1-3.3 mm median, 11 mm worst; time to within 2 cm: large 1.2-1.3 s, medium 0.8-0.9 s, small 0.4-0.6 s; peak 1.17-1.31 m/s, no current saturation |

Not recorded: sweep2_small (0.25-1.43 Hz), cruise straightaways, controller ablation (needs stage-test
firmware). Manifest of every bag: `<session>/MANIFEST.md` (`make_manifest.py`). Session 1 npz recordings (`capture_15DEC2026`) are superseded except the single
4.5 m/s^2 star.

## 7. Session 1 log (15 Dec 2026)

* R1 done (100.0 Hz, no gaps > 30 ms; gyro 1.6 mrad/s std; vision ~0.2 mm std, 22 Hz applied).
* S1: 1.5 and 3.0 x 3 (+ one extra 1.5), 4.5 x 1 kept; 1.0 / 2.0 / 2.5 x 3 in progress.
  First results: acc/plan 1.01 / 0.80 / 0.63 at 1.5 / 3.0 / 4.5 m/s^2, braking 0.93 / 0.71 /
  0.38; at 3.0 the sideways directions hit the 6.63 A FF clamp.
