"""Shared helpers for the calibration scripts: record extended telemetry while running
the ros_scripts motion tests, load recordings, robot geometry."""

from __future__ import annotations

import math
import re
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROS_SCRIPTS = Path(__file__).resolve().parents[1] / "ros_scripts"
CONTROLS_ROOT = ROS_SCRIPTS.parents[1]  # the tests save to analysis/data/... relative to here

# Robot geometry: wheel angles, wheel distance, wheel radius
ALPHA, BETA, L, R = math.pi / 6, math.pi / 4, 0.0814, 0.030
# Wheel forces -> local [Fx, Fy, Tz]; M.T / R maps a local velocity to wheel speeds (rad/s)
M = np.array([[-math.cos(ALPHA), -math.cos(BETA), math.cos(BETA), math.cos(ALPHA)],
              [math.sin(ALPHA), -math.sin(BETA), -math.sin(BETA), math.sin(ALPHA)],
              [L, L, L, L]])


def firmware_constant(name):
    """Value of a numeric Rust constant, found by name in the controls library."""
    pattern = re.compile(rf"\bconst {name}: \w+ = (-?[\d_.]+(?:e-?\d+)?);")
    found = [m.group(1) for path in sorted((CONTROLS_ROOT / "ateam-controls/src").rglob("*.rs"))
             for m in pattern.finditer(path.read_text())]
    if len(found) != 1:
        raise SystemExit(f"expected one plain numeric constant {name} in the controls library, found {len(found)}")
    return float(found[0].replace("_", ""))


def add_common_args(ap):
    ap.add_argument("-r", "--robot", type=int, default=2)
    ap.add_argument("--home", type=str, required=True,
                    help="absolute home position 'x,y,theta' (inside the tether box)")
    ap.add_argument("--heading-ref", type=float, required=True,
                    help="absolute heading (rad) the tests' +/-95 deg limit is measured from")
    ap.add_argument("--out", type=str, default="/tmp/calib.npz", help="telemetry recording path")
    ap.add_argument("--amax", type=float, default=3.0,
                    help="linear accel limit of the test moves (m/s^2); lower it if the wheels slip on the floor")


def test_cmd(script, args, *extra):
    """Command line for a ros_scripts motion test (they carry the tether safety monitor)."""
    return [sys.executable, str(ROS_SCRIPTS / f"{script}.py"), "-r", str(args.robot),
            f"--home={args.home}", "--heading-ref", str(args.heading_ref), *map(str, extra)]


def move(args, dx, dy, dtheta_deg=0.0, amax=None):
    """Out-and-back position move from home (small_move_test)."""
    amax = getattr(args, "amax", 3.0) if amax is None else amax
    return test_cmd("small_move_test", args, "--dx", dx, "--dy", dy, "--dtheta-deg", dtheta_deg,
                    "--amax", amax, "--alphamax", 10.0 * amax / 3.0, "--vmax", 3.0, "--wmax", 3.0,
                    "--cycles", 1, "--hold", 1.5)


def record_during(args, cmds, duration):
    """Record ExtendedTelemetry to args.out while running each test command in turn."""
    rec = subprocess.Popen([sys.executable, str(ROS_SCRIPTS / "telem_record.py"), "-r", str(args.robot),
                            "--duration", str(duration), "--out", args.out],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(2.0)
    for cmd in cmds:
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=120, cwd=CONTROLS_ROOT)
        trip = [l for l in (res.stdout + res.stderr).splitlines() if "TRIP" in l or "too large" in l]
        if trip:
            print("  test stopped:", trip[-1].strip())
    rec.wait(timeout=duration + 30)
    return load(args.out)


def load(path):
    """Load a telem_record npz sorted by robot time, duplicates removed.
    Returns (t_robot, getter) where getter(name) returns that column."""
    d = np.load(path, allow_pickle=True)
    cols = list(d["columns"])
    a = np.array(d["data"], float)
    if len(a) == 0:
        raise SystemExit(f"{path}: no telemetry recorded (is the extended telemetry DIP switch on?)")
    t = a[:, cols.index("t_robot")]
    o = np.argsort(t)
    a, t = a[o], t[o]
    t, i = np.unique(t, return_index=True)
    a = a[i]
    return t, (lambda k: a[:, cols.index(k)])


# Radio parameter ids and layouts
FRICTION_MODEL = 3       # [coulomb_lin_n, coulomb_ang_nm, viscous_lin_n_per_mps, viscous_ang_nm_per_radps]
EFFICIENCY = 4           # [lin_ratio, ang_ratio]
EKF_MEASUREMENT_STD = 6  # [vision_lin_m, vision_ang_rad, zupt_mps]
DEBUG_CONTROL_STAGE_BYPASS_BIT_MASK = 28  # [mask_bits], stage-test firmware only


def set_friction(robot, values):
    """Set a 'coulomb_lin,coulomb_ang,viscous_lin,viscous_ang,eff_lin,eff_ang' candidate:
    the first four as FRICTION_MODEL, the last two as EFFICIENCY."""
    v = [x.strip() for x in str(values).split(",")]
    if len(v) != 6:
        raise SystemExit(f"friction candidate '{values}' needs 6 values")
    return set_param(robot, FRICTION_MODEL, ",".join(v[:4])) and set_param(robot, EFFICIENCY, ",".join(v[4:]))


def wheels(g, field):
    return np.stack([g(f"{field}{i}") for i in range(4)], 1)


def set_param(robot, pid, values):
    """Set a firmware radio parameter (live, until the next reboot). values: 'a,b,...'
    The service reply can be lost on the radio even when the write was applied, so a
    timed-out or failed call is checked by reading the parameter back."""
    want = [float(v) for v in str(values).split(",")]
    for _ in range(10):
        try:
            r = subprocess.run(["ros2", "service", "call", "/set_firmware_param",
                                "ateam_msgs/srv/SetFirmwareParameter",
                                f"{{robot_id: {robot}, parameter_id: {pid}, data: [{values}]}}"],
                               capture_output=True, text=True, timeout=30)
            if "success=True" in r.stdout:
                return True
        except subprocess.TimeoutExpired:
            pass
        got = get_param(robot, pid, tries=2)
        if got is not None and len(got) == len(want) and np.allclose(got, want, rtol=1e-4, atol=1e-6):
            return True
        time.sleep(1.0)
    return False


def get_param(robot, pid, tries=10):
    for _ in range(tries):
        try:
            r = subprocess.run(["ros2", "service", "call", "/get_firmware_param",
                                "ateam_msgs/srv/GetFirmwareParameter",
                                f"{{robot_id: {robot}, parameter_id: {pid}}}"],
                               capture_output=True, text=True, timeout=30)
        except subprocess.TimeoutExpired:
            continue
        if "success=True" in r.stdout:
            inside = r.stdout.split("data=[", 1)[1].split("]", 1)[0]
            return [float(x) for x in inside.split(",") if x.strip()]
        time.sleep(1.0)
    return None


def move_tracking(npz):
    """Trajectory-vs-estimate tracking of a small_move_test log while moving:
    (XY rms mm, heading rms deg, time to within 5 mm of each target (s) list)."""
    a = np.array([np.asarray(r, float)[:39] for r in np.load(npz, allow_pickle=True)["data"]])
    t = a[:, 38]
    ok = ~np.isnan(a[:, 25])
    mv = ok & (np.linalg.norm(a[:, 19:21], axis=1) > 0.02)
    e = np.hypot(a[mv, 16] - a[mv, 1], a[mv, 17] - a[mv, 2]) * 1e3
    h = np.degrees(np.remainder(a[mv, 18] - a[mv, 3] + np.pi, 2 * np.pi) - np.pi)
    reach = []
    ch = np.where(ok[1:] & ok[:-1] & np.any(np.abs(np.diff(a[:, 25:28], axis=0)) > 1e-6, axis=1))[0] + 1
    for c in ch:
        q = (t >= t[c]) & (t < t[c] + 2.5)
        d = np.hypot(a[q, 1] - a[c, 25], a[q, 2] - a[c, 26])
        reach.append(float(t[q][np.argmax(d < 0.005)] - t[c]) if (d < 0.005).any() else float("nan"))
    return float(np.sqrt((e ** 2).mean())), float(np.sqrt((h ** 2).mean())), reach


MOVE_SET = ((0.2, 0.0, 0.0), (0.0, 0.2, 0.0), (0.15, 0.15, 90.0))


def run_move_set(args, repeats=1):
    """Runs the forward / sideways / diagonal+90 move pairs; returns mean tracking
    (XY rms mm, heading rms deg, mean time-to-5 mm s) over them."""
    data = CONTROLS_ROOT / "analysis/data/small_move"
    xy, hd, reach = [], [], []
    for _ in range(repeats):
        for dx, dy, dth in MOVE_SET:
            before = set(data.glob("*.npz")) if data.exists() else set()
            res = subprocess.run(move(args, dx, dy, dth), capture_output=True, text=True, timeout=120,
                                 cwd=CONTROLS_ROOT)
            new = sorted(set(data.glob("*.npz")) - before)
            empty = not new or len(np.load(new[-1], allow_pickle=True)["data"]) < 50
            if "TRIP" in res.stdout + res.stderr or empty:
                print(f"    move ({dx}, {dy}, {dth}) tripped or got no telemetry (bridge running?); skipped")
                continue
            x, h, r = move_tracking(new[-1])
            xy.append(x)
            hd.append(h)
            reach += r
    if not xy:
        return float("nan"), float("nan"), float("nan")
    return float(np.mean(xy)), float(np.mean(hd)), float(np.nanmean(reach))


def validate(args, setter, candidates, label):
    """A/B candidate values on the move set. setter(robot, values) sets one candidate."""
    print(f"\nvalidating {label} on the move set (lower is better):")
    for c in candidates:
        if not setter(args.robot, c):
            print(f"  {c}: could not set {label}")
            continue
        xy, hd, reach = run_move_set(args, repeats=args.repeats)
        print(f"  {label} = {c:24s}: XY track rms {xy:5.1f} mm, heading {hd:4.2f} deg, reach 5 mm in {reach:.2f} s")
    print("  (reflash or reboot the robot to restore the compiled values)")
