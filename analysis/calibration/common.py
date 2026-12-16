"""Shared helpers for the calibration scripts: record extended telemetry while running
the ros_scripts motion tests, load recordings, robot geometry."""

from __future__ import annotations

import json
import math
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

ROS_SCRIPTS = Path(__file__).resolve().parents[1] / "ros_scripts"
CONTROLS_ROOT = ROS_SCRIPTS.parents[1]  # the tests save to analysis/data/... relative to here

# Robot geometry (ateam-controls defaults.rs): wheel angles, wheel distance, wheel radius
ALPHA, BETA, L, R = math.pi / 6, math.pi / 4, 0.0814, 0.030
# Wheel forces -> local [Fx, Fy, Tz]; M.T / R maps a local velocity to wheel speeds (rad/s)
M = np.array([[-math.cos(ALPHA), -math.cos(BETA), math.cos(BETA), math.cos(ALPHA)],
              [math.sin(ALPHA), -math.sin(BETA), -math.sin(BETA), math.sin(ALPHA)],
              [L, L, L, L]])


def add_common_args(ap, pose_required=True, amax_nargs=None):
    ap.add_argument("-r", "--robot", type=int, default=2, help="robot id")
    ap.add_argument("--home", type=str, required=pose_required,
                    help="absolute home position 'x,y,theta', or 'center' (area center at --heading-ref) where supported")
    ap.add_argument("--heading-ref", type=float, required=pose_required,
                    help="absolute heading (rad) the tests' +/-95 deg limit is measured from")
    ap.add_argument("--out", type=str, default="/tmp/calib.npz", help="telemetry recording path")
    ap.add_argument("--amax", type=float, nargs=amax_nargs, default=[3.0] if amax_nargs else 3.0,
                    help="linear accel limit of the test moves (m/s^2); lower it if the wheels slip on the floor")


def field_area(timeout=10.0):
    """The vision field from ROS (/field, latched by the field manager) as the TDP_AREA
    string 'cx,cy,length,width,yaw_deg': the field-line rectangle, so the robot center is
    kept inside the lines (the boundary strip is not assumed to be seen or safe)."""
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from ateam_msgs.msg import FieldInfo

    own = not rclpy.ok()
    if own:
        rclpy.init()
    node = rclpy.create_node("field_area_probe")
    got = []
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(FieldInfo, "/field", got.append, qos)
    end = time.monotonic() + timeout
    try:
        while not got and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        if own:
            rclpy.shutdown()
    if not got:
        raise SystemExit(f"no /field message in {timeout:.0f} s (is the bringup running and vision sending geometry?)")
    f = got[0]
    pts = np.array([(p.x, p.y) for p in f.field_corners.points])
    if len(pts) >= 4:
        (x0, y0), (x1, y1) = pts.min(0), pts.max(0)
    else:
        x0, x1, y0, y1 = -f.field_length / 2, f.field_length / 2, -f.field_width / 2, f.field_width / 2
    if x1 - x0 <= 0 or y1 - y0 <= 0:
        raise SystemExit(f"/field has no usable size (length {f.field_length}, width {f.field_width})")
    return f"{(x0 + x1) / 2:.4f},{(y0 + y1) / 2:.4f},{x1 - x0:.4f},{y1 - y0:.4f},0"


def resolve_area(spec):
    """--area value -> TDP_AREA string or None: 'ros' reads /field, 'none' is the tether box."""
    if spec is None or spec.strip().lower() in ("none", "tether"):
        return None
    if spec.strip().lower() == "ros":
        area = field_area()
        print(f"area from /field: {area} (cx, cy, length, width, yaw)")
        return area
    return spec


def resolve_home(home, area, heading):
    """--home 'center' -> the area center at the given heading; otherwise unchanged."""
    if home is None or home.strip().lower() != "center":
        return home
    if area is None:
        return f"0,0,{heading}"
    cx, cy = (float(v) for v in area.split(",")[:2])
    return f"{cx:.4f},{cy:.4f},{heading}"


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
        for attempt in range(3):  # retry: a fresh ROS process sometimes never discovers telemetry; brief vision dropouts
            res = subprocess.run(cmd, capture_output=True, text=True, timeout=120, cwd=CONTROLS_ROOT)
            out = (res.stdout + res.stderr).splitlines()
            trip = [l for l in out if "TRIP" in l or "too large" in l or "aborting" in l]
            if trip:
                print("  test stopped:", trip[-1].strip())
            if not any("no telemetry/vision" in l or "vision stale" in l for l in out):
                break
            print(f"  retrying move (attempt {attempt + 2}/3)")
    rec.wait(timeout=duration + 30)
    return load(args.out)


def record_moves(args, cmds, retries=2, record_imu=False):
    """Run move() commands one after another in this process, on one ROS node, while
    recording its ExtendedTelemetry (telem_record rows). One node means one discovery
    wait per recording, and the recording ends with the last move.

    A move that trips on vision staleness is re-run (from home) up to `retries` times;
    any other trip or a refused move stops the recording. Ctrl-C stops the robot and
    returns what was recorded. Returns (rows, columns, log): log has one entry per
    attempt with the move, t_start/t_end (t_host clock), code (0 done, 1 refused,
    2 tripped) and reason. record_imu adds the raw IMU accelerometer columns
    (small_move_test.IMU_COLUMNS) after the telem_record ones."""
    sys.path.insert(0, str(ROS_SCRIPTS))
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    import small_move_test as smt
    from telem_record import COLUMNS

    parse = smt.make_parser().parse_args
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl-C raises here, so the finally still stops the robot
    node = smt.SmallMoveTest(parse(list(map(str, cmds[0][2:]))), record=True, record_imu=record_imu)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    log = []
    try:
        if not smt.wait_for_telemetry(node):
            print(f"  no telemetry with vision from robot {args.robot} in 10 s (bridge running? robot on and seen?)")
        else:
            for cmd in cmds:
                margs = parse(list(map(str, cmd[2:])))
                for attempt in range(retries + 1):
                    t0 = time.monotonic()
                    code, reason = smt.run_move(node, margs, release=False)
                    log.append(dict(dx=margs.dx, dy=margs.dy, dtheta_deg=margs.dtheta_deg, amax=margs.amax,
                                    attempt=attempt + 1, t_start=t0, t_end=time.monotonic(),
                                    code=code, reason=reason or "",
                                    sine_t0=getattr(node, "sine_t0", None)))
                    if code == 0 or reason != "vision stale" or attempt == retries:
                        break
                    print(f"  move ({margs.dx:g}, {margs.dy:g}): vision stale, retrying ({attempt + 2}/{retries + 1}) "
                          "once vision is steady")
                    if not smt.wait_for_fresh_vision(node):
                        print("  no steady vision for 10 s; not retrying")
                        break
                if code != 0:
                    print(f"  move ({margs.dx:g}, {margs.dy:g}) stopped: {reason}")
                    if reason != "vision stale":
                        break
            smt.spin_for(node, 0.5)
    except KeyboardInterrupt:
        print("  interrupted: robot off, saving what was recorded")
    finally:
        node.target = None
        node.stop()
        executor.shutdown()
        spin.join(timeout=1.0)
        node.destroy_node()
        rclpy.shutdown()
    return np.array(node.rows, dtype=float), list(COLUMNS) + (smt.IMU_COLUMNS if record_imu else []), log


def moves_done(log, n_moves):
    """Number of distinct moves in a record_moves log whose last attempt finished."""
    last = {}
    for e in log:
        last[(e["dx"], e["dy"], e["dtheta_deg"])] = e["code"]
    return min(n_moves, sum(1 for c in last.values() if c == 0))


def save_recording(path, rows, columns, log=None, meta=None):
    """telem_record npz (data, columns) plus the record_moves log and run metadata as JSON."""
    np.savez(path, data=np.asarray(rows, dtype=float), columns=np.array(columns),
             moves=np.array(json.dumps(log or [])), meta=np.array(json.dumps(meta or {})))


def read_meta(path):
    """(meta, moves log) of a recording; ({}, []) for older files without them."""
    d = np.load(path, allow_pickle=False)
    meta = json.loads(str(d["meta"])) if "meta" in d.files else {}
    log = json.loads(str(d["moves"])) if "moves" in d.files else []
    return meta, log


class Columns:
    """Column getter of a loaded recording: g("x") is that column, "imu_ax" in g says
    whether the recording has it (older recordings lack later-added columns)."""

    def __init__(self, a, cols):
        self._a, self.names = a, cols

    def __call__(self, k):
        return self._a[:, self.names.index(k)]

    def __contains__(self, k):
        return k in self.names


def load(path):
    """Load a telem_record npz sorted by robot time, duplicates removed.
    Returns (t_robot, getter) where getter(name) returns that column (see Columns)."""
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
    return t, Columns(a, cols)


# Radio parameter ids and layouts (software-communication robot_parameters.h ParameterName)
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
