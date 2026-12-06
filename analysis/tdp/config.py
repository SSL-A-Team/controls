"""Robot / stack configuration for the TDP experiments: radio parameters, the bridge's
wheel velocity loop, and the kenobi field-test play.

Radio parameters are live until the robot reboots. Run in a ROS-sourced shell.

    python3 analysis/tdp/config.py show -r 2                      # current vs compiled values
    python3 analysis/tdp/config.py set -r 2 FB_POS_LINEAR 8,2,0.01 # by name or numeric id
    python3 analysis/tdp/config.py bypass -r 2 ACCEL_FF ROT_COMP  # stage-test builds: stage bypass mask
    python3 analysis/tdp/config.py bypass -r 2                    # clear it
    python3 analysis/tdp/config.py friction-off -r 2              # E3: zero friction FF (keep efficiency)
    python3 analysis/tdp/config.py defaults -r 2                  # restore every compiled value
    python3 analysis/tdp/config.py wheel-loop on|off              # bridge: controls_enabled.wheel_vel
    python3 analysis/tdp/config.py play TdpMotionPlay             # kenobi play override ("" clears it)
    python3 analysis/tdp/config.py play-params pattern=star accel=3 star_directions=12
    python3 analysis/tdp/config.py play-params --show
    python3 analysis/tdp/config.py snapshot -r 2 3 --out params.json   # everything, as JSON (bag.sh does this)
    eval "$(python3 analysis/tdp/config.py area patch)"   # test area: TDP_AREA/TDP_HOME/TDP_HEADING + play
    python3 analysis/tdp/config.py area                   # list areas (areas.json)
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import time
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "calibration"))
from common import get_param, set_param  # noqa: E402

# Radio parameter ids (software-communication robot_parameters.h, controls-simplify).
# Model-search used other ids (friction 6, pose FB 15/16, wheel loop 17, FF cap 18, slip 19);
# its recordings' params_*.json carry the old names.
FRICTION = 5        # PHYS_FRICTION_MODEL: coulomb_xy, viscous_xy, coulomb_w, viscous_w, eff_xy, eff_w
FB_POS_LINEAR = 6   # K (1/s), MAX (m/s), anti-jitter (m)
FB_POS_ANGULAR = 7  # K (1/s), MAX (rad/s), anti-jitter (rad), rate K
STAGE_BYPASS = 10   # stage-test builds only (the FF_WHEEL_SLIP_COMP id); rejected otherwise

# id: (name, compiled default) -- controller_params.rs / ateam-controls defaults.rs.
# FB_WHEEL_VEL (8) and FF_WHEEL_CURRENT_LIMIT (9) still exist in the header but the firmware
# ignores them: the wheel loop and current clamps are compiled in.
PARAMS = {
    FRICTION: ("PHYS_FRICTION_MODEL", [3.97, 0.0, 0.097, 0.0, 0.72, 0.72]),
    FB_POS_LINEAR: ("FB_POS_LINEAR", [8.0, 2.0, 0.01]),
    FB_POS_ANGULAR: ("FB_POS_ANGULAR", [8.0, 8.0, 0.01, 2.0]),
}
# present only on stage-test builds: read/restored when the robot answers, otherwise skipped
OPTIONAL_PARAMS = {STAGE_BYPASS: ("STAGE_BYPASS", [0.0])}
ALL_PARAMS = {**PARAMS, **OPTIONAL_PARAMS}
BY_NAME = {name: pid for pid, (name, _) in ALL_PARAMS.items()}

# control_context.rs stage_bypass bits
BYPASS_BITS = {"ENC_MODEL": 1, "ACCEL_FF": 2, "FRICTION_FF": 4, "ROT_COMP": 8, "XY_FB": 16,
               "W_FB": 32, "ANTI_JITTER": 64, "SLOPE_LIMIT": 128}


def bypass_mask(names):
    """Stage names (or a number) -> bypass mask value."""
    mask = 0
    for n in names:
        if n.isdigit():
            mask |= int(n)
        elif n.upper() in BYPASS_BITS:
            mask |= BYPASS_BITS[n.upper()]
        else:
            raise SystemExit(f"unknown stage {n}; known: {', '.join(BYPASS_BITS)}")
    return mask

KENOBI = "/kenobi_node"
PLAY_NS = "stp_parameters.TdpMotionPlay"
# kenobi declares these with fixed types; ros2 param set rejects "3" for a double
PLAY_PARAM_TYPES = {
    "pattern": str, "robot_id": int, "accel": float, "vel": float, "ang_accel": float,
    "ang_vel": float, "heading_deg": float, "star_directions": int, "star_radius_m": float,
    "cycles": int, "dwell_s": float, "margin_m": float, "arrive_tol_m": float,
    "arrive_timeout_s": float, "abort_speed_mps": float, "fallback_field_length_m": float,
    "fallback_field_width_m": float, "fallback_defense_depth_m": float,
    "area": str, "area_center_x_m": float, "area_center_y_m": float, "area_length_m": float,
    "area_width_m": float, "area_yaw_deg": float, "avoid_defense_areas": bool,
}
AREAS = HERE / "areas.json"


def fmt(values):
    return ",".join(f"{v:g}" for v in values)


def resolve(name_or_id):
    if name_or_id.isdigit():
        return int(name_or_id)
    if name_or_id.upper() in BY_NAME:
        return BY_NAME[name_or_id.upper()]
    raise SystemExit(f"unknown parameter {name_or_id}; known: {', '.join(BY_NAME)}")


def run(cmd):
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
    out = (r.stdout + r.stderr).strip()
    if r.returncode != 0:
        raise SystemExit(f"failed: {' '.join(cmd)}\n{out}")
    return out


def cmd_show(args):
    for pid, (name, default) in ALL_PARAMS.items():
        cur = get_param(args.robot, pid, tries=2 if pid in OPTIONAL_PARAMS else 10)
        if cur is None and pid in OPTIONAL_PARAMS:
            print(f"{pid:3d} {name:24s} n/a (not a stage-test build)")
            continue
        flag = "" if cur is not None and len(cur) == len(default) and all(
            abs(a - b) < 1e-4 for a, b in zip(cur, default)) else "   <-- differs from compiled"
        print(f"{pid:3d} {name:24s} {fmt(cur) if cur else 'n/a':28s} (compiled {fmt(default)}){flag}")
    try:
        print(f"bridge controls_enabled.wheel_vel: {run(['ros2', 'param', 'get', '/radio_bridge', 'controls_enabled.wheel_vel'])}")
    except SystemExit as e:
        print(f"bridge controls_enabled.wheel_vel: unknown ({e})")


def cmd_set(args):
    pid = resolve(args.param)
    ok = set_param(args.robot, pid, args.values)
    print(f"{ALL_PARAMS.get(pid, (str(pid),))[0]} = {args.values}: {'ok' if ok else 'FAILED'}")
    if not ok:
        raise SystemExit(1)


def cmd_defaults(args):
    bad = [name for pid, (name, d) in PARAMS.items() if not set_param(args.robot, pid, fmt(d))]
    for pid, (name, d) in OPTIONAL_PARAMS.items():
        if get_param(args.robot, pid, tries=2) is not None and not set_param(args.robot, pid, fmt(d)):
            bad.append(name)
    print("restored compiled values" + (f"; FAILED: {bad} (reboot the robot)" if bad else ""))
    if bad:
        raise SystemExit(1)


def cmd_friction_off(args):
    d = PARAMS[FRICTION][1]
    vals = fmt([0, 0, 0, 0, d[4], d[5]])
    ok = set_param(args.robot, FRICTION, vals)
    print(f"PHYS_FRICTION_MODEL = {vals}: {'ok' if ok else 'FAILED'}  (restore: config.py defaults -r {args.robot})")


def cmd_bypass(args):
    mask = bypass_mask(args.stages)
    ok = set_param(args.robot, STAGE_BYPASS, str(mask))
    names = [n for n, b in BYPASS_BITS.items() if mask & b] or ["none"]
    print(f"STAGE_BYPASS = {mask} ({' '.join(names)}): {'ok' if ok else 'FAILED (stage-test build flashed?)'}")
    if not ok:
        raise SystemExit(1)


def cmd_wheel_loop(args):
    val = "true" if args.state == "on" else "false"
    print(run(["ros2", "param", "set", "/radio_bridge", "controls_enabled.wheel_vel", val]))


def cmd_play(args):
    print(run(["ros2", "service", "call", f"{KENOBI}/set_override_play", "ateam_msgs/srv/SetOverridePlay",
               f"{{play_name: '{args.name}'}}"]).splitlines()[-1])
    if args.name:
        print("the play reads its parameters when selected: change them first, or re-select it")


def cmd_play_params(args):
    if args.show or not args.assignments:
        for key in PLAY_PARAM_TYPES:
            try:
                print(f"{key:26s} {run(['ros2', 'param', 'get', KENOBI, f'{PLAY_NS}.{key}'])}")
            except SystemExit:
                print(f"{key:26s} (not available: is kenobi running this branch?)")
        return
    for a in args.assignments:
        key, _, val = a.partition("=")
        if key not in PLAY_PARAM_TYPES:
            raise SystemExit(f"unknown play parameter {key}; known: {', '.join(PLAY_PARAM_TYPES)}")
        typ = PLAY_PARAM_TYPES[key]
        if typ is bool:
            val = "true" if val.lower() in ("1", "true", "yes", "on") else "false"
        else:
            val = repr(float(val)) if typ is float else str(int(float(val))) if typ is int else val
        print(f"{key} = {val}: {run(['ros2', 'param', 'set', KENOBI, f'{PLAY_NS}.{key}', val])}")
    print("re-select the play (config.py play TdpMotionPlay) for the new values to take effect")


def try_run(cmd):
    try:
        return run(cmd).splitlines()[-1]
    except (SystemExit, subprocess.TimeoutExpired, FileNotFoundError) as e:
        return None


def dump_params(node):
    """All ROS parameters of a node in one call (ros2 param dump prints YAML)."""
    import yaml
    out = run(["ros2", "param", "dump", node])
    return next(iter(yaml.safe_load(out).values()))["ros__parameters"]


def cmd_snapshot(args):
    """Firmware radio params are not ROS params, so /parameter_events in a bag never sees
    them: record them (and the stack's settings) explicitly."""
    snap = {"time": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "unix_time": time.time(), "robots": {}}
    # --no-daemon: a freshly started ROS 2 daemon can still be discovering and miss nodes.
    # Discovery is still flaky (a 2 s listing sometimes misses running nodes), so retry
    # until the bridge shows up.
    nodes = []
    for _ in range(4):
        try:
            nodes = run(["ros2", "node", "list", "--no-daemon", "--spin-time", "2"]).split()
        except (SystemExit, subprocess.TimeoutExpired):
            nodes = []
        if "/radio_bridge" in nodes:
            break
    bridge_up = "/radio_bridge" in nodes  # get_param retries ~10 s per call: skip without it
    for robot in args.robots:
        vals = {name: (get_param(robot, pid) if bridge_up else None) for pid, (name, _) in PARAMS.items()}
        for pid, (name, _) in OPTIONAL_PARAMS.items():  # absent (not null) on non-stage builds
            if bridge_up and (v := get_param(robot, pid, tries=2)) is not None:
                vals[name] = v
        snap["robots"][str(robot)] = vals
    snap["compiled_defaults"] = {name: d for name, d in PARAMS.values()}
    snap["param_ids"] = {name: pid for pid, (name, _) in ALL_PARAMS.items()}
    snap["radio_bridge_params"] = dump_params("/radio_bridge") if bridge_up else None
    snap["kenobi_play_params"] = None
    if KENOBI in nodes:
        stp = dump_params(KENOBI).get("stp_parameters", {})
        snap["kenobi_play_params"] = stp.get("TdpMotionPlay")
    snap["nodes"] = nodes
    if not bridge_up:
        snap["note"] = "radio bridge not running: firmware parameters not read"
    text = json.dumps(snap, indent=1)
    if args.out:
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(text)
        missing = [r for r, ps in snap["robots"].items() if any(v is None for v in ps.values())]
        print(f"wrote {args.out}" + (f" (robots {missing} did not answer)" if missing else ""))
    else:
        print(text)


def cmd_area(args):
    """Select a test area: print shell exports (stdout) and set the play's area (if kenobi runs)."""
    areas = {k: v for k, v in json.loads(AREAS.read_text()).items() if not k.startswith("_")}
    if not args.name:
        for name, a in areas.items():
            dims = "TODO" if a["length_m"] is None else f"{a['length_m']} x {a['width_m']} m at ({a['center_x_m']}, {a['center_y_m']})"
            print(f"{name:8s} {dims:34s} {a.get('note', '')}")
        return
    if args.name not in areas:
        raise SystemExit(f"unknown area {args.name}; known: {', '.join(areas)}")
    a = areas[args.name]
    keys = ("center_x_m", "center_y_m", "length_m", "width_m", "yaw_deg", "heading_deg")
    if any(a.get(k) is None for k in keys):
        raise SystemExit(f"area '{args.name}' is incomplete in {AREAS}: {a.get('note', '')}")
    cx, cy, length, width, yaw, heading = (float(a[k]) for k in keys)
    hdg = math.radians(heading)
    print(f"export TDP_AREA={cx:g},{cy:g},{length:g},{width:g},{yaw:g}")
    print(f"export TDP_HOME={cx:g},{cy:g},{hdg:.4f}")
    print(f"export TDP_HEADING={hdg:.4f}")
    if args.max_speed:
        print(f"export TDP_MAX_SPEED={args.max_speed:g}")
    log = lambda m: print(m, file=sys.stderr)  # noqa: E731
    log(f"area {args.name}: {length:g} x {width:g} m at ({cx:g}, {cy:g}), yaw {yaw:g} deg; home heading {heading:g} deg")
    if args.no_play:
        return
    play = {"area": "field"} if args.name == "field" else {
        "area": "custom", "area_center_x_m": cx, "area_center_y_m": cy, "area_length_m": length,
        "area_width_m": width, "area_yaw_deg": yaw}
    try:
        for k, v in play.items():
            run(["ros2", "param", "set", KENOBI, f"{PLAY_NS}.{k}", v if isinstance(v, str) else repr(float(v))])
        log("kenobi play area set (re-select the play to apply)")
    except SystemExit as e:
        log(f"kenobi play area not set (is kenobi running?): {str(e).splitlines()[0]}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("show", "defaults", "friction-off"):
        p = sub.add_parser(name)
        p.add_argument("-r", "--robot", type=int, default=2)
    p = sub.add_parser("set")
    p.add_argument("-r", "--robot", type=int, default=2)
    p.add_argument("param", help="name (e.g. FB_POS_LINEAR) or id")
    p.add_argument("values", help="comma separated, e.g. 8,2,0.01")
    p = sub.add_parser("bypass")
    p.add_argument("-r", "--robot", type=int, default=2)
    p.add_argument("stages", nargs="*", help=f"stages to bypass ({', '.join(BYPASS_BITS)}) or a number; none clears")
    p = sub.add_parser("wheel-loop")
    p.add_argument("state", choices=("on", "off"))
    p = sub.add_parser("play")
    p.add_argument("name", nargs="?", default="", help="play name; omit to clear the override")
    p = sub.add_parser("area")
    p.add_argument("name", nargs="?", help="area from areas.json (omit to list)")
    p.add_argument("--max-speed", type=float, help="also export TDP_MAX_SPEED (m/s) for the test monitor")
    p.add_argument("--no-play", action="store_true", help="only print the exports")
    p = sub.add_parser("snapshot")
    p.add_argument("-r", "--robots", type=int, nargs="+", default=[2])
    p.add_argument("--out")
    p = sub.add_parser("play-params")
    p.add_argument("assignments", nargs="*", help="key=value")
    p.add_argument("--show", action="store_true")
    args = ap.parse_args()
    {"show": cmd_show, "set": cmd_set, "defaults": cmd_defaults, "friction-off": cmd_friction_off,
     "bypass": cmd_bypass, "wheel-loop": cmd_wheel_loop, "play": cmd_play, "play-params": cmd_play_params,
     "snapshot": cmd_snapshot, "area": cmd_area}[args.cmd](args)


if __name__ == "__main__":
    main()
