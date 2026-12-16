"""Per-robot: longest straight legs the test area allows, as fast as they go, in every
robot-frame direction (straightaways).

Complements star_profile.py: a star's spokes start at the center, so on a small area they are
at most half the short side and the robot never gets near its top speed. Here every leg runs
corner to corner along a diagonal of the area (shrunk by --margin), the longest straight line
that fits, with a speed limit (--vmax) above what the leg allows, so the planned profile is
accelerate-then-brake and peaks at sqrt(amax * length).

The area defaults to the vision field from ROS (/field), untethered (TDP_AREA): no heading
limit, and a safety trip actively brakes before turning the motors off.

Each move is a small_move_test out-and-back: drive to corner A at the heading that makes the
A -> B travel direction --directions[k] in the robot frame (gently, at the --approach-* limits,
then settle there), hold, run A -> B at --amax, dwell, run B -> A (the opposite robot-frame
direction), dwell. Every direction runs on both diagonals and in both
field senses (A -> B and B -> A), so a robot-frame effect (wheel geometry) can be told apart
from a field-frame one (carpet nap, slope). --shuffle randomizes the move order per trial.

--amax and --trials loop over several recordings, named
r{robot}_{DDMMMYYYY}_straight{trial}_amax{30}_v{40}{_config}{suffix}.npz in --out-dir, with the
run metadata (area, segments, moves) and per-move log. Analyze them with star_profile.py
--fit-files (same leg metrics: achieved / planned acceleration and braking, peak speed,
cross-track and heading deviation, overshoot, current limiting, per direction).

    python3 analysis/calibration/straightaway.py -r 2 --amax 2 3 4 --trials 5 --shuffle \\
        --out-dir 'analysis/data/capture_{date}/straight' --record-only --resume --no-pause
    python3 analysis/calibration/straightaway.py -r 2 --amax 3 --dry-run        # plan only
    python3 analysis/calibration/star_profile.py --fit-files 'analysis/data/capture_*/straight/r*.npz'
"""

from __future__ import annotations

import argparse
import math
import os
import random
import sys
import time
from pathlib import Path

sys.path.insert(0, os.path.dirname(__file__))
from common import add_common_args, record_moves, resolve_area, save_recording, test_cmd  # noqa: E402
import star_profile as sp  # noqa: E402


def segments(area, margin):
    """The two diagonals of the area shrunk by margin: [(ax, ay, bx, by), ...] (field frame)."""
    cx, cy, length, width = (float(v) for v in area.split(",")[:4])
    yaw = math.radians(float(area.split(",")[4])) if len(area.split(",")) > 4 else 0.0
    hl, hw = length / 2.0 - margin, width / 2.0 - margin
    if hl <= 0.05 or hw <= 0.05:
        raise SystemExit(f"--margin {margin} m leaves no room in the {length:.2f} x {width:.2f} m area")
    c, s = math.cos(yaw), math.sin(yaw)
    pt = lambda lx, ly: (cx + c * lx - s * ly, cy + s * lx + c * ly)  # noqa: E731
    return [(*pt(-hl, -hw), *pt(hl, hw)), (*pt(-hl, hw), *pt(hl, -hw))]


def moves(args, trial):
    """(segment index, robot-frame direction of A -> B, start x, y, heading, dx, dy) per move:
    each direction on each diagonal, traversed from either end (field sense)."""
    dirs = [args.dir_offset_deg + 360.0 * k / args.directions for k in range(args.directions)]
    out = []
    for i, (ax, ay, bx, by) in enumerate(args.segments):
        for d in dirs:
            for (x0, y0, x1, y1) in ((ax, ay, bx, by), (bx, by, ax, ay)):
                if not args.both_senses and (x0, y0) != (ax, ay):
                    continue
                phi = math.atan2(y1 - y0, x1 - x0)
                th = math.remainder(phi - math.radians(d), 2 * math.pi)
                out.append((i, d % 360.0, x0, y0, th, x1 - x0, y1 - y0))
    if args.shuffle:
        random.Random(trial).shuffle(out)
    return out[:args.moves] if args.moves else out


def leg_length(args):
    ax, ay, bx, by = args.segments[0]
    return math.hypot(bx - ax, by - ay)


def planned_runs(args, date):
    out = Path(args.out_dir.replace("{date}", date)) if args.out_dir else None
    if out is None and (args.trials > 1 or len(args.amax) > 1):
        raise SystemExit("several --amax or --trials need --out-dir")
    cfg = f"_{args.config}" if args.config else ""
    return [(n, a, (out / f"r{args.robot}_{date}_straight{n}_amax{round(a * 10):02d}_v{round(args.vmax * 10):02d}"
                    f"{cfg}{args.suffix}.npz") if out else Path(args.out))
            for n in range(1, args.trials + 1) for a in args.amax]


def record_run(args, trial, amax, path, date):
    mv = moves(args, trial)
    cmds = [test_cmd("small_move_test", args, f"--home={x:.4f},{y:.4f},{th:.4f}", "--dx", f"{dx:.4f}",
                     "--dy", f"{dy:.4f}", "--dtheta-deg", args.dtheta_deg, "--amax", amax,
                     "--alphamax", args.alphamax, "--vmax", args.vmax, "--wmax", args.wmax,
                     "--cycles", 1, "--hold", args.dwell,
                     "--approach-amax", args.approach_amax, "--approach-vmax", args.approach_vmax,
                     "--approach-wmax", args.approach_wmax, "--approach-alphamax", args.approach_alphamax)
            for _, _, x, y, th, dx, dy in mv]
    rows, columns, log = record_moves(args, cmds, retries=args.retries)
    if any(e["code"] == 1 for e in log):
        raise SystemExit(f"move refused ({log[-1]['reason']}): check --area / --margin and the robot position")
    if len(rows) == 0:
        print("  nothing recorded; not saved")
        return "dropout"
    done = sp.spokes_done(log)
    meta = dict(kind="straightaway", robot=args.robot, trial=trial, amax=amax, vmax=args.vmax, date=date,
                home=f"{mv[0][2]},{mv[0][3]},{mv[0][4]}", heading_ref=args.heading_ref,
                area=os.environ.get("TDP_AREA", ""), margin=args.margin, suffix=args.suffix, config=args.config,
                radius=leg_length(args), segments=[list(s) for s in args.segments],
                directions_deg=sorted({m[1] for m in mv}),
                moves=[dict(segment=m[0], dir_deg=m[1], home=[m[2], m[3], m[4]], dx=m[5], dy=m[6]) for m in mv],
                approach=dict(amax=args.approach_amax, vmax=args.approach_vmax, wmax=args.approach_wmax,
                              alphamax=args.approach_alphamax),
                dwell=args.dwell, dtheta_deg=args.dtheta_deg, n_moves=len(cmds), complete=done == len(cmds), mass=args.mass,
                recorded=time.strftime("%Y-%m-%dT%H:%M:%S"))
    path.parent.mkdir(parents=True, exist_ok=True)
    save_recording(path, rows, columns, log, meta)
    print(f"  saved {len(rows)} rows, {done}/{len(cmds)} moves -> {path}")
    if done == len(cmds):
        return "ok"
    return "dropout" if all(e["reason"] in ("", "vision stale") for e in log) else "tripped"


def main():
    class Formatter(argparse.RawDescriptionHelpFormatter, argparse.ArgumentDefaultsHelpFormatter):
        pass

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=Formatter)
    add_common_args(ap, pose_required=False, amax_nargs="+")
    ap.set_defaults(heading_ref=0.0)
    ap.add_argument("--area", type=str, default="ros",
                    help="'ros' (vision field from /field) or 'cx,cy,length,width[,yaw_deg]'")
    ap.add_argument("--margin", type=float, default=0.15,
                    help="distance the leg ends keep from the area edge (m); the trip is at the edge")
    ap.add_argument("--vmax", type=float, default=4.0,
                    help="speed limit (m/s); above sqrt(amax * length) the legs never cruise")
    ap.add_argument("--wmax", type=float, default=3.0, help="angular speed limit of the repositioning (rad/s)")
    ap.add_argument("--alphamax", type=float, default=10.0, help="angular acceleration limit (rad/s^2)")
    ap.add_argument("--directions", type=int, default=8, help="robot-frame directions, evenly spaced")
    ap.add_argument("--dir-offset-deg", type=float, default=0.0, help="robot-frame direction of the first one")
    ap.add_argument("--no-both-senses", dest="both_senses", action="store_false",
                    help="run each diagonal from one end only (halves the moves; robot and field direction "
                         "are then confounded)")
    ap.add_argument("--shuffle", action="store_true", help="randomize the move order per trial")
    ap.add_argument("--moves", type=int, default=0, help="run only the first N moves (0 = all)")
    ap.add_argument("--dtheta-deg", type=float, default=0.0,
                    help="turn (deg, < 180) during each leg: translate while rotating (back legs turn back)")
    ap.add_argument("--dwell", type=float, default=1.0, help="hold at each end (s)")
    ap.add_argument("--approach-amax", type=float, default=1.5,
                    help="accel limit (m/s^2) of the repositioning to each move's start corner (not test data)")
    ap.add_argument("--approach-vmax", type=float, default=1.0, help="speed limit of the repositioning (m/s)")
    ap.add_argument("--approach-wmax", type=float, default=1.5, help="angular speed limit of the repositioning (rad/s)")
    ap.add_argument("--approach-alphamax", type=float, default=3.0, help="angular accel limit of the repositioning")
    ap.add_argument("--trials", type=int, default=1)
    ap.add_argument("--out-dir", type=str, default=None, help="directory for named recordings ({date} = DDMMMYYYY)")
    ap.add_argument("--suffix", type=str, default="")
    ap.add_argument("--config", type=str, default="", help="firmware config label (file name and metadata)")
    ap.add_argument("--abort-speed", type=float, default=3.5, help="KF speed that trips (m/s, TDP_MAX_SPEED)")
    ap.add_argument("--abort-gyro", type=float, default=None, help="gyro trip (rad/s, TDP_MAX_GYRO; default 4)")
    ap.add_argument("--retries", type=int, default=2, help="re-runs of a move that trips on stale vision")
    ap.add_argument("--dry-run", action="store_true", help="print the plan without moving the robot")
    ap.add_argument("--record-only", action="store_true", help="skip the per-recording analysis")
    ap.add_argument("--resume", action="store_true", help="skip complete recordings in --out-dir")
    ap.add_argument("--no-pause", action="store_true", help="do not wait for Enter between recordings")
    ap.add_argument("--mass", type=float, default=None, help="robot mass for the model (kg)")
    args = ap.parse_args()
    model = sp.Model(sp.FF_LIMIT_A, MASS=args.mass)
    if args.mass is None:
        args.mass = model.p["MASS"]

    args.area = resolve_area(args.area)
    if args.area is None:
        raise SystemExit("straightaways need an area (--area ros or explicit)")
    os.environ["TDP_AREA"] = args.area
    os.environ["TDP_MAX_SPEED"] = str(args.abort_speed)
    if args.abort_gyro is not None:
        os.environ["TDP_MAX_GYRO"] = str(args.abort_gyro)
    args.segments = segments(args.area, args.margin)
    D = leg_length(args)
    date = time.strftime("%d%b%Y").upper()
    runs = planned_runs(args, date)
    n = len(moves(args, 1))
    print(f"legs {D:.3f} m (diagonals, margin {args.margin} m), {n} moves per recording "
          f"({args.directions} directions x 2 diagonals{' x 2 senses' if args.both_senses else ''})")
    for a in args.amax:
        peak = min(args.vmax, math.sqrt(a * D))
        stop = peak ** 2 / (2 * a)
        print(f"  amax {a}: peak {peak:.2f} m/s, braking {stop:.2f} m"
              + ("  WARNING: near the speed trip" if peak > 0.9 * args.abort_speed else ""))
    if args.dry_run:
        for trial, a, path in runs:
            print(f"  trial {trial} amax {a} -> {path}")
        for i, d, x, y, th, dx, dy in moves(args, 1):
            print(f"    diag {i} dir {d:5.1f} deg: from ({x:+.3f}, {y:+.3f}) heading {math.degrees(th):+6.1f} deg, "
                  f"to ({x + dx:+.3f}, {y + dy:+.3f})")
        return

    made = []
    for k, (trial, a, path) in enumerate(runs):
        if args.resume and sp.is_complete(path):
            print(f"=== trial {trial} amax {a}: {path.name} complete, skipped")
            continue
        auto = 1
        while True:
            print(f"=== r{args.robot} trial {trial} amax {a}  ({k + 1}/{len(runs)})")
            status = record_run(args, trial, a, path, date)
            if status == "ok":
                break
            if args.no_pause and status == "dropout" and auto:
                auto -= 1
                print("  incomplete (lost vision or telemetry); re-running once")
                continue
            ans = sp.ask("  safety trip: [r]e-run, [s]kip, [q]uit (default)? " if status == "tripped"
                         else "  incomplete: [r]e-run (default), [s]kip, [q]uit? ", "q" if status == "tripped" else "r")
            if ans.startswith("q"):
                return
            if ans.startswith("s"):
                break
        if path.exists():
            made.append(path)
            if not args.record_only:
                sp.report([str(path)], model, stats_detail=False)
        if k + 1 < len(runs) and not args.no_pause:
            if sp.ask("Enter to continue, q to quit ").startswith("q"):
                break
    if made and not args.record_only and len(made) > 1:
        sp.report([str(p) for p in made], model)


if __name__ == "__main__":
    main()
