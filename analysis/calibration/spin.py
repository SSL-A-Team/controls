"""Per-robot: angular acceleration and heading tracking vs commanded angular acceleration
(spin-in-place "long tracks").

The heading counterpart of straightaway.py: from --home (default the ROS field center at heading
0), small_move_test out-and-back turns of +/- --angle deg (the largest turn that does not wrap
through +/-pi, so the planner takes the commanded way round) at --alphamax, with the angular speed
limit --wmax above what the turn allows (peak sqrt(alpha * angle)), so the profile is accelerate
then brake. Each recording runs --pairs out-and-back turns each way (default 2: 4 moves, 8 legs).
The XY position is held at home throughout (its drift is a metric).

Untethered in the ROS field area; TDP_MAX_GYRO raises the gyro trip to --abort-gyro.

Per leg (a run of moving angular trajectory): achieved / planned angular acceleration and braking
(slopes of the gyro rate vs the trajectory rate over the accelerate and brake phases), peak gyro
rate, heading overshoot past the end, time to within 1 deg, XY drift during the turn, max wheel
current setpoint and current saturation.

    python3 analysis/calibration/spin.py -r 2 --alphamax 10 --out-dir 'analysis/data/capture_{date}/spin'
    python3 analysis/calibration/spin.py --analyze /tmp/capture_qa/spin/*.npz
"""

from __future__ import annotations

import argparse
import glob
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
from common import load, read_meta, record_moves, resolve_area, resolve_home, save_recording, test_cmd, wheels  # noqa: E402


def slope(t, y):
    return float(np.polyfit(t, y, 1)[0]) if len(t) >= 3 else math.nan


def legs(t, g, meta):
    """One dict per turn leg of a spin recording."""
    tw = g("traj_vel_w")
    th = np.unwrap(g("th"))
    tpw = np.unwrap(g("traj_pos_w"))
    gyro = g("gyro")
    isp = np.abs(wheels(g, "i_sp"))
    hx, hy = (float(v) for v in str(meta["home"]).split(",")[:2])
    angle = math.radians(float(meta.get("angle_deg", 170)))
    moving = np.abs(tw) > 0.05
    edges = np.flatnonzero(np.diff(np.r_[0, moving.astype(int), 0])).reshape(-1, 2)
    out = []
    for k, (a, b) in enumerate(edges):
        if b - a < 5:
            continue
        turn = tpw[min(b, len(t) - 1)] - tpw[max(a - 1, 0)]
        if abs(turn) < 0.5 * angle:
            continue  # repositioning / settling wiggles
        sgn = math.copysign(1.0, turn)
        tt = t[a:b] - t[a]
        wp = sgn * tw[a:b]
        wm = sgn * gyro[a:b]
        pk = int(np.argmax(wp))
        acc = np.arange(0, pk)
        acc = acc[wp[acc] < 0.9 * wp[pk]]
        dec = np.arange(pk, b - a)
        dec = dec[wp[dec] < 0.9 * wp[pk]]
        a_plan, a_meas = slope(tt[acc], wp[acc]), slope(tt[acc], wm[acc])
        d_plan, d_meas = -slope(tt[dec], wp[dec]), -slope(tt[dec], wm[dec])
        nxt = edges[k + 1][0] if k + 1 < len(edges) else len(t)
        end = tpw[min(b, len(t) - 1)]
        err = sgn * (th[a:nxt] - end)
        r1 = np.flatnonzero(np.abs(err) < math.radians(1.0))
        drift = np.hypot(g("x")[a:nxt] - hx, g("y")[a:nxt] - hy)
        out.append(dict(
            sense="ccw" if sgn > 0 else "cw", turn_deg=math.degrees(abs(turn)), w_plan=float(wp.max()),
            w_peak=float(wm.max()), a_plan=a_plan, a_acc=a_meas, d_plan=d_plan, a_dec=d_meas,
            acc_ratio=a_meas / a_plan if a_plan > 0 else math.nan,
            dec_ratio=d_meas / d_plan if d_plan > 0 else math.nan,
            over_deg=float(math.degrees(max(0.0, err.max()))), t1_s=float(tt[-1] if not len(r1) else (t[a + r1[0]] - t[a])),
            track_deg=float(math.degrees(np.sqrt(np.mean((th[a:b] - tpw[a:b]) ** 2)))),
            drift_mm=float(drift.max() * 1e3), i_max=float(isp[a:b].max()),
            sat_pct=float(np.mean(isp[a:b].max(1) >= 6.6) * 100)))
    return out


def report(files):
    print(f"{'file':40s} {'alpha':>5s} legs | {'w_pk':>5s} {'acc/plan':>13s} {'dec/plan':>13s} {'over':>5s} "
          f"{'track':>5s} {'drift':>5s} {'i_max':>5s} {'sat':>4s}")
    for f in files:
        t, g = load(f)
        meta, _ = read_meta(f)
        L = legs(t, g, meta)
        if not L:
            print(f"{Path(f).name:40s} no legs")
            continue
        r = lambda k: f"{min(l[k] for l in L):.2f}-{max(l[k] for l in L):.2f}"  # noqa: E731
        print(f"{Path(f).name:40s} {meta.get('alphamax', 0):5.1f} {len(L):4d} | {max(l['w_peak'] for l in L):5.1f} "
              f"{r('acc_ratio'):>13s} {r('dec_ratio'):>13s} {max(l['over_deg'] for l in L):4.1f}d "
              f"{max(l['track_deg'] for l in L):4.1f}d {max(l['drift_mm'] for l in L):4.0f}mm "
              f"{max(l['i_max'] for l in L):5.2f} {np.mean([l['sat_pct'] for l in L]):3.0f}%")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-r", "--robot", type=int, default=2)
    ap.add_argument("--area", default="ros")
    ap.add_argument("--home", default="center")
    ap.add_argument("--heading-ref", type=float, default=0.0)
    ap.add_argument("--alphamax", type=float, default=10.0, help="angular acceleration limit (rad/s^2)")
    ap.add_argument("--wmax", type=float, default=25.0, help="angular speed limit (rad/s), above the turn's peak")
    ap.add_argument("--angle", type=float, default=170.0, help="turn (deg), < 180")
    ap.add_argument("--pairs", type=int, default=2, help="out-and-back turns each way")
    ap.add_argument("--dwell", type=float, default=1.0)
    ap.add_argument("--abort-gyro", type=float, default=20.0, help="gyro trip (rad/s, TDP_MAX_GYRO)")
    ap.add_argument("--trials", type=int, default=1)
    ap.add_argument("--out-dir", default=None)
    ap.add_argument("--suffix", default="")
    ap.add_argument("--retries", type=int, default=1)
    ap.add_argument("--resume", action="store_true")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--analyze", nargs="+", default=None)
    ap.add_argument("--out", default="/tmp/spin.npz")
    args = ap.parse_args()
    if args.analyze:
        report(sorted({f for p in args.analyze for f in (glob.glob(p) or [p])}))
        return
    args.area = resolve_area(args.area)
    os.environ["TDP_AREA"] = args.area
    os.environ["TDP_MAX_GYRO"] = str(args.abort_gyro)
    args.home = resolve_home(args.home, args.area, args.heading_ref)
    ang = math.radians(args.angle)
    peak = min(args.wmax, math.sqrt(args.alphamax * ang))
    print(f"turns +/-{args.angle:g} deg at alpha {args.alphamax:g} rad/s^2: peak {peak:.1f} rad/s "
          f"({'accel-limited' if peak < args.wmax else 'reaches wmax'}), {4 * args.pairs} legs")
    date = time.strftime("%d%b%Y").upper()
    out = Path(args.out_dir.replace("{date}", date)) if args.out_dir else None
    for trial in range(1, args.trials + 1):
        path = (out / f"r{args.robot}_{date}_spin{trial}_alpha{round(args.alphamax):02d}{args.suffix}.npz"
                if out else Path(args.out))
        if args.dry_run:
            print(f"  trial {trial} -> {path}")
            continue
        if args.resume and path.exists() and read_meta(path)[0].get("complete"):
            print(f"{path.name} complete, skipped")
            continue
        sense = [args.angle, -args.angle] * args.pairs
        cmds = [test_cmd("small_move_test", args, "--dx", 0.0, "--dy", 0.0, "--dtheta-deg", d, "--amax", 1.0,
                         "--vmax", 1.0, "--wmax", args.wmax, "--alphamax", args.alphamax, "--cycles", 1,
                         "--hold", args.dwell, "--approach-amax", 1.0, "--approach-wmax", 3.0,
                         "--approach-alphamax", 6.0) for d in sense]
        print(f"=== spin trial {trial} alpha {args.alphamax:g}: {len(cmds)} moves")
        rows, cols, log = record_moves(args, cmds, retries=args.retries)
        done = sum(e["code"] == 0 for e in log)
        meta = dict(kind="spin", robot=args.robot, trial=trial, home=args.home, heading_ref=args.heading_ref,
                    area=args.area, alphamax=args.alphamax, wmax=args.wmax, angle_deg=args.angle, pairs=args.pairs,
                    dwell=args.dwell, complete=done == len(cmds) and len(log) == len(cmds),
                    recorded=time.strftime("%Y-%m-%dT%H:%M:%S"))
        path.parent.mkdir(parents=True, exist_ok=True)
        save_recording(path, rows, cols, log, meta)
        print(f"  saved {len(rows)} rows, {done}/{len(cmds)} moves -> {path}")
        report([str(path)])


if __name__ == "__main__":
    main()
