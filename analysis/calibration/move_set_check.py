"""Acceptance move set (CONTROLS_TEST_PLAN Phase 4): forward / sideways / diagonal+90
at --amax levels, tethered.

Runs small_move_test for each (move, amax) with telemetry recorded alongside, and
reports per run: XY tracking rms while moving, heading rms, time to 5 mm, final
error at the end of each hold, torque_limited count while holding, and trips.
Run from controls/ with ROS sourced.

    python3 analysis/calibration/move_set_check.py -r 2 --home=0,0,3.14 --heading-ref 3.14 --amax 1 2
"""
import argparse
import subprocess
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, "analysis/calibration")
from common import move_tracking, set_friction  # noqa: E402

MOVES = (("fwd", 0.2, 0.0, 0.0), ("side", 0.0, 0.2, 0.0), ("diag90", 0.15, 0.15, 90.0))


def final_errors(npz):
    """|pos - target| (mm) and heading error (deg) over the last 0.3 s of each hold."""
    a = np.array([np.asarray(r, float)[:39] for r in np.load(npz, allow_pickle=True)["data"]])
    t, tg = a[:, 38], a[:, 25:28]
    ok = ~np.isnan(tg[:, 0])
    ch = list(np.where(ok[1:] & ok[:-1] & np.any(np.abs(np.diff(tg, axis=0)) > 1e-6, axis=1))[0] + 1)
    ends = [c - 1 for c in ch] + [int(np.flatnonzero(ok)[-1])]
    xy, th = [], []
    for e in ends:
        q = ok & (t > t[e] - 0.3) & (t <= t[e])
        xy.append(1e3 * np.median(np.hypot(a[q, 1] - tg[q, 0], a[q, 2] - tg[q, 1])))
        th.append(np.degrees(np.median(np.abs(np.remainder(a[q, 3] - tg[q, 2] + np.pi, 2 * np.pi) - np.pi))))
    return max(xy), max(th)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-r", "--robot", type=int, default=2)
    ap.add_argument("--home", required=True)
    ap.add_argument("--heading-ref", type=float, required=True)
    ap.add_argument("--amax", type=float, nargs="+", default=[1.0, 2.0])
    ap.add_argument("--friction", default=None,
                    help="'coul_lin,coul_ang,visc_lin,visc_ang,eff_lin,eff_ang' to set first (FRICTION_MODEL and EFFICIENCY)")
    ap.add_argument("--cycles", type=int, default=3)
    args = ap.parse_args()
    if args.friction and not set_friction(args.robot, args.friction):
        raise SystemExit("could not set FRICTION_MODEL / EFFICIENCY")
    data = Path("analysis/data/small_move")
    print(f"{'move':7s} {'amax':>4s} {'xy rms':>7s} {'hd rms':>7s} {'reach':>6s} {'final':>6s} "
          f"{'final th':>8s} {'tlim hold':>9s}  trip")
    for amax in args.amax:
        for name, dx, dy, dth in MOVES:
            before = set(data.glob("*.npz"))
            rec_out = f"/tmp/move_set_{name}_{amax:g}.npz"
            rec = subprocess.Popen([sys.executable, "analysis/ros_scripts/telem_record.py", "-r", str(args.robot),
                                    "--duration", str(8 + 4.5 * args.cycles), "--out", rec_out],
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            res = subprocess.run([sys.executable, "analysis/ros_scripts/small_move_test.py", "-r", str(args.robot),
                                  f"--home={args.home}", "--heading-ref", str(args.heading_ref),
                                  "--dx", str(dx), "--dy", str(dy), "--dtheta-deg", str(dth),
                                  "--cycles", str(args.cycles), "--hold", "1.5", "--amax", str(amax),
                                  "--alphamax", str(10.0 * amax / 3.0), "--vmax", "1.0", "--wmax", "3.0",
                                  "--box", "0.4"], capture_output=True, text=True, timeout=180)
            rec.wait(timeout=60)
            new = sorted(set(data.glob("*.npz")) - before)
            trip = next((ln.split("SAFETY TRIP:")[1].strip() for ln in (res.stdout + res.stderr).splitlines()
                         if "SAFETY TRIP" in ln), "")
            if not new:
                print(f"{name:7s} {amax:4g}  no log  {trip}")
                continue
            xy, hd, reach = move_tracking(new[-1])
            fxy, fth = final_errors(new[-1])
            d = np.load(rec_out, allow_pickle=True)
            c, a = list(d["columns"]), d["data"]
            g = lambda k: a[:, c.index(k)]  # noqa: E731
            hold = np.hypot(g("traj_vel_x"), g("traj_vel_y")) < 1e-3
            tl = int(np.sum(np.any(np.stack([g(f"tlim{i}") for i in range(4)], 1) > 0, 1) & hold))
            print(f"{name:7s} {amax:4g} {xy:6.1f}mm {hd:6.2f}° {np.nanmean(reach):5.2f}s {fxy:5.1f}mm "
                  f"{fth:7.2f}° {tl:9d}  {trip}")


if __name__ == "__main__":
    main()
