"""Game-style point-to-point driving: random targets at irregular times, like a game AI.

The robot starts at the area center (heading 0, gentle approach and settle), then for --duration s
the target is replaced at random times with a random mix of
  * large moves  (>= 0.6 m, across the area),
  * medium moves (0.2-0.6 m),
  * small moves  (0.02-0.2 m: nudges like a game re-positioning),
some with a heading change (up to --max-turn-deg). A new target either interrupts the move in
progress (after 0.1-0.6 s: retargeting while moving fast) or waits until the robot has arrived and
dwelt a random time (0-2 s). Every target stays --margin inside the area, and a mid-move retarget
is only sent once the robot's stopping point (v|v| / 2 amax per axis) is inside the area too, so the
planner never has to overshoot towards an edge.

The targets go to the firmware planner in BCM_GLOBAL_POSITION with the --amax / --vmax / --alphamax /
--wmax limits. The planner's accel limit is the same in every direction, so the default is the sideways
ceiling (1.5 m/s^2); at 2.0 m/s^2 sideways moves lost tracking (61 mm median peak error vs 14 mm forward).
Heading 30 rad/s^2 leaves margin below the 80 rad/s^2 heading limit for rotate-translate coupling.

The QA npz has the telem_record rows plus meta.targets: [t_host, x, y, theta, kind, interrupt] per
target change (t_host on the rows' monotonic clock); the bag has the same commands.

    python3 analysis/calibration/game_drive.py -r 2 --trials 1 2 3 --out-dir /tmp/capture_qa/game
    python3 analysis/calibration/game_drive.py -r 2 --dry-run        # print one trial's schedule shape
"""

from __future__ import annotations

import argparse
import math
import os
import random
import sys
import threading
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "ros_scripts"))
from common import resolve_area, save_recording  # noqa: E402

KINDS = (("large", 0.40), ("medium", 0.25), ("small", 0.35))


class Area:
    def __init__(self, spec, margin):
        v = [float(x) for x in spec.split(",")]
        self.cx, self.cy, self.hl, self.hw = v[0], v[1], v[2] / 2.0, v[3] / 2.0
        self.yaw = math.radians(v[4]) if len(v) > 4 else 0.0
        self.margin = margin

    def local(self, p):
        dx, dy = p[0] - self.cx, p[1] - self.cy
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return c * dx + s * dy, -s * dx + c * dy

    def inside(self, p, margin):
        lx, ly = self.local(p)
        return abs(lx) <= self.hl - margin and abs(ly) <= self.hw - margin

    def sample(self, rng):
        lx = rng.uniform(-(self.hl - self.margin), self.hl - self.margin)
        ly = rng.uniform(-(self.hw - self.margin), self.hw - self.margin)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return np.array([self.cx + c * lx - s * ly, self.cy + s * lx + c * ly])


def pick_target(rng, area, pos, heading, args):
    """(target x, y, theta, kind): a random target of a random move kind from pos."""
    r = rng.random()
    kind = "large" if r < KINDS[0][1] else "medium" if r < KINDS[0][1] + KINDS[1][1] else "small"
    lo, hi = {"large": (0.6, 9.0), "medium": (0.2, 0.6), "small": (0.02, 0.2)}[kind]
    for _ in range(500):
        if kind == "large":
            p = area.sample(rng)
        else:
            d, a = rng.uniform(lo, hi), rng.uniform(-math.pi, math.pi)
            p = pos[:2] + d * np.array([math.cos(a), math.sin(a)])
        if lo <= math.hypot(*(p - pos[:2])) <= hi and area.inside(p, area.margin):
            break
    else:  # nothing of that size fits from here (e.g. large from a corner): anything inside
        kind, p = "large", area.sample(rng)
    th = heading
    if rng.random() < args.turn_prob:
        th = math.remainder(heading + math.radians(rng.uniform(-args.max_turn_deg, args.max_turn_deg)), 2 * math.pi)
    return np.array([p[0], p[1], th]), kind


def stop_point(pos, vel_local, amax):
    """Where the robot would stop braking at amax per field axis (telemetry velocity is body frame)."""
    c, s = math.cos(pos[2]), math.sin(pos[2])
    v = np.array([c * vel_local[0] - s * vel_local[1], s * vel_local[0] + c * vel_local[1]])
    return pos[:2] + v * np.abs(v) / (2.0 * amax)


def run_trial(node, smt, args, area, seed):
    """One game trial on a receiving node. Returns (targets, code, reason)."""
    rng = random.Random(seed)
    center = np.array([area.cx, area.cy, 0.0])
    node.tripped, node.t_trip = None, None
    node.start = node.pos.copy()
    node.heading_ref = 0.0
    node.approaching = True
    try:
        ok = smt.settle(node, center, timeout=15.0) and smt.spin_for(node, 1.0)
    finally:
        node.approaching = False
    targets = []
    end = time.monotonic() + args.duration
    target = center
    while ok and time.monotonic() < end:
        interrupt = rng.random() < args.interrupt_prob
        if interrupt:
            ok = smt.spin_for(node, rng.uniform(0.1, 0.6))
            # retarget only once the current motion's stopping point is safely inside
            t_wait = time.monotonic() + 3.0
            while ok and time.monotonic() < t_wait and not area.inside(stop_point(node.pos, node.vel, args.amax), 0.05):
                ok = smt.spin_for(node, 0.01)
        else:
            ok = smt.settle(node, target, pos_tol=0.02, vel_tol=0.1, w_tol=0.5, steady=0.05, timeout=3.0)
            ok = ok and smt.spin_for(node, min(rng.expovariate(1.0 / args.mean_dwell), 2.0))
        if not ok or time.monotonic() >= end:
            break
        target, kind = pick_target(rng, area, node.pos, target[2], args)
        node.target = target
        targets.append([time.monotonic(), *map(float, target), kind, interrupt])
    if ok:
        ok = smt.settle(node, np.array([area.cx, area.cy, target[2]]), timeout=5.0) and smt.spin_for(node, 0.5)
    return targets, (0 if ok else 2), node.tripped or ""


def analyze(files):
    from common import load, read_meta
    for f in files:
        _, g = load(f)
        t = g("t_host")  # target times are on the host monotonic clock
        meta, _ = read_meta(f)
        tg = meta["targets"]
        tt = np.array([x[0] for x in tg])
        on = (t >= tt[0]) & (t <= tt[-1] + 3.0)
        ex, ey = g("x") - g("traj_pos_x"), g("y") - g("traj_pos_y")
        eth = np.degrees(np.remainder(g("th") - g("traj_pos_w") + np.pi, 2 * np.pi) - np.pi)
        e = np.hypot(ex, ey)[on]
        speed = np.hypot(g("vx_l"), g("vy_l"))[on]
        sat = np.mean(g("ff_clamped")[on] > 0.5) * 100
        # per target: arrival (non-interrupted ones that got a full move before the next target)
        arr, over, settle_t = [], [], {"large": [], "medium": [], "small": []}
        for i, x in enumerate(tg):
            t1 = tg[i + 1][0] if i + 1 < len(tg) else x[0] + 3.0
            m = (t >= x[0]) & (t < t1)
            if m.sum() < 5:
                continue
            d = np.hypot(g("x")[m] - x[1], g("y")[m] - x[2])
            if i + 1 < len(tg) and not tg[i + 1][5]:  # next target waited for arrival
                arr.append(d[-1])
                inside = np.flatnonzero(d < 0.02)
                if len(inside):
                    settle_t[x[4]].append(t[m][inside[0]] - x[0])
                    d0 = np.hypot(*(np.array(x[1:3]) - np.array([g("x")[m][0], g("y")[m][0]])))
                    # overshoot: furthest past the target along the move direction after first arrival
                    u = (np.array(x[1:3]) - np.array([g("x")[m][0], g("y")[m][0]])) / max(d0, 1e-6)
                    past = (g("x")[m] - x[1]) * u[0] + (g("y")[m] - x[2]) * u[1]
                    over.append(max(0.0, past.max()))
        kinds = {k: sum(1 for x in tg if x[4] == k) for k, _ in KINDS}
        print(f"{Path(f).name}: {len(tg)} targets {kinds}, {sum(1 for x in tg if x[5])} mid-move")
        print(f"  tracking vs planned trajectory: rms {np.sqrt(np.mean(e ** 2)) * 1e3:.1f} mm, p95 "
              f"{np.percentile(e, 95) * 1e3:.1f} mm, max {e.max() * 1e3:.0f} mm; heading rms "
              f"{np.sqrt(np.mean(eth[on] ** 2)):.2f} deg, max {np.abs(eth[on]).max():.1f} deg")
        print(f"  peak speed {speed.max():.2f} m/s, peak gyro {np.abs(g('gyro')[on]).max():.2f} rad/s, "
              f"FF clamped {sat:.1f}% of frames, active brake {int(np.nansum(g('active_brake')[on]))}, "
              f"motors off {int(np.nansum(g('motors_off')[on]))}")
        if arr:
            print(f"  arrivals {len(arr)}: final error median {np.median(arr) * 1e3:.1f} mm, max "
                  f"{max(arr) * 1e3:.1f} mm; overshoot median {np.median(over) * 1e3:.1f} mm, max {max(over) * 1e3:.0f} mm")
        print("  time to within 2 cm: " + ", ".join(f"{k} {np.median(v):.2f} s (n {len(v)})"
                                                   for k, v in settle_t.items() if v))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-r", "--robot", type=int, default=2)
    ap.add_argument("--area", default="ros", help="'ros' (/field) or 'cx,cy,length,width[,yaw_deg]'")
    ap.add_argument("--margin", type=float, default=0.18, help="targets keep this far inside the area (m)")
    ap.add_argument("--amax", type=float, default=1.5)
    ap.add_argument("--vmax", type=float, default=2.0)
    ap.add_argument("--alphamax", type=float, default=30.0)
    ap.add_argument("--wmax", type=float, default=5.0)
    ap.add_argument("--turn-prob", type=float, default=0.4, help="fraction of targets with a heading change")
    ap.add_argument("--max-turn-deg", type=float, default=120.0)
    ap.add_argument("--interrupt-prob", type=float, default=0.35, help="fraction of targets sent mid-move")
    ap.add_argument("--mean-dwell", type=float, default=0.6, help="mean dwell after arriving (s, exponential, <= 2)")
    ap.add_argument("--duration", type=float, default=90.0, help="seconds of game driving per trial")
    ap.add_argument("--trials", type=int, nargs="+", default=[1], help="trial numbers (also the RNG seeds)")
    ap.add_argument("--out-dir", default="/tmp/capture_qa/game")
    ap.add_argument("--suffix", default="")
    ap.add_argument("--abort-speed", type=float, default=3.0)
    ap.add_argument("--abort-gyro", type=float, default=10.0)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--analyze", nargs="+", default=None, help="tracking report for recorded QA npz files")
    args = ap.parse_args()
    if args.analyze:
        analyze(args.analyze)
        return

    spec = resolve_area(args.area)
    if spec is None:
        raise SystemExit("game driving needs an area (--area ros or explicit)")
    area = Area(spec, args.margin)
    if args.dry_run:
        rng, pos, th = random.Random(args.trials[0]), np.array([area.cx, area.cy]), 0.0
        counts = {}
        for _ in range(60):
            t, k = pick_target(rng, area, pos, th, args)
            counts[k] = counts.get(k, 0) + 1
            print(f"  {k:6s} -> ({t[0]:+.3f}, {t[1]:+.3f}) {math.degrees(t[2]):+6.1f} deg  "
                  f"dist {math.hypot(*(t[:2] - pos)):.2f} m")
            pos, th = t[:2], t[2]
        print(f"area {spec}, margin {args.margin}: {counts}")
        return

    os.environ["TDP_AREA"] = spec
    os.environ["TDP_MAX_SPEED"] = str(args.abort_speed)
    os.environ["TDP_MAX_GYRO"] = str(args.abort_gyro)
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    import small_move_test as smt
    from telem_record import COLUMNS

    margs = smt.make_parser().parse_args(
        ["-r", str(args.robot), "--amax", str(args.amax), "--vmax", str(args.vmax), "--alphamax", str(args.alphamax),
         "--wmax", str(args.wmax), "--approach-amax", "1.5", "--approach-vmax", "1.0", "--approach-wmax", "1.5",
         "--approach-alphamax", "3.0"])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = smt.SmallMoveTest(margs, record=True)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    date = time.strftime("%d%b%Y").upper()
    try:
        if not smt.wait_for_telemetry(node):
            raise SystemExit(f"no telemetry with vision from robot {args.robot} in 10 s")
        for trial in args.trials:
            node.rows = []
            t0 = time.monotonic()
            targets, code, reason = run_trial(node, smt, args, area, trial)
            node.target = None
            node.stop()
            smt.spin_for(node, 0.3)
            kinds = {k: sum(1 for t in targets if t[4] == k) for k, _ in KINDS}
            meta = dict(kind="game", robot=args.robot, trial=trial, seed=trial, date=date, area=spec, margin=args.margin,
                        amax=args.amax, vmax=args.vmax, alphamax=args.alphamax, wmax=args.wmax,
                        turn_prob=args.turn_prob, max_turn_deg=args.max_turn_deg, interrupt_prob=args.interrupt_prob,
                        mean_dwell=args.mean_dwell, duration=args.duration, targets=targets, n_targets=len(targets),
                        complete=code == 0, recorded=time.strftime("%Y-%m-%dT%H:%M:%S"))
            log = [dict(attempt=1, t_start=t0, t_end=time.monotonic(), code=code, reason=reason)]
            path = out / f"r{args.robot}_{date}_game{trial}_amax{round(args.amax * 10):02d}{args.suffix}.npz"
            save_recording(path, node.rows, list(COLUMNS), log, meta)
            print(f"trial {trial}: {len(targets)} targets {kinds}, "
                  f"{sum(1 for t in targets if t[5])} mid-move, {'ok' if code == 0 else 'TRIP: ' + reason} -> {path}",
                  flush=True)
            if code != 0:
                break
    except KeyboardInterrupt:
        print("interrupted: robot off")
    finally:
        node.target = None
        node.stop()
        executor.shutdown()
        spin.join(timeout=1.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
