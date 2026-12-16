"""Capture runs for the simulator model and the paper beyond the star / straightaways:

  hold     position hold at rest, motors on: hold jitter (pose, heading), wheel speed and
           current noise of the controlled robot (the motors-off rest is telem_record.py).
  latency  round trip host -> robot -> host: the robot holds position while the command's
           max_linear_vel carries a changing tag; each tag's first appearance in the extended
           telemetry's command echo gives the round-trip time (host clock only, no clock sync).
           Also reports the telemetry rate, gaps and the robot-time / host-time offset spread.
  sweep    closed-loop bandwidth: sinusoidal position targets (small_move_test --sine-period)
           along robot-frame directions (and the heading, 'w') at a list of periods. The
           amplitude per period keeps the target's peak acceleration at --acap (m/s^2) or
           --alphacap (rad/s^2), capped by --amp / --amp-deg, so the planner limits are not
           what is measured. Output vs target amplitude and phase per period is the
           frequency response through the full stack (planner, controller, robot).

All run untethered in the ROS field area (/field) around its center, record extended
telemetry (telem_record columns + raw IMU) with the run metadata, and refuse to start
without fresh vision. Record the bag alongside (capture_bag.sh).

    python3 analysis/calibration/capture.py hold -r 2 --duration 60 --trials 3 --out-dir 'analysis/data/capture_{date}/hold'
    python3 analysis/calibration/capture.py latency -r 2 --duration 60 --trials 3 --out-dir 'analysis/data/capture_{date}/latency'
    python3 analysis/calibration/capture.py sweep -r 2 --dirs 0 45 90 w --periods 4 2 1.5 1 0.7 0.5 0.35 \\
        --trials 3 --out-dir 'analysis/data/capture_{date}/sweep'
    python3 analysis/calibration/capture.py analyze-latency analysis/data/capture_*/latency/*.npz
    python3 analysis/calibration/capture.py analyze-sweep analysis/data/capture_*/sweep/*.npz
"""

from __future__ import annotations

import argparse
import json
import math
import os
import random
import sys
import threading
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
from common import (ROS_SCRIPTS, load, read_meta, record_moves, resolve_area, resolve_home,  # noqa: E402
                    save_recording, test_cmd)


def out_path(args, kind, trial, tag=""):
    date = time.strftime("%d%b%Y").upper()
    d = Path(args.out_dir.replace("{date}", date))
    return d / f"r{args.robot}_{date}_{kind}{trial}{tag}{args.suffix}.npz"


def setup(args):
    args.area = resolve_area(args.area)
    if args.area is None:
        raise SystemExit("needs an area (--area ros or explicit)")
    os.environ["TDP_AREA"] = args.area
    os.environ["TDP_MAX_SPEED"] = str(args.abort_speed)
    if args.abort_gyro is not None:
        os.environ["TDP_MAX_GYRO"] = str(args.abort_gyro)
    args.home = resolve_home(args.home, args.area, args.heading_ref)


def base_meta(args, kind, trial):
    return dict(kind=kind, robot=args.robot, trial=trial, home=args.home, heading_ref=args.heading_ref,
                area=args.area, suffix=args.suffix, recorded=time.strftime("%Y-%m-%dT%H:%M:%S"))


# ---------------- hold ----------------

def run_hold(args):
    setup(args)
    n = max(1, math.ceil(args.duration / 10.0))  # small_move_test holds at most 10 s per move
    for trial in range(1, args.trials + 1):
        path = out_path(args, "hold", trial)
        if args.resume and path.exists() and read_meta(path)[0].get("complete"):
            print(f"{path.name} complete, skipped")
            continue
        cmds = [test_cmd("small_move_test", args, "--dx", 0.0, "--dy", 0.0, "--dtheta-deg", 0.0, "--amax", 1.0,
                         "--vmax", 1.0, "--cycles", 0, "--hold", min(10.0, args.duration))] * n
        print(f"=== hold trial {trial}: {n} x 10 s at {args.home}")
        rows, cols, log = record_moves(args, cmds, retries=0)
        done = sum(e["code"] == 0 for e in log)
        meta = base_meta(args, "hold", trial) | dict(duration=args.duration, complete=done == n)
        path.parent.mkdir(parents=True, exist_ok=True)
        save_recording(path, rows, cols, log, meta)
        print(f"  saved {len(rows)} rows, {done}/{n} holds -> {path}")
        if done != n:
            return


# ---------------- latency ----------------

def run_latency(args):
    setup(args)
    sys.path.insert(0, str(ROS_SCRIPTS))
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    import small_move_test as smt
    from telem_record import COLUMNS

    class Probe(smt.SmallMoveTest):
        """Holds home like small_move_test; logs each published tag and each echo."""

        def __init__(self, a):
            super().__init__(a, record=True, record_imu=True)
            self.pub_log, self.echo_log = [], []
            self.last_pub_tag = None

        def publish(self):
            super().publish()
            if self.target is not None and not self.tripped and self.args.vmax != self.last_pub_tag:
                self.last_pub_tag = self.args.vmax
                self.pub_log.append((time.monotonic(), self.args.vmax))

        def on_telem(self, msg):
            b = msg.body_control_telemetry
            self.echo_log.append((time.monotonic(), ((msg.timestamp_us_hi << 32) | msg.timestamp_us_lo) * 1e-6,
                                  float(b.maneuver_global_pos.cmd_echo.max_linear_vel), float(b.vision_update)))
            super().on_telem(msg)

    for trial in range(1, args.trials + 1):
        path = out_path(args, "latency", trial)
        if args.resume and path.exists() and read_meta(path)[0].get("complete"):
            print(f"{path.name} complete, skipped")
            continue
        margs = smt.make_parser().parse_args(["-r", str(args.robot), f"--home={args.home}", "--dx", "0", "--dy", "0",
                                              "--dtheta-deg", "0", "--cycles", "0", "--hold", "4",
                                              "--vmax", str(args.base), "--amax", "1.0"])
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = Probe(margs)
        ex = SingleThreadedExecutor()
        ex.add_node(node)
        spin = threading.Thread(target=ex.spin, daemon=True)
        spin.start()
        rng = random.Random(trial)
        ok = False
        try:
            if not smt.wait_for_telemetry(node):
                print("  no telemetry with vision in 10 s")
                return
            print(f"=== latency trial {trial}: {args.duration:.0f} s at {args.home}")
            node.start = node.pos.copy()
            node.heading_ref = args.heading_ref
            if not smt.settle(node, np.array([float(v) for v in args.home.split(",")]), timeout=8.0):
                print(f"  tripped settling: {node.tripped}")
                return
            end = time.monotonic() + args.duration
            k = 0
            while time.monotonic() < end and not node.tripped:
                k = (k + 1) % 100
                margs.vmax = round(args.base + 0.001 * (k + 1), 3)
                t_next = time.monotonic() + rng.uniform(args.min_gap, args.max_gap)
                while time.monotonic() < t_next and not node.tripped:
                    time.sleep(0.001)
            ok = node.tripped is None
        except KeyboardInterrupt:
            print("  interrupted")
        finally:
            node.target = None
            node.stop()
            ex.shutdown()
            spin.join(timeout=1.0)
            node.destroy_node()
            rclpy.shutdown()
        meta = base_meta(args, "latency", trial) | dict(duration=args.duration, base=args.base, min_gap=args.min_gap,
                                                        max_gap=args.max_gap, complete=ok, tripped=node.tripped or "")
        path.parent.mkdir(parents=True, exist_ok=True)
        np.savez(path, data=np.array(node.rows, float), columns=np.array(list(COLUMNS) + smt.IMU_COLUMNS),
                 pub=np.array(node.pub_log, float).reshape(-1, 2), echo=np.array(node.echo_log, float).reshape(-1, 4),
                 meta=np.array(json.dumps(meta)), moves=np.array("[]"))
        print(f"  saved {len(node.pub_log)} tags, {len(node.echo_log)} telemetry frames -> {path}")
        latency_report(path)
        if not ok:
            return


def latency_report(path):
    z = np.load(path, allow_pickle=False)
    pub, echo = z["pub"], z["echo"]
    if len(pub) < 2 or len(echo) < 2:
        print("  not enough data")
        return {}
    rtt, lost = [], 0
    for i, (t0, tag) in enumerate(pub):
        t1 = pub[i + 1, 0] if i + 1 < len(pub) else np.inf
        m = (echo[:, 0] >= t0) & (echo[:, 0] < t1 + 0.5) & (np.abs(echo[:, 2] - tag) < 2e-4)
        if m.any():
            rtt.append(echo[m, 0].min() - t0)
        else:
            lost += 1  # superseded before any telemetry showed it, or lost
    rtt = np.array(rtt) * 1e3
    th, tr = echo[:, 0], echo[:, 1]
    o = np.argsort(tr)
    dt = np.diff(tr[o]) * 1e3
    off = (th - tr) * 1e3
    off -= off.min()
    res = dict(tags=len(pub), echoed=len(rtt), not_echoed=lost,
               rtt_ms=dict(p5=np.percentile(rtt, 5), p50=np.percentile(rtt, 50), p95=np.percentile(rtt, 95),
                           mean=rtt.mean(), max=rtt.max()),
               telem_hz=len(tr) / (tr.max() - tr.min()), telem_dt_ms=dict(p50=np.median(dt), max=dt.max(),
                                                                          gaps_30ms=int((dt > 30).sum())),
               host_minus_robot_ms=dict(p50=np.percentile(off, 50), p95=np.percentile(off, 95), max=off.max()))
    r = res["rtt_ms"]
    print(f"  {path.name}: RTT p5 {r['p5']:.1f}  p50 {r['p50']:.1f}  p95 {r['p95']:.1f}  max {r['max']:.1f} ms; "
          f"{res['echoed']}/{res['tags']} tags echoed; telemetry {res['telem_hz']:.1f} Hz, "
          f"dt max {res['telem_dt_ms']['max']:.0f} ms, {res['telem_dt_ms']['gaps_30ms']} gaps > 30 ms; "
          f"arrival jitter p95 {res['host_minus_robot_ms']['p95']:.1f} ms")
    return res


# ---------------- sweep ----------------

def sweep_plan(args):
    th = float(args.home.split(",")[2])
    plan = []
    if args.amps:  # fixed amplitudes (m p2p) at every period: amplitude-linearity test, no accel cap
        for d in args.dirs:
            for T in args.periods:
                for amp in args.amps:
                    phi = th + math.radians(float(d))
                    plan.append(dict(dir=float(d), period=T, amp=amp, dx=amp * math.cos(phi), dy=amp * math.sin(phi),
                                     dth_deg=0.0))
        for p in plan:
            p["cycles"] = max(args.min_cycles, math.ceil(args.min_time / p["period"]))
        return plan
    for d in args.dirs:
        for T in args.periods:
            w = 2 * math.pi / T
            if d == "w":
                amp = min(math.radians(args.amp_deg), 2 * args.alphacap / w ** 2)
                plan.append(dict(dir="w", period=T, amp=amp, dx=0.0, dy=0.0, dth_deg=math.degrees(amp)))
            else:
                amp = min(args.amp, 2 * args.acap / w ** 2)
                phi = th + math.radians(float(d))
                plan.append(dict(dir=float(d), period=T, amp=amp, dx=amp * math.cos(phi), dy=amp * math.sin(phi),
                                 dth_deg=0.0))
    for p in plan:
        p["cycles"] = max(args.min_cycles, math.ceil(args.min_time / p["period"]))
    return plan


def run_sweep(args):
    setup(args)
    for trial in range(1, args.trials + 1):
        path = out_path(args, "sweep", trial)
        if args.resume and path.exists() and read_meta(path)[0].get("complete"):
            print(f"{path.name} complete, skipped")
            continue
        plan = sweep_plan(args)
        random.Random(trial).shuffle(plan)
        cmds = [test_cmd("small_move_test", args, "--dx", f"{p['dx']:.4f}", "--dy", f"{p['dy']:.4f}",
                         "--dtheta-deg", f"{p['dth_deg']:.2f}", "--sine-period", p["period"], "--cycles", p["cycles"],
                         "--amax", args.amax_plan, "--vmax", args.vmax_plan, "--wmax", args.wmax_plan,
                         "--alphamax", args.alphamax_plan, "--hold", 1.0,
                         # gentle drive to home (a robot placed at another heading would otherwise turn at the
                         # sweep's heading limits), then settle before the sweep starts
                         "--approach-amax", 1.0, "--approach-vmax", 0.6, "--approach-wmax", 3.0, "--approach-alphamax", 6.0,
                         *(["--vel-sine", "--vel-amax", args.vel_amax] if args.vel else []))
                for p in plan]
        total = sum(p["period"] * p["cycles"] + 6 for p in plan)
        print(f"=== sweep trial {trial}: {len(plan)} sweeps, ~{total / 60:.0f} min")
        rows, cols, log = record_moves(args, cmds, retries=1)
        done = sum(e["code"] == 0 for e in log)
        meta = base_meta(args, "sweep", trial) | dict(sweeps=plan, acap=args.acap, alphacap=args.alphacap,
                                                      mode="velocity" if args.vel else "position",
                                                      complete=done == len(plan) and len(log) == len(plan),
                                                      limits=dict(amax=args.amax_plan, vmax=args.vmax_plan,
                                                                  wmax=args.wmax_plan, alphamax=args.alphamax_plan))
        path.parent.mkdir(parents=True, exist_ok=True)
        save_recording(path, rows, cols, log, meta)
        print(f"  saved {len(rows)} rows, {done}/{len(plan)} sweeps -> {path}")
        if not meta["complete"]:
            return


def sweep_report(path):
    """Per sweep: amplitude ratio and phase lag (deg) of the estimated pose along the sweep
    axis vs the commanded target, at the sweep frequency (least-squares sinusoid fit).

    The target is home + amp * 0.5 * (1 - cos(w (t - t0))) with t0 the host time the sweep
    started (small_move_test sine_t0). Robot samples are placed on the host clock through the
    smallest host - robot offset (the fastest packet), so radio queueing is not counted as lag."""
    t, g = load(path)
    meta, log = read_meta(path)
    t_on_host = t + np.min(g("t_host") - t)
    hx, hy, hth = (float(v) for v in meta["home"].split(","))
    out = []
    for p, e in zip(meta.get("sweeps", []), [e for e in log if e["code"] == 0]):
        t0 = e.get("sine_t0")
        if t0 is None:
            continue
        T = p["period"]
        sel = (t_on_host >= t0 + T) & (t_on_host <= t0 + T * p["cycles"])  # drop the first cycle (transient)
        if sel.sum() < 20:
            continue
        if p["dir"] == "w":
            y = np.unwrap(g("th")[sel]) - hth
        else:
            phi = hth + math.radians(p["dir"])
            y = (g("x")[sel] - hx) * math.cos(phi) + (g("y")[sel] - hy) * math.sin(phi)
        w = 2 * math.pi / T
        x = w * (t_on_host[sel] - t0)
        A, B, _ = np.linalg.lstsq(np.c_[np.cos(x), np.sin(x), np.ones(len(x))], y, rcond=None)[0]
        # target fundamental: -0.5 amp cos(x); response -R cos(x - lag) = -R cos(lag) cos(x) - R sin(lag) sin(x)
        R = math.hypot(A, B)
        lag = math.degrees(math.atan2(-B, -A))
        # planner stage: firmware trajectory vs target, fitted the same way
        if p["dir"] == "w":
            yt = np.unwrap(g("traj_pos_w")[sel]) - hth
        else:
            yt = (g("traj_pos_x")[sel] - hx) * math.cos(phi) + (g("traj_pos_y")[sel] - hy) * math.sin(phi)
        At, Bt, _ = np.linalg.lstsq(np.c_[np.cos(x), np.sin(x), np.ones(len(x))], yt, rcond=None)[0]
        Rt = math.hypot(At, Bt)
        lag_t = math.degrees(math.atan2(-Bt, -At))
        # velocity response: estimated global velocity along the axis vs the commanded v = V sin(x), V = amp/2 * w
        # (immune to the open-loop position drift of velocity mode; same transfer function as the position fit)
        vel_ratio = vel_lag = float("nan")
        if p["dir"] != "w":
            th_s = g("th")[sel]
            vg_x = np.cos(th_s) * g("vx_l")[sel] - np.sin(th_s) * g("vy_l")[sel]
            vg_y = np.sin(th_s) * g("vx_l")[sel] + np.cos(th_s) * g("vy_l")[sel]
            yv = vg_x * math.cos(phi) + vg_y * math.sin(phi)
            Av, Bv, _ = np.linalg.lstsq(np.c_[np.cos(x), np.sin(x), np.ones(len(x))], yv, rcond=None)[0]
            V = 0.5 * p["amp"] * w
            vel_ratio = math.hypot(Av, Bv) / V
            vel_lag = math.degrees(math.atan2(-Av, Bv))
        out.append(dict(dir=p["dir"], period=T, freq_hz=1.0 / T, amp_cmd=p["amp"], ratio=R / (0.5 * p["amp"]),
                        vel_ratio=vel_ratio, vel_lag_deg=vel_lag, mode=meta.get("mode", "position"),
                        lag_deg=lag, delay_ms=lag / 360.0 * T * 1e3,
                        plan_ratio=Rt / (0.5 * p["amp"]), plan_lag_deg=lag_t,
                        plant_ratio=R / Rt if Rt > 0 else float("nan"),
                        plant_lag_deg=math.degrees(math.remainder(math.radians(lag - lag_t), 2 * math.pi))))
    return out


def analyze_sweep(files):
    rows = [r for f in files for r in sweep_report(f)]
    if not rows:
        print("no sweeps")
        return
    print(f"{'dir':>5s} {'f Hz':>6s} {'n':>3s} {'ratio':>12s} {'lag deg':>14s}   (mean +- std over trials)")
    keys = sorted({(str(r["dir"]), r["period"]) for r in rows}, key=lambda k: (k[0], -k[1]))
    for d, T in keys:
        g = [r for r in rows if str(r["dir"]) == d and r["period"] == T]
        ra = np.array([r["ratio"] for r in g])
        la = np.array([r["lag_deg"] for r in g])
        de = np.array([r["delay_ms"] for r in g])
        print(f"{d:>5s} {1 / T:6.2f} {len(g):3d} {ra.mean():6.3f}+-{ra.std():.3f} {la.mean():7.1f}+-{la.std():.1f}"
              f"   delay {de.mean():6.1f} ms")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    def common(p):
        p.add_argument("-r", "--robot", type=int, default=2)
        p.add_argument("--area", default="ros")
        p.add_argument("--home", default="center", help="'x,y,theta' or 'center'")
        p.add_argument("--heading-ref", type=float, default=3.14)
        p.add_argument("--trials", type=int, default=3)
        p.add_argument("--out-dir", required=True)
        p.add_argument("--suffix", default="")
        p.add_argument("--abort-speed", type=float, default=2.5)
        p.add_argument("--abort-gyro", type=float, default=None, help="gyro trip (rad/s, TDP_MAX_GYRO)")
        p.add_argument("--resume", action="store_true")
        p.add_argument("--out", default="/tmp/capture.npz")  # unused; record_moves' args shape

    h = sub.add_parser("hold")
    common(h)
    h.add_argument("--duration", type=float, default=60.0)
    la = sub.add_parser("latency")
    common(la)
    la.add_argument("--duration", type=float, default=60.0)
    la.add_argument("--base", type=float, default=1.0, help="max_linear_vel the tags are added to (m/s)")
    la.add_argument("--min-gap", type=float, default=0.05, help="shortest time between tag changes (s)")
    la.add_argument("--max-gap", type=float, default=0.15)
    sw = sub.add_parser("sweep")
    common(sw)
    sw.add_argument("--dirs", nargs="+", default=["0", "45", "90", "w"], help="robot-frame deg, or w for heading")
    sw.add_argument("--periods", type=float, nargs="+", default=[4, 2, 1.5, 1, 0.7, 0.5, 0.35])
    sw.add_argument("--amp", type=float, default=0.3, help="largest peak-to-peak amplitude (m)")
    sw.add_argument("--amp-deg", type=float, default=60.0, help="largest heading peak-to-peak amplitude (deg)")
    sw.add_argument("--acap", type=float, default=2.0, help="peak target acceleration (m/s^2)")
    sw.add_argument("--alphacap", type=float, default=15.0, help="peak target angular acceleration (rad/s^2)")
    sw.add_argument("--amps", type=float, nargs="+", default=None,
                    help="fixed p2p amplitudes (m) at every period instead of the accel-capped amplitude")
    sw.add_argument("--min-cycles", type=int, default=4)
    sw.add_argument("--min-time", type=float, default=8.0, help="shortest sweep (s)")
    sw.add_argument("--amax-plan", type=float, default=3.0)
    sw.add_argument("--vmax-plan", type=float, default=2.0)
    sw.add_argument("--wmax-plan", type=float, default=6.0)
    sw.add_argument("--alphamax-plan", type=float, default=30.0)
    sw.add_argument("--dry-run", action="store_true", help="print the sweep plan without moving the robot")
    sw.add_argument("--vel", action="store_true",
                    help="velocity-mode sweep (BCM_GLOBAL_VELOCITY, v = V sin(w t)); same position profile and analysis; "
                         "--amax-plan / --vmax-plan still apply to the position moves home")
    sw.add_argument("--vel-amax", type=float, default=6.0,
                    help="velocity-mode accel limit (m/s^2), kept well above the target's peak accel so it does not rate-limit")
    for name in ("analyze-latency", "analyze-sweep"):
        a = sub.add_parser(name)
        a.add_argument("files", nargs="+")
    args = ap.parse_args()

    if args.cmd == "hold":
        run_hold(args)
    elif args.cmd == "latency":
        run_latency(args)
    elif args.cmd == "sweep":
        if args.dry_run:
            setup(args)
            plan = sweep_plan(args)
            for p in plan:
                print(f"  dir {p['dir']!s:>5}  T {p['period']:4.2f} s  amp {p['amp']:.3f} {'rad' if p['dir'] == 'w' else 'm'}"
                      f"  x{p['cycles']}")
            total = sum(p["period"] * p["cycles"] + 6 for p in plan)
            print(f"{len(plan)} sweeps, ~{total / 60:.1f} min per trial")
            return
        run_sweep(args)
    elif args.cmd == "analyze-latency":
        for f in args.files:
            latency_report(f)
    elif args.cmd == "analyze-sweep":
        analyze_sweep(args.files)


if __name__ == "__main__":
    main()
