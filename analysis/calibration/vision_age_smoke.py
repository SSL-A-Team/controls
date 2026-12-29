"""Vision age smoke test: does vision_insert_age_us look like the wall time from the
camera exposure to the robot receiving the measurement?

The robot does not measure the age directly: it estimates the vision -> robot clock
offset assuming its fastest vision packet took DEFAULT_VISION_MIN_LATENCY_US, so
the smallest ages sit at that value by construction. This checks that the rest is
plausible, with three cheap tests:

  A. Distribution (telemetry): ages of applied vision >= min latency, a few ms to
     tens of ms of spread, below the acceptance limit, no trend over the recording
     (robot/vision clock drift), few measurements rejected as too old.
  B. Host leg (ROS): host receive time - SSL-Vision t_capture on the host. Needs the
     vision PC's clock synced to this host (same machine or NTP; skipped when the
     numbers are clearly unsynced). The robot age must exceed this host leg by the
     radio leg (a few ms to ~20 ms); a robot age below it is impossible.
  C. Motion (end to end): one fast rotation. The robot inserts each measurement
     into its EKF buffer `age` before receipt and telemetry reports it when it
     reaches the EKF horizon, so the reported vision heading belongs to robot time
     (report time - EKF delay). It must line up with the integrated gyro: a shift
     within ~5 ms means the age is right (vision_latency.py does the full
     calibration from the same fit).

    python analysis/calibration/vision_age_smoke.py --home=0,0,3.14 --heading-ref 3.14
    python analysis/calibration/vision_age_smoke.py --no-run --out rec.npz [--rotate]
"""

from __future__ import annotations

import argparse
import os
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
from common import add_common_args, load, record_during, test_cmd  # noqa: E402
from vision_latency import firmware_default_ms, fit_shift  # noqa: E402


def record_host_leg(stop, rows):
    """host receive - t_capture (s) of every /vision_messages detection."""
    import rclpy
    from rclpy.node import Node

    from ssl_league_msgs.msg import VisionWrapper

    rclpy.init()
    node = Node("vision_age_smoke")

    def cb(msg):
        now = time.time()
        for det in msg.detection:
            tc = det.t_capture.sec + det.t_capture.nanosec * 1e-9
            if tc > 0:
                rows.append((now, now - tc))

    node.create_subscription(VisionWrapper, "/vision_messages", cb, 50)
    while not stop.is_set():
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()


def verdict(ok):
    return "PASS" if ok else "CHECK"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_args(ap)
    ap.add_argument("--min-latency-ms", type=float, default=firmware_default_ms("DEFAULT_VISION_MIN_LATENCY_US"))
    ap.add_argument("--max-age-ms", type=float, default=firmware_default_ms("DEFAULT_VISION_MAX_AGE_ACCEPTANCE_US"))
    ap.add_argument("--no-run", action="store_true", help="analyze an existing --out recording")
    ap.add_argument("--rotate", action="store_true", help="with --no-run: the recording has a rotation (test C)")
    ap.add_argument("--w", type=float, default=2.0, help="rotation rate for test C (rad/s)")
    args = ap.parse_args()

    host = []
    if args.no_run:
        t, g = load(args.out)
        rotated = args.rotate
    else:
        stop = threading.Event()
        th = threading.Thread(target=record_host_leg, args=(stop, host), daemon=True)
        try:
            th.start()
        except Exception as e:  # noqa: BLE001
            print(f"host leg recorder not started ({e}); skipping test B")
        ramp = test_cmd("theta_ramp_test", args, "--w", args.w, "--ramp", 0.3, "--hold-w", 0.3)
        # 10 s at rest first (distribution), then one rotation out and back.
        t, g = record_during(args, [["sleep", "10"], ramp], duration=26)
        stop.set()
        rotated = True

    upd, old = g("vis_upd") > 0, g("vis_old") > 0
    v = upd & ~old
    if v.sum() < 30:
        raise SystemExit(f"only {v.sum()} applied vision samples (robot visible? vision running?)")
    age = g("vis_age")[v] * 1e3
    tv = t[v]
    p = {q: np.percentile(age, q) for q in (1, 5, 50, 95, 99)}
    slope = np.polyfit(tv - tv[0], age, 1)[0] if tv[-1] - tv[0] > 5 else 0.0
    n_old = int(old.sum())
    print(f"A. applied vision ages ({v.sum()} samples over {tv[-1] - tv[0]:.0f} s), running min latency "
          f"{args.min_latency_ms:.0f} ms, acceptance {args.max_age_ms:.0f} ms")
    print(f"   p1 {p[1]:.1f}  p5 {p[5]:.1f}  p50 {p[50]:.1f}  p95 {p[95]:.1f}  p99 {p[99]:.1f}  max {age.max():.1f} ms")
    checks = [
        ("min age ~ min latency (skew estimator anchored)", abs(p[1] - args.min_latency_ms) < 5),
        ("spread p95 - p5 between 1 and 40 ms (real jitter, not constant)", 1 < p[95] - p[5] < 40),
        ("p99 below the acceptance limit", p[99] < args.max_age_ms),
        (f"no age trend (clock drift): {slope:+.2f} ms/s", abs(slope) < 0.05),
        (f"rejected as too old: {n_old} ({100 * n_old / max(upd.sum(), 1):.1f} %)", n_old < 0.02 * upd.sum()),
    ]
    for name, ok in checks:
        print(f"   {verdict(ok):5s} {name}")

    if host:
        h = np.array(host)[:, 1] * 1e3
        if not 0 < np.median(h) < 200:
            print(f"\nB. host leg median {np.median(h):.0f} ms: vision PC clock not synced to this host; skipped")
        else:
            radio = p[50] - np.median(h)
            print(f"\nB. host leg (host receive - t_capture): p5 {np.percentile(h, 5):.1f} p50 {np.median(h):.1f} "
                  f"p95 {np.percentile(h, 95):.1f} ms; robot median age - host median = {radio:.1f} ms")
            print(f"   {verdict(0 < radio < 30):5s} remaining (host -> robot radio + pre-t_capture camera delay) "
                  "is positive and below 30 ms")
    elif not args.no_run:
        print("\nB. no /vision_messages received; skipped")

    if rotated:
        tc = tv - args.max_age_ms * 1e-3  # EKF delay = DEFAULT_VISION_MAX_AGE_ACCEPTANCE_US
        vth = np.unwrap(g("vis_th")[v])
        gyro = g("gyro")
        moving = np.interp(tc, t, np.convolve(np.abs(gyro), np.ones(30) / 30, "same")) > 0.3
        if moving.sum() < 15:
            print("\nC. not enough rotation recorded; skipped")
        else:
            d, res, scale = fit_shift(t, gyro, tc, vth, moving)
            print(f"\nC. vision heading at its EKF time vs integrated gyro: shift {d * 1e3:+.0f} ms "
                  f"(residual {np.degrees(res):.2f} deg, scale {scale:.3f})")
            print(f"   {verdict(abs(d) <= 0.005):5s} |shift| <= 5 ms "
                  "(else run vision_latency.py to recalibrate DEFAULT_VISION_MIN_LATENCY_US)")


if __name__ == "__main__":
    main()
