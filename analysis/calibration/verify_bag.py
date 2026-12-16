"""Verify a capture bag: per-topic counts and rates, extended telemetry continuity on the robot
clock, truth fields populated, robot status during the recording.

    python3 analysis/calibration/verify_bag.py analysis/data/capture_bags/s2_15DEC2026/rest_off_* [-r 2]
"""

from __future__ import annotations

import argparse
import sys
from collections import defaultdict

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def read(path, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    counts, stamps, msgs = defaultdict(int), defaultdict(list), defaultdict(list)
    while r.has_next():
        topic, data, t = r.read_next()
        counts[topic] += 1
        stamps[topic].append(t * 1e-9)
        if topic in topics:
            msgs[topic].append(deserialize_message(data, get_message(types[topic])))
    return types, counts, stamps, msgs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("-r", "--robot", type=int, default=2)
    args = ap.parse_args()
    ext, basic = f"/robot_feedback/extended/robot{args.robot}", f"/robot_feedback/basic/robot{args.robot}"
    err, cmd = f"/robot_feedback/error/robot{args.robot}", f"/robot_motion_commands/robot{args.robot}"
    types, counts, stamps, msgs = read(args.bag, {ext, basic, err})
    t_all = [t for v in stamps.values() for t in v]
    dur = max(t_all) - min(t_all)
    print(f"bag {args.bag}: {dur:.1f} s, {sum(counts.values())} messages, {len(counts)} topics with data")
    for topic in sorted(counts):
        if counts[topic] > 1 and not topic.startswith(("/blue_team", "/yellow_team")):
            print(f"  {topic:44s} {counts[topic]:7d}  {counts[topic] / dur:7.1f} Hz")
    vis = [k for k in counts if k.startswith(("/blue_team", "/yellow_team"))]
    print(f"  vision filter robot topics: {len(vis)} ({sum(counts[k] for k in vis)} messages)")
    problems = []
    m = msgs[ext]
    if not m:
        print("NO EXTENDED TELEMETRY")
        return 1
    tr = np.array([((x.timestamp_us_hi << 32) | x.timestamp_us_lo) * 1e-6 for x in m])
    th = np.array(stamps[ext])
    dt = np.diff(np.sort(tr)) * 1e3
    off = (th - tr) * 1e3
    off -= off.min()
    b = [x.body_control_telemetry for x in m]
    bias = np.array([x.imu_accel_bias_xy for x in b])
    iff = np.array([x.wheel_ff_current_ma for x in b], float)
    off_flag = np.array([x.motors_off for x in b])
    brake = np.array([x.active_brake for x in b])
    vis_upd = np.array([x.vision_update for x in b])
    samples = np.array([getattr(x, n).current_telemetry.current_samples_ma for x in m
                        for n in ("front_left_motor",)], float)
    merr = sum(getattr(x, n).master_error for x in m for n in
               ("front_left_motor", "back_left_motor", "back_right_motor", "front_right_motor"))
    pos = np.array([x.pos_est for x in b])
    print(f"extended: {len(m)} frames over {tr.max() - tr.min():.1f} s robot time ({len(m) / (tr.max() - tr.min()):.1f} Hz); "
          f"robot dt median {np.median(dt):.1f} ms, max {dt.max():.0f} ms, gaps > 30 ms: {int((dt > 30).sum())}; "
          f"arrival jitter p95 {np.percentile(off, 95):.1f} ms, max {off.max():.0f} ms")
    print(f"  accel bias populated: {bool(np.any(bias != 0))} (mean {bias.mean(0).round(4)}); "
          f"FF current max {np.abs(iff).max():.0f} mA; current_samples width {samples.shape[1]} "
          f"(nonzero {bool(np.any(samples))}); vision applied {int(vis_upd.sum())} ({vis_upd.sum() / (tr.max() - tr.min()):.1f} Hz)")
    print(f"  motors_off frames {int(off_flag.sum())}/{len(m)}, active_brake {int(brake.sum())}, motor master errors {merr}; "
          f"pose start {pos[0].round(3)}, end {pos[-1].round(3)}")
    bm = msgs[basic]
    if bm:
        flags = [k for k in dir(bm[0]) if k.endswith("_error") and not k.startswith("_")]
        bad = sorted({k for x in bm for k in flags if getattr(x, k)})
        print(f"  basic: battery {bm[0].battery_percent}% -> {bm[-1].battery_percent}%, error flags set: {bad or 'none'}")
        if bad:
            problems.append(f"error flags {bad}")
    if msgs[err]:
        texts = defaultdict(int)
        for x in msgs[err]:
            texts[bytes(x.error_message).split(b"\0")[0].decode(errors="replace") if hasattr(x, "error_message")
                  else str(x)[:60]] += 1
        print(f"  error telemetry: {dict(texts)}")
    # gaps while driving (motors on on both sides of the gap) fail; gaps with the motors off are reported
    o = np.argsort(tr)
    on = off_flag[o] == 0
    drive_gaps = dt[(dt > 30) & on[:-1] & on[1:]]
    if len(drive_gaps):
        problems.append(f"telemetry gap while driving {drive_gaps.max():.0f} ms ({len(drive_gaps)}x)")
    elif dt.max() > 30:
        print(f"  note: {int((dt > 30).sum())} telemetry gap(s) up to {dt.max():.0f} ms, all with the motors off")
    if merr:
        problems.append("motor master error")
    if not np.any(bias != 0):
        problems.append("accel bias all zero")
    print("RESULT:", "OK" if not problems else "PROBLEMS: " + "; ".join(problems))
    return 0 if not problems else 1


if __name__ == "__main__":
    sys.exit(main())
