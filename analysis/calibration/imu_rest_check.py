"""IMU at rest: gyro bias, noise and heading drift (CONTROLS_TEST_PLAN 1.1).

Records extended telemetry with the robot still (motors off, no commands) and reports
gyro mean / std, the heading drift integrating the gyro alone, and the slope and
peak-to-peak of the fused (vision + gyro) heading estimate. Run from controls/ with
ROS sourced.

    python3 analysis/calibration/imu_rest_check.py -r 2
    python3 analysis/calibration/imu_rest_check.py --npz /tmp/imu_rest.npz   # re-analyze

Fail -> recalibrate the IMU (hold ENTER while powering on, robot upright and still).
"""
import argparse
import subprocess
import sys

import numpy as np

GYRO_MEAN_MAX = 0.010   # rad/s
GYRO_STD_MAX = 0.005    # rad/s
GYRO_DRIFT_MAX = 1.0    # deg/min


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-r", "--robot", type=int, default=2)
    ap.add_argument("--duration", type=float, default=30.0)
    ap.add_argument("--out", default="/tmp/imu_rest.npz")
    ap.add_argument("--npz", default=None, help="analyze an existing telem_record.py recording")
    args = ap.parse_args()

    path = args.npz
    if path is None:
        path = args.out
        print(f"recording {args.duration:g} s at rest (keep the robot still) ...", flush=True)
        subprocess.run([sys.executable, "analysis/ros_scripts/telem_record.py", "-r", str(args.robot),
                        "--duration", str(args.duration), "--out", path], check=True)

    d = np.load(path, allow_pickle=True)
    c, a = list(d["columns"]), d["data"]
    g = lambda k: a[:, c.index(k)]  # noqa: E731
    if len(a) < 100:
        raise SystemExit(f"only {len(a)} telemetry rows: is extended telemetry on?")
    t, gyro, th = g("t_robot"), g("gyro"), np.unwrap(g("th"))
    moving = np.any(np.stack([np.abs(g(f"i_sp{i}")) for i in range(4)], 1) > 0.05, 1)
    if moving.mean() > 0.01:
        print(f"WARNING: wheel current commanded in {100 * moving.mean():.0f}% of rows; "
              "the robot should be idle")
    span = t[-1] - t[0]
    mean, std = gyro.mean(), gyro.std()
    drift = np.degrees(mean) * 60.0
    slope = np.degrees(np.polyfit(t - t[0], th, 1)[0]) * 60.0
    ptp = np.ptp(th)
    ok = abs(mean) < GYRO_MEAN_MAX and std < GYRO_STD_MAX and abs(drift) < GYRO_DRIFT_MAX
    print(f"{span:.0f} s at rest, {len(a)} rows")
    print(f"  gyro mean   {1e3 * mean:+7.2f} mrad/s  (|.| < {1e3 * GYRO_MEAN_MAX:g})")
    print(f"  gyro std    {1e3 * std:7.2f} mrad/s  (< {1e3 * GYRO_STD_MAX:g})")
    print(f"  gyro drift  {drift:+7.2f} deg/min (|.| < {GYRO_DRIFT_MAX:g}, gyro alone)")
    print(f"  fused heading slope {slope:+.3f} deg/min, ptp {1e3 * ptp:.1f} mrad")
    print("PASS" if ok else "FAIL: recalibrate the IMU (hold ENTER while powering on, robot still)")


if __name__ == "__main__":
    main()
