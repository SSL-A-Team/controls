"""Record robot ExtendedTelemetry (body + all motor fields) to an npz for offline analysis.

Runs alongside a test script; stop with Ctrl-C or --duration.

    python analysis/ros_scripts/telem_record.py -r 2 --duration 20 --out /tmp/rec.npz

Columns (see COLUMNS): robot time, gyro z, vision position (0 when no update this frame),
position and local velocity estimate, body control mode, age (s) of the vision measurement the
EKF applied this frame and whether it was too old to use, then per motor (FL, BL, BR, FR):
encoder speed, hall speed, speed setpoint, current setpoint, measured current (mean
of the 20 samples, unsigned), bus voltage, motor voltage command, motion type,
torque_limited; then the controller stage fields: trajectory position / velocity
(global, sampled after the control tick), planned acceleration (robot frame), vel_u
(global) and accel_u (robot frame, motor side), plus the motors' master_error; then the
truth fields: accelerometer x/y as the estimator used it and its learned bias (raw = acc +
bias), the feed-forward current sent to each wheel after the clamp (A), and the active
brake / motors off / FF clamp flags (NaN on firmware without them).
"""

from __future__ import annotations

import argparse
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node

from ateam_radio_msgs.msg import ExtendedTelemetry

MOTORS = ("front_left_motor", "back_left_motor", "back_right_motor", "front_right_motor")
MOTOR_FIELDS = ("enc", "hall", "vel_sp", "i_sp", "i_meas", "vbus", "vmot", "mct", "tlim")
COLUMNS = (["t_host", "t_robot", "gyro", "vis_x", "vis_y", "vis_th", "vis_upd", "x", "y", "th",
            "vx_l", "vy_l", "vw_l", "bcm", "vis_age", "vis_old"]
           + [f"{f}{i}" for i in range(4) for f in MOTOR_FIELDS]
           + [f"{g}_{a}" for g in ("traj_pos", "traj_vel", "traj_acc", "vel_u", "acc_u") for a in "xyw"]
           + [f"merr{i}" for i in range(4)]
           + ["acc_x", "acc_y", "acc_bias_x", "acc_bias_y"]
           + [f"iff{i}" for i in range(4)]
           + ["active_brake", "motors_off", "ff_clamped"])


def telem_row(m):
    """One COLUMNS row from an ExtendedTelemetry message (t_host = now)."""
    b = m.body_control_telemetry
    row = [time.monotonic(), ((m.timestamp_us_hi << 32) | m.timestamp_us_lo) * 1e-6, b.imu_gyro_w,
           *b.vision_pos[:3], float(b.vision_update), *b.pos_est[:3],
           *b.vel_est[:3], float(b.body_control_mode),
           b.vision_insert_age_us * 1e-6, float(b.vision_old)]
    for name in MOTORS:
        mot = getattr(m, name)
        c, v = mot.current_telemetry, mot.velocity_telemetry
        samples = list(c.current_samples_ma)
        row += [v.wheel_vel_rads, c.hall_vel_est_drads / 10.0, v.vel_setpoint_rads,
                c.current_setpoint_ma / 1000.0, (sum(samples) / len(samples) / 1000.0) if samples else 0.0,
                c.bus_voltage_mv / 1000.0, c.motor_voltage_cmd_mv / 1000.0,
                float(mot.motion_control_type), float(mot.torque_limited)]
    for f in (b.traj_pos, b.traj_vel, b.traj_accel, b.vel_u, b.accel_u):
        row += list(f[:3])
    row += [float(getattr(m, name).master_error) for name in MOTORS]
    # Truth fields (NaN with firmware that does not send them): the accelerometer as the
    # estimator used it and its learned bias (raw = acc + bias), the feed-forward current
    # sent to each wheel (A), and which output stage commanded the wheels.
    acc = list(b.imu_accel_xy[:2])
    bias = list(getattr(b, "imu_accel_bias_xy", []))[:2]
    iff = list(getattr(b, "wheel_ff_current_ma", []))[:4]
    row += acc + bias + [math.nan] * (2 - len(bias))
    row += [i / 1000.0 for i in iff] + [math.nan] * (4 - len(iff))
    row += [float(getattr(b, f)) if hasattr(b, f) else math.nan
            for f in ("active_brake", "motors_off", "ff_current_clamped")]
    return row


class Recorder(Node):
    def __init__(self, robot):
        super().__init__("telem_record")
        self.rows = []
        self.create_subscription(ExtendedTelemetry, f"/robot_feedback/extended/robot{robot}", self.cb, 200)

    def cb(self, m):
        self.rows.append(telem_row(m))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-r", "--robot", type=int, default=2)
    ap.add_argument("--duration", type=float, default=30.0)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    rclpy.init()
    node = Recorder(args.robot)
    end = time.monotonic() + args.duration
    try:
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        np.savez(args.out, data=np.array(node.rows, dtype=float), columns=np.array(COLUMNS))
        print(f"saved {len(node.rows)} rows to {args.out}")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
