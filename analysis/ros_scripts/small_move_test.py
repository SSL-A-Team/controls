"""Small precise move test with a fast safety monitor.

Holds the robot at its starting position, then moves back and forth between HOME
and HOME + (dx, dy, dtheta) in BCM_GLOBAL_POSITION with conservative trajectory
limits, logging telemetry to an .npz.

Safety: on every ExtendedTelemetry message (and on a 500 Hz watchdog timer) the
monitor checks the position box, heading, speeds, wheel current setpoints, motor
errors, vision freshness and telemetry staleness. On any violation it latches
and publishes BCM_OFF at the timer rate until the script exits.

    ros2 launch ateam_bringup bringup_physical_core.launch.py controls_enabled_wheel_vel:=True
    python analysis/ros_scripts/small_move_test.py -r 2 --dx 0.05 --dtheta-deg 15 --cycles 3
"""

from __future__ import annotations

import argparse
import math
import os
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from ateam_msgs.msg import RobotMotionCommand
from ateam_radio_msgs.msg import ExtendedTelemetry
from telem_record import telem_row

MOTORS = ("front_left_motor", "back_left_motor", "back_right_motor", "front_right_motor")
# raw IMU accelerometer (m/s^2, robot frame, before the estimator's bias correction), appended
# after the telem_record columns when recording with record_imu
IMU_COLUMNS = ["imu_ax", "imu_ay"]


class SafetyLimits:
    """Tether box relative to the start position, plus the absolute field box below.

    Untethered: set TDP_AREA="cx,cy,length,width[,yaw_deg]" (field coordinates, m) and
    the absolute box becomes that rectangle, for this script and every subclass and
    subprocess. TDP_MAX_SPEED (m/s) raises the speed trip. Unset, behaviour is unchanged."""
    xy_abs = 0.25
    heading_abs = math.radians(95.0)
    field_x = (-0.25, 0.25)  # m, absolute tether box
    field_y_abs = 0.25     # m, absolute tether box
    speed = 0.8            # m/s, KF estimate (0.2 m moves peak ~0.6)
    ang_speed = 4.0        # rad/s, gyro
    wheel_current = 6.8    # A, motor current setpoint (wheel firmware clamps at 6.65 A)
    wheel_speed = 60.0     # rad/s, encoder
    telem_stale_s = 0.8    # robot radio TX stalls ~0.5 s every 1-2 min; firmware stops itself at 0.5 s without commands
    vision_stale_s = 0.8   # from telemetry vision_update, so it sees the same radio stalls; firmware holds at 0.5 s

    def __init__(self):
        self.area = None
        area = os.environ.get("TDP_AREA", "").strip()
        if area:
            v = [float(x) for x in area.split(",")]
            if len(v) not in (4, 5):
                raise SystemExit(f"TDP_AREA must be 'cx,cy,length,width[,yaw_deg]', got {area!r}")
            self.area = (v[0], v[1], v[2] / 2.0, v[3] / 2.0, math.radians(v[4]) if len(v) == 5 else 0.0)
            self.xy_abs = 2.0 * max(v[2], v[3])  # the area itself is the limit
        if os.environ.get("TDP_MAX_SPEED"):
            self.speed = float(os.environ["TDP_MAX_SPEED"])

    def inside(self, p, margin=0.0):
        """Is field point p (x, y, ...) inside the absolute box (or TDP_AREA) by margin?"""
        if self.area is not None:
            cx, cy, hl, hw, yaw = self.area
            dx, dy = p[0] - cx, p[1] - cy
            lx = math.cos(yaw) * dx + math.sin(yaw) * dy
            ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
            return abs(lx) < hl - margin and abs(ly) < hw - margin
        return self.field_x[0] + margin < p[0] < self.field_x[1] - margin and abs(p[1]) < self.field_y_abs - margin


class SmallMoveTest(Node):
    def __init__(self, args, record=False, record_imu=False):
        super().__init__("small_move_test")
        self.args = args
        # record=True: also keep every ExtendedTelemetry message as a telem_record row;
        # record_imu=True appends the raw IMU accelerometer x, y (IMU_COLUMNS) to each row
        self.record = record
        self.record_imu = record_imu
        self.rows = []
        self.lim = SafetyLimits()
        self.cmd_pub = self.create_publisher(
            RobotMotionCommand, f"/robot_motion_commands/robot{args.robot}", 10)
        self.create_subscription(
            ExtendedTelemetry, f"/robot_feedback/extended/robot{args.robot}", self.on_telem, 50)
        self.tripped: str | None = None
        self.last_telem = None
        self.last_vision = None
        self.pos = None
        self.start = None
        # absolute heading the tether heading limit is measured from (None: start heading)
        self.heading_ref = None
        self.latest_wheel_vel = None
        self.target = None
        self.t0 = time.monotonic()
        self.log = []
        self._tick = 0
        self.create_timer(0.005, self.on_timer)

    # ---------------- safety ----------------
    def trip(self, reason: str):
        if self.tripped is None:
            self.tripped = reason
            self.get_logger().error(f"SAFETY TRIP: {reason} -> BCM_OFF")
        self.send_off()

    def send_off(self):
        msg = RobotMotionCommand()
        msg.body_control_mode = RobotMotionCommand.BCM_OFF
        msg.kick_request = RobotMotionCommand.KR_DISABLE
        self.cmd_pub.publish(msg)

    def watchdog(self):
        now = time.monotonic()
        if self.tripped:
            self.send_off()
            return
        if self.target is not None:
            if self.last_telem is None or now - self.last_telem > self.lim.telem_stale_s:
                self.trip("telemetry stale")
            elif self.last_vision is None or now - self.last_vision > self.lim.vision_stale_s:
                self.trip("vision stale")

    def on_telem(self, msg):
        now = time.monotonic()
        if self.record:
            row = telem_row(msg)
            if self.record_imu:
                acc = list(getattr(msg.body_control_telemetry, "imu_accel_xy", []))[:2]
                row += acc + [float("nan")] * (2 - len(acc))
            self.rows.append(row)
        self.last_telem = now
        b = msg.body_control_telemetry
        if b.vision_update:
            self.last_vision = now
        pos = np.array(b.pos_est[:3], dtype=float)
        vel = np.array(b.vel_est[:3], dtype=float)
        gyro = float(b.imu_gyro_w)
        cur = np.array([getattr(msg, m).current_telemetry.current_setpoint_ma for m in MOTORS]) / 1000.0
        wv = np.array([getattr(msg, m).velocity_telemetry.wheel_vel_rads for m in MOTORS])
        err = any(getattr(msg, m).master_error for m in MOTORS)
        self.pos = pos
        self.latest_wheel_vel = wv
        traj = np.array(b.traj_pos[:3], dtype=float)
        self.log.append(np.concatenate([[now - self.t0], pos, vel, [gyro], cur, wv, traj,
                                        np.array(b.vel_u[:3]), np.array(b.accel_u[:3]),
                                        self.target if self.target is not None else np.full(3, np.nan),
                                        [float(b.vision_update), float(b.body_control_mode)],
                                        [getattr(msg, m).velocity_telemetry.vel_setpoint_rads for m in MOTORS],
                                        [getattr(msg, m).motion_control_type for m in MOTORS],
                                        [((msg.timestamp_us_hi << 32) | msg.timestamp_us_lo) * 1e-6]]))
        if self.target is None or self.tripped:
            return
        L = self.lim
        d = pos - self.start
        if not L.inside(pos) or abs(d[0]) > L.xy_abs or abs(d[1]) > L.xy_abs:
            self.trip(f"position out of {'TDP_AREA' if L.area else 'box'} {pos[:2]} (start {self.start[:2]})")
        elif abs(dh := math.remainder(pos[2] - (self.start[2] if self.heading_ref is None else self.heading_ref),
                                      2 * math.pi)) > L.heading_abs:
            self.trip(f"heading {math.degrees(dh):.1f} deg from reference")
        elif math.hypot(vel[0], vel[1]) > L.speed:
            self.trip(f"speed {math.hypot(vel[0], vel[1]):.2f} m/s")
        elif abs(gyro) > L.ang_speed:
            self.trip(f"gyro {gyro:.2f} rad/s")
        elif np.max(np.abs(cur)) > L.wheel_current:
            self.trip(f"wheel current {cur}")
        elif np.max(np.abs(wv)) > L.wheel_speed:
            self.trip(f"wheel speed {wv}")
        elif err:
            self.trip("motor master error")

    def on_timer(self):
        self.watchdog()
        self._tick += 1
        if self._tick % 2 == 0:
            self.publish()

    # ---------------- command ----------------
    def publish(self):
        if self.tripped or self.target is None:
            self.send_off()
            return
        a = self.args
        msg = RobotMotionCommand()
        msg.body_control_mode = RobotMotionCommand.BCM_GLOBAL_POSITION
        msg.pose.x, msg.pose.y, msg.pose.theta = map(float, self.target)
        msg.limit_vel_linear = a.vmax
        msg.limit_acc_linear = a.amax
        msg.limit_vel_angular = a.wmax
        msg.limit_acc_angular = a.alphamax
        msg.kick_request = RobotMotionCommand.KR_DISABLE
        self.cmd_pub.publish(msg)


def spin_for(node, seconds):
    """ROS spins in a background thread; just wait, returning early on a trip."""
    end = time.monotonic() + seconds
    while time.monotonic() < end and rclpy.ok():
        if node.tripped:
            return False
        time.sleep(0.005)
    return node.tripped is None


def make_parser():
    ap = argparse.ArgumentParser()
    ap.add_argument("-r", "--robot", type=int, default=2)
    ap.add_argument("--dx", type=float, default=0.05)
    ap.add_argument("--dy", type=float, default=0.0)
    ap.add_argument("--dtheta-deg", type=float, default=15.0)
    ap.add_argument("--cycles", type=int, default=3)
    ap.add_argument("--hold", type=float, default=1.5, help="seconds at each end")
    ap.add_argument("--vmax", type=float, default=0.3)
    ap.add_argument("--amax", type=float, default=1.0)
    ap.add_argument("--wmax", type=float, default=2.0)
    ap.add_argument("--alphamax", type=float, default=6.0)
    ap.add_argument("--heading-ref", type=float, default=None,
                    help="absolute heading (rad) the +/-95 deg tether limit is measured from; default: start heading")
    ap.add_argument("--home", type=str, default=None,
                    help="absolute home position 'x,y,theta' to move to (and hold) before the cycles; default: current position")
    ap.add_argument("--box", type=float, default=0.25,
                    help="absolute tether box half-width (m) in field x and y")
    ap.add_argument("--square", action="store_true",
                    help="drive the square home -> +dx -> +dx+dy -> +dy -> home (heading fixed), --cycles laps")
    ap.add_argument("--sine-period", type=float, default=0.0,
                    help="if > 0: sweep the target home -> away -> home sinusoidally (period s) for --cycles periods")
    ap.add_argument("--out", type=str, default="analysis/data/small_move")
    return ap


def wait_for_telemetry(node, timeout=10.0):
    """Wait for telemetry carrying a vision update; False if none within timeout."""
    end = time.monotonic() + timeout
    while (node.pos is None or node.last_vision is None) and time.monotonic() < end:
        time.sleep(0.01)
    return node.pos is not None and node.last_vision is not None


def wait_for_fresh_vision(node, timeout=10.0, settle=0.5, max_age=0.25):
    """Wait until vision updates have arrived steadily (none older than max_age) for
    settle seconds, e.g. before retrying after a vision-stale trip. False on timeout."""
    end = time.monotonic() + timeout
    since = None
    while time.monotonic() < end:
        now = time.monotonic()
        if node.last_vision is not None and now - node.last_vision < max_age:
            since = now if since is None else since
            if now - since >= settle:
                return True
        else:
            since = None
        time.sleep(0.01)
    return False


def run_move(node, args):
    """One test with node.args = args: drive to and hold home, then the cycles (or square
    laps or sine sweep). The node must already be receiving telemetry. Returns
    (code, reason): 0 done, 1 refused (outside the tether box or TDP_AREA), 2 tripped
    (reason is the trip). Leaves the robot commanded off (target None)."""
    node.args = args
    node.tripped = None
    node.target = None
    try:
        return _run_move(node, args)
    finally:
        node.target = None


def _run_move(node, args):
    spin_for(node, 0.5)
    node.start = node.pos.copy()
    node.heading_ref = node.start[2] if args.heading_ref is None else args.heading_ref
    home = node.pos.copy() if args.home is None else np.array([float(v) for v in args.home.split(",")])
    away = home + np.array([args.dx, args.dy, math.radians(args.dtheta_deg)])
    away[2] = math.remainder(away[2], 2 * math.pi)
    L = node.lim
    if L.area is None:  # tethered: --box around the field origin
        L.field_x = (-args.box, args.box)
        L.field_y_abs = args.box
        L.xy_abs = 2.0 * args.box
    max_step = L.xy_abs - 0.04
    if (abs(args.dx) > max_step or abs(args.dy) > max_step or abs(args.dtheta_deg) > 91 or args.hold > 10
            or not all(L.inside(p, 0.01) for p in (home, away))
            or np.any(np.abs((np.array([home, away]) - node.start)[:, :2]) > L.xy_abs - 0.01)
            or any(abs(math.remainder(p[2] - node.heading_ref, 2 * math.pi)) > math.radians(91) for p in (home, away))
            or (args.square and np.any(np.abs(home[:2] + np.array([args.dx, args.dy]) - node.start[:2]) > L.xy_abs - 0.01))):
        reason = "move too large for the " + ("TDP_AREA" if L.area else "tether box")
        node.get_logger().error(reason)
        return 1, reason
    node.get_logger().info(f"home {home}, away {away}")
    node.target = home
    ok = spin_for(node, args.hold if args.home is None else max(args.hold, 4.0))
    if args.square:
        corners = [home + np.array(c) for c in ((args.dx, 0.0, 0.0), (args.dx, args.dy, 0.0), (0.0, args.dy, 0.0), (0.0, 0.0, 0.0))]
        for lap in range(args.cycles):
            for i, c in enumerate(corners):
                if not ok:
                    break
                node.get_logger().info(f"lap {lap + 1} corner {i + 1}: {c}")
                node.target = c
                ok = spin_for(node, args.hold)
    if args.sine_period > 0:
        node.get_logger().info(f"sine sweep: {args.cycles} x {args.sine_period} s")
        delta = away - home
        delta[2] = math.remainder(delta[2], 2 * math.pi)
        t_start = time.monotonic()
        while ok and (t := time.monotonic() - t_start) < args.cycles * args.sine_period:
            node.target = home + delta * 0.5 * (1.0 - math.cos(2.0 * math.pi * t / args.sine_period))
            ok = spin_for(node, 0.01)
        node.target = home
        ok = ok and spin_for(node, args.hold)
    for i in range(args.cycles if args.sine_period <= 0 and not args.square else 0):
        if not ok:
            break
        node.get_logger().info(f"cycle {i + 1}: -> away")
        node.target = away
        ok = spin_for(node, args.hold)
        if not ok:
            break
        node.get_logger().info(f"cycle {i + 1}: -> home")
        node.target = home
        ok = spin_for(node, args.hold)
    return (0, None) if node.tripped is None else (2, node.tripped)


def main():
    args = make_parser().parse_args()

    rclpy.init()
    node = SmallMoveTest(args)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        node.get_logger().info("waiting for telemetry + vision")
        if not wait_for_telemetry(node):
            node.get_logger().error("no telemetry/vision; aborting")
            return 1
        return run_move(node, args)[0]
    finally:
        node.target = None
        for _ in range(20):
            node.send_off()
            time.sleep(0.01)
        out = Path(args.out)
        out.mkdir(parents=True, exist_ok=True)
        f = out / time.strftime("small_move_%Y%m%d_%H%M%S.npz")
        np.savez(f, data=np.array(node.log), tripped=str(node.tripped))
        node.get_logger().info(f"saved {f}; tripped={node.tripped}")
        executor.shutdown()
        spin_thread.join(timeout=1.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
