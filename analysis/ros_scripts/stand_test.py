"""Robot-on-stand output stage test (wheels free, robot must NOT touch the ground).

Runs a sequence of local-frame commands with the robot on the stand and records the
extended telemetry, with a fast safety monitor. No vision is needed (keep the robot
out of the camera view, or vision far from its last position trips the monitor).

Sequences (--test):
  kinematics  LOCAL_VELOCITY plateaus +-x, +-y (and +-w with the angular feedback
              bypassed): wheel order, sign, ratio (S9) and speed loop tracking (S12).
  speed-step  LOCAL_VELOCITY steps with a high acceleration limit: speed loop step
              response (S12, S13) and the encoder model lead (S11).
  accel       LOCAL_ACCEL_OPEN_LOOP symmetric pulses (+a, -a, 0) per axis: pure
              feed-forward path (S7-S10, S13) with no feedback.
  hold        LOCAL_VELOCITY zero: wheel speed / current noise at rest.

On the stand the gyro reads ~0 while the wheels "turn" the robot, so the angular
rate feedback of LOCAL_VELOCITY (w + VEL_K * (w - gyro), VEL_K = 2) triples the
angular output. The script refuses w-axis velocity commands unless the stage-test
firmware has W_FB bypassed (--bypass 32). Open-loop acceleration has no feedback
and is allowed (its velocity, the integrated acceleration, still goes to the wheel
speed loops unless --wheel-loop off).

    python analysis/ros_scripts/stand_test.py -r 2 --test kinematics --bypass 32
    python analysis/ros_scripts/stand_test.py -r 2 --test accel --wheel-loop off
    python analysis/ros_scripts/stand_test.py --analyze analysis/data/stand/stand_kinematics_*.npz

--bypass sets the stage bypass mask (radio parameter DEBUG_CONTROL_STAGE_BYPASS_BIT_MASK,
`stage-test` firmware only; bits ENC_MODEL 1, ACCEL_FF 2, FRICTION_FF 4, ROT_COMP 8,
XY_FB 16, W_FB 32, ANTI_JITTER 64, SLOPE_LIMIT 128) and clears it at the end.
--wheel-loop on/off sets the radio bridge's `controls_enabled.wheel_vel` (off: the motors
run pure current feed-forward) and restores it at the end.
"""

from __future__ import annotations

import argparse
import math
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "calibration"))

W_FB_BIT = 32
X, Y, W = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)


class Limits:
    wheel_current = 6.8     # A, |current setpoint| (wheel firmware clamps at 6.65 A)
    wheel_current_meas = 7.5  # A, mean measured current (sense ripples ~+-0.4 A at the 6.65 A clamp)
    wheel_speed = 70.0      # rad/s, encoder (~2.1 m/s at the wheel)
    telem_stale_s = 0.4
    vision_move_m = 0.05    # robot seen by vision and moved: it is off the stand
    # --floor: short open-loop pulses on the ground, tethered by vision
    floor_move_m = 0.10
    floor_turn_rad = 0.52
    floor_vision_stale_s = 0.5


def sequence(test, level, accel_level, w_level, pulse, settle=1.0):
    """[(name, mode, vector, duration s)], mode 'vel' or 'acc' (local frame)."""
    seq = [("settle", "vel", (0, 0, 0), settle)]
    if test == "kinematics":
        for name, axis, lv in (("+x", X, level), ("-x", X, -level), ("+y", Y, level), ("-y", Y, -level),
                               ("+w", W, w_level), ("-w", W, -w_level)):
            seq += [(name, "vel", tuple(lv * a for a in axis), 2.5), ("zero", "vel", (0, 0, 0), 1.5)]
    elif test == "speed-step":
        for name, axis, lv in (("+x", X, level), ("+y", Y, level), ("+w", W, w_level)):
            seq += [(name, "vel", tuple(lv * a for a in axis), 1.5), ("zero", "vel", (0, 0, 0), 1.5),
                    (name.replace("+", "-"), "vel", tuple(-lv * a for a in axis), 1.5), ("zero", "vel", (0, 0, 0), 1.5)]
    elif test == "accel":
        for name, axis, lv in (("x", X, accel_level), ("y", Y, accel_level), ("w", W, accel_level * 10.0)):
            for sgn in (1, -1):
                v = tuple(sgn * lv * a for a in axis)
                seq += [(f"{'+-'[sgn < 0]}a{name}", "acc", v, pulse),
                        (f"{'-+'[sgn < 0]}a{name}", "acc", tuple(-c for c in v), pulse),
                        ("coast", "acc", (0, 0, 0), 1.0)]
    elif test == "hold":
        seq += [("hold", "vel", (0, 0, 0), 10.0)]
    return seq


def ros_param(action, value=None):
    cmd = ["ros2", "param", action, "/radio_bridge", "controls_enabled.wheel_vel"]
    if value is not None:
        cmd.append(value)
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
    return r.stdout.strip()


def run(args):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node

    from ateam_msgs.msg import RobotMotionCommand
    from ateam_radio_msgs.msg import ExtendedTelemetry
    from common import DEBUG_CONTROL_STAGE_BYPASS_BIT_MASK, set_param
    from telem_record import COLUMNS, MOTORS, telem_row

    if args.floor and args.test != "accel":
        raise SystemExit("--floor only runs the open-loop accel pulses")
    seq = sequence(args.test, args.level, args.accel, args.w, args.pulse, args.settle)
    if any(m == "vel" and v[2] != 0 for _, m, v, _ in seq) and not args.bypass & W_FB_BIT:
        raise SystemExit("w-axis velocity commands on the stand need the angular feedback bypassed "
                         "(stage-test firmware, --bypass 32)")
    import stage_model as sm
    vel2wheel = sm.Model().vel2wheel
    peak_wheel = max(np.abs(vel2wheel @ np.array(v, float)).max() for _, m, v, _ in seq if m == "vel")
    if peak_wheel > Limits.wheel_speed * 0.8:
        raise SystemExit(f"commanded wheel speed {peak_wheel:.0f} rad/s too close to the {Limits.wheel_speed} limit")

    class StandTest(Node):
        def __init__(self):
            super().__init__("stand_test")
            self.pub = self.create_publisher(RobotMotionCommand, f"/robot_motion_commands/robot{args.robot}", 10)
            self.create_subscription(ExtendedTelemetry, f"/robot_feedback/extended/robot{args.robot}", self.on_telem, 200)
            self.rows, self.seg = [], -1
            self.cmd = None  # (mode, vector)
            self.tripped = None
            self.last_telem = None
            self.vision0 = None
            self.last_vision = None
            self.create_timer(0.01, self.on_timer)

        def trip(self, why):
            if self.tripped is None:
                self.tripped = why
                self.get_logger().error(f"SAFETY TRIP: {why} -> BCM_OFF")
            self.send(None)

        def on_telem(self, m):
            self.last_telem = time.monotonic()
            row = telem_row(m)
            self.rows.append(row + [float(self.seg)] + list(self.cmd[1] if self.cmd else (np.nan,) * 3))
            if m.body_control_telemetry.vision_update:
                self.last_vision = time.monotonic()
            if self.cmd is None or self.tripped:
                return
            i_sp = np.array([abs(getattr(m, n).current_telemetry.current_setpoint_ma) for n in MOTORS]) / 1e3
            samples = [list(getattr(m, n).current_telemetry.current_samples_ma) for n in MOTORS]
            i_meas = np.array([np.mean(s) if s else 0.0 for s in samples]) / 1e3
            wv = np.array([abs(getattr(m, n).velocity_telemetry.wheel_vel_rads) for n in MOTORS])
            b = m.body_control_telemetry
            if args.floor and self.last_vision is not None \
                    and time.monotonic() - self.last_vision > Limits.floor_vision_stale_s:
                self.trip("vision stale (floor test needs vision)")
            if b.vision_update:
                vp = np.array(b.vision_pos[:3])
                self.vision0 = vp if self.vision0 is None else self.vision0
                if args.floor:
                    turn = abs(math.remainder(vp[2] - self.vision0[2], 2 * math.pi))
                    if np.linalg.norm(vp[:2] - self.vision0[:2]) > Limits.floor_move_m or turn > Limits.floor_turn_rad:
                        self.trip(f"left the floor tether ({vp}, start {self.vision0})")
                elif np.linalg.norm(vp[:2] - self.vision0[:2]) > Limits.vision_move_m:
                    self.trip(f"vision sees the robot moving ({vp}); is it on the stand?")
            if i_sp.max() > Limits.wheel_current:
                self.trip(f"wheel current setpoint {i_sp}")
            elif i_meas.max() > Limits.wheel_current_meas:
                self.trip(f"measured wheel current {i_meas}")
            elif wv.max() > Limits.wheel_speed:
                self.trip(f"wheel speed {wv}")
            elif any(getattr(m, n).master_error for n in MOTORS):
                self.trip("motor master error")

        def on_timer(self):
            if self.tripped:
                self.send(None)
                return
            if self.cmd is not None and (self.last_telem is None
                                         or time.monotonic() - self.last_telem > Limits.telem_stale_s):
                self.trip("telemetry stale (extended telemetry DIP switch on?)")
                return
            self.send(self.cmd)

        def send(self, cmd):
            msg = RobotMotionCommand()
            msg.kick_request = RobotMotionCommand.KR_DISABLE
            if cmd is None:
                msg.body_control_mode = RobotMotionCommand.BCM_OFF
            else:
                mode, v = cmd
                if mode == "vel":
                    msg.body_control_mode = RobotMotionCommand.BCM_LOCAL_VELOCITY
                    msg.velocity.x, msg.velocity.y, msg.velocity.theta = map(float, v)
                else:
                    msg.body_control_mode = RobotMotionCommand.BCM_LOCAL_ACCEL_OPEN_LOOP
                    msg.acceleration.x, msg.acceleration.y, msg.acceleration.theta = map(float, v)
                msg.limit_vel_linear, msg.limit_vel_angular = 3.0, 15.0
                msg.limit_acc_linear, msg.limit_acc_angular = args.limit_acc, args.limit_acc * 10.0
            self.pub.publish(msg)

    prev_loop = None
    rclpy.init()
    node = StandTest()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        if args.wheel_loop != "keep":
            prev_loop = "true" if "True" in ros_param("get") else "false"
            ros_param("set", "true" if args.wheel_loop == "on" else "false")
            print(f"wheel speed loop: {ros_param('get')} (was {prev_loop})")
        if args.bypass and not set_param(args.robot, DEBUG_CONTROL_STAGE_BYPASS_BIT_MASK, float(args.bypass)):
            raise SystemExit("could not set the stage bypass mask: is the stage-test firmware flashed?")
        where = "on the floor, tethered (vision on)" if args.floor else "on the stand, wheels free"
        input(f"\nrobot {args.robot} {where}? test '{args.test}', "
              f"{sum(s[3] for s in seq):.0f} s. ENTER to start, Ctrl-C to abort ")
        end = time.monotonic() + 3.0
        while node.last_telem is None and time.monotonic() < end:
            time.sleep(0.01)
        if node.last_telem is None:
            raise SystemExit("no extended telemetry")
        if args.floor:
            end = time.monotonic() + 3.0
            while node.last_vision is None and time.monotonic() < end:
                time.sleep(0.01)
            if node.last_vision is None:
                raise SystemExit("no vision (the floor test is tethered by vision)")
        for i, (name, mode, v, dur) in enumerate(seq):
            if node.tripped:
                break
            print(f"  {name:8s} {mode} {v} for {dur} s")
            node.seg, node.cmd = i, (mode, v)
            t_end = time.monotonic() + dur
            while time.monotonic() < t_end and not node.tripped:
                time.sleep(0.005)
    finally:
        node.cmd = None
        for _ in range(20):
            node.send(None)
            time.sleep(0.01)
        if args.bypass:
            set_param(args.robot, DEBUG_CONTROL_STAGE_BYPASS_BIT_MASK, 0.0)
        if prev_loop is not None:
            ros_param("set", prev_loop)
        out = Path(args.out)
        out.mkdir(parents=True, exist_ok=True)
        f = out / time.strftime(f"stand_{args.test}_%Y%m%d_%H%M%S.npz")
        np.savez(f, data=np.array(node.rows, float), columns=np.array(COLUMNS + ["seg", "cmd_x", "cmd_y", "cmd_w"]),
                 seq=np.array([f"{n}|{m}|{v[0]},{v[1]},{v[2]}|{d}" for n, m, v, d in seq]),
                 bypass=args.bypass, wheel_loop=args.wheel_loop, tripped=str(node.tripped))
        print(f"saved {f}; tripped={node.tripped}")
        ex.shutdown()
        node.destroy_node()
        rclpy.shutdown()
    return 0 if node.tripped is None else 2


def analyze(path):
    """Per plateau: wheel speeds vs the kinematic expectation, speed-loop error and current."""
    import stage_model as sm
    d = np.load(path, allow_pickle=True)
    cols = list(d["columns"])
    a = np.array(d["data"], float)
    g = lambda k: a[:, cols.index(k)]  # noqa: E731
    seq = [s.split("|") for s in d["seq"]]
    model = sm.Model()
    print(f"{path}: {len(a)} rows, bypass {int(d['bypass'])}, wheel loop {d['wheel_loop']}, tripped {d['tripped']}")
    enc = np.stack([g(f"enc{i}") for i in range(4)], 1)
    sp = np.stack([g(f"vel_sp{i}") for i in range(4)], 1)
    isp = np.stack([g(f"i_sp{i}") for i in range(4)], 1)
    imeas = np.stack([g(f"i_meas{i}") for i in range(4)], 1)
    tl = np.stack([g(f"tlim{i}") for i in range(4)], 1)
    t = g("t_robot")
    print(f"\n{'segment':10s} {'expected wheel rad/s (FL BL BR FR)':38s} {'measured':30s} {'ratio':24s} "
          f"{'sp-enc rms':>10s} {'|I| mean A':>12s} {'Imeas':>6s} {'tlim':>4s}")
    worst_ratio = 0.0
    for i, (name, mode, v, _) in enumerate(seq):
        m = g("seg") == i
        if m.sum() < 10:
            continue
        tm = t[m]
        late = m.copy()
        late[m] = tm > tm[0] + 0.5 * (tm[-1] - tm[0])  # second half: plateau
        vec = np.array([float(c) for c in v.split(",")])
        ms = enc[late].mean(0)
        line = f"{name:10s} "
        if mode == "vel" and np.any(vec):
            exp = model.vel2wheel @ vec
            ratio = ms / np.where(np.abs(exp) > 1e-6, exp, np.nan)
            worst_ratio = max(worst_ratio, float(np.nanmax(np.abs(ratio - 1))))
            line += f"{np.array2string(exp, precision=1, suppress_small=True):38s} "
            line += f"{np.array2string(ms, precision=1, suppress_small=True):30s} "
            line += f"{np.array2string(ratio, precision=2):24s} "
        else:
            line += f"{'':38s} {np.array2string(ms, precision=1, suppress_small=True):30s} {'':24s} "
        e = sp[late] - enc[late]
        line += (f"{np.sqrt(np.mean(e ** 2)):10.2f} {np.array2string(np.abs(isp[late]).mean(0), precision=2):>12s} "
                 f"{imeas[late].mean():6.2f} {int(tl[m].sum()):4d}")
        print(line)
    if worst_ratio:
        verdict = "PASS" if worst_ratio < 0.05 else "CHECK wheel order / sign / gear ratio / radius"
        print(f"\nworst wheel speed ratio error on velocity plateaus: {100 * worst_ratio:.1f} %  -> {verdict}")
        print("(a negative ratio is a sign error, ratios near 0 with another wheel too high a swapped order)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-r", "--robot", type=int, default=2)
    ap.add_argument("--test", choices=["kinematics", "speed-step", "accel", "hold"], default="kinematics")
    ap.add_argument("--level", type=float, default=0.5, help="linear velocity plateau (m/s)")
    ap.add_argument("--w", type=float, default=4.0, help="angular velocity plateau (rad/s)")
    ap.add_argument("--accel", type=float, default=1.0,
                    help="open-loop linear accel pulse (m/s^2; w uses 10x in rad/s^2)")
    ap.add_argument("--pulse", type=float, default=0.3, help="accel pulse length (s)")
    ap.add_argument("--settle", type=float, default=1.0,
                    help="zero-velocity settle before the sequence (s); 3.9 puts the first pulse inside the "
                         "1 kHz stage capture (starts 3.8 s after the motors enable)")
    ap.add_argument("--limit-acc", type=float, default=3.0, help="trajectory accel limit for velocity tests")
    ap.add_argument("--bypass", type=int, default=0)
    ap.add_argument("--wheel-loop", choices=["keep", "on", "off"], default="keep")
    ap.add_argument("--floor", action="store_true",
                    help="robot on the floor: vision tether (0.10 m, 30 deg from the start) instead of the stand check; "
                         "open-loop accel pulses only")
    ap.add_argument("--out", default="analysis/data/stand")
    ap.add_argument("--analyze", default=None, help="analyze a saved stand_test npz instead of running")
    args = ap.parse_args()
    if args.analyze:
        analyze(args.analyze)
        return 0
    if args.test == "speed-step":
        args.limit_acc = max(args.limit_acc, 20.0)
    return run(args)


if __name__ == "__main__":
    raise SystemExit(main())
