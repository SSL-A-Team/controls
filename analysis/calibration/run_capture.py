"""Run a capture session: one bag per recording, each checked before the next starts.

For every recording in the session plan:
  1. start capture_bag.sh in its own process session (a test-script interrupt cannot reach it)
     and wait until the recorder is subscribed to the robot's extended telemetry;
  2. run the one recording (the motion scripts write a QA .npz to --qa-dir);
  3. stop the bag (SIGTERM), wait for it to close, and check it: closed cleanly, extended
     telemetry at >= 90 Hz over the recording, motion commands present (driving runs);
  4. check the recording itself from the QA npz: complete, no safety trip, motors never off
     between the first and last drive (a bridge command timeout), no vision dropout;
  5. keep it, or delete the bag and retry once; two failures in a row stop the session.

Kept / discarded recordings go to <session>/capture_log.jsonl; firmware / bridge parameter
snapshots are taken at the start and end of the session. Ctrl-C (SIGINT) stops the running
recording safely (robot off), discards it, closes its bag and exits.

    python3 analysis/calibration/run_capture.py --session analysis/data/capture_bags/s2_15DEC2026
    python3 analysis/calibration/run_capture.py --session ... --only star   # one block
    python3 analysis/calibration/run_capture.py --session ... --dry-run
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
CONTROLS = HERE.parents[1]
sys.path.insert(0, str(HERE))
from common import load, read_meta  # noqa: E402

PY = sys.executable
STOP = {"flag": False}


def plan(robot, qa):
    """(block, name, command, qa npz glob, kind) of every recording, in recording order."""
    cal = "analysis/calibration"
    # heading 0 wherever the experiment leaves the choice (rest, hold, star)
    items = [("rest", "rest_off", [PY, "analysis/ros_scripts/telem_record.py", "-r", robot, "--duration", "120",
                                    "--out", f"{qa}/rest/rest_off.npz"], f"{qa}/rest/rest_off.npz", "rest"),
             ("hold", "hold", [PY, f"{cal}/capture.py", "hold", "-r", robot, "--duration", "30", "--trials", "1",
                               "--heading-ref", "0.0", "--out-dir", f"{qa}/hold"], f"{qa}/hold/*hold1.npz", "move")]
    star = [PY, "-u", f"{cal}/star_profile.py", "-r", robot, "--home", "center", "--heading-ref", "0.0",
            "--directions", "12", "--radius", "auto", "--vmax", "2", "--shuffle", "--resume", "--record-only",
            "--no-pause", "--out-dir", f"{qa}/star"]
    for trial in (1, 2, 3):
        for a in (1.0, 1.5, 2.0):
            tag = f"{round(a * 10):02d}"
            items.append(("star", f"star{trial}_amax{tag}", star + ["--amax", str(a), "--trials", str(trial)],
                          f"{qa}/star/*star{trial}_amax{tag}_*.npz", "move"))
    for trial in (1, 2, 3):
        for a in (2.5, 3.0):
            tag = f"{round(a * 10):02d}"
            items.append(("star_hi", f"star{trial}_amax{tag}", star + ["--amax", str(a), "--trials", str(trial)],
                          f"{qa}/star/*star{trial}_amax{tag}_*.npz", "move"))
    straight = [PY, "-u", f"{cal}/straightaway.py", "-r", robot, "--directions", "1", "--shuffle", "--trials", "1",
                "--record-only", "--no-pause", "--out-dir", f"{qa}/straight"]
    for a in (1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0):
        tag = f"{round(a * 10):02d}"
        items.append(("straight_fwd", f"straight_fwd_amax{tag}", straight + ["--amax", str(a)],
                      f"{qa}/straight/*straight1_amax{tag}_v40.npz", "move"))
    for a in (1.0, 1.5, 1.75, 2.0):
        tag = f"{round(a * 10):02d}"
        few = ["--moves", "1"] if a >= 1.75 else []  # aggressive sideways: one out-and-back only
        items.append(("straight_side", f"straight_side_amax{tag}",
                      straight + ["--amax", str(a), "--dir-offset-deg", "90", "--suffix", "_side"] + few,
                      f"{qa}/straight/*straight1_amax{tag}_v40_side.npz", "move"))
    # diagonal (45 deg robot frame) straightaways, full 4-move runs, ladder until the accel ratio degrades
    for a in (1.5, 2.0, 2.5, 3.0, 3.5):
        tag = f"{round(a * 10):02d}"
        items.append(("straight_diag", f"straight_diag_amax{tag}",
                      straight + ["--amax", str(a), "--dir-offset-deg", "45", "--suffix", "_diag"],
                      f"{qa}/straight/*straight1_amax{tag}_v40_diag.npz", "move"))
    # bandwidth sweeps: series A = identical small-signal settings in every direction (inside the
    # sideways clean envelope, so direction differences are dynamics, not saturation); series B =
    # forward only at its max clean accel (amplitude dependence / linearity of the forward response)
    sweep = [PY, "-u", f"{cal}/capture.py", "sweep", "-r", robot, "--heading-ref", "0.0", "--resume",
             "--periods", "4", "2", "1.5", "1", "0.7", "0.5", "0.35", "--amp", "0.3", "--amp-deg", "60",
             "--alphacap", "8", "--wmax-plan", "6", "--alphamax-plan", "15", "--out-dir", f"{qa}/sweep"]
    small = ["--dirs", "0", "45", "90", "--acap", "0.75", "--amax-plan", "1.5", "--vmax-plan", "1.5",
             "--suffix", "_small"]
    items.append(("sweep", "sweep1_small", sweep + small + ["--trials", "1"], f"{qa}/sweep/*sweep1_small.npz", "move"))
    # trial 2 only over the band that is meaningful at the shared cap (above ~1.4 Hz the 2-5 mm drive is
    # below the motion the controller makes while chasing; forward high frequencies come from series B)
    lowband = [a if a not in ("0.5", "0.35") else None for a in sweep]
    lowband = [a for a in lowband if a is not None]
    items.append(("sweep", "sweep2_small", lowband + small + ["--trials", "2"], f"{qa}/sweep/*sweep2_small.npz", "move"))
    # forward at its max clean accel (accel ratio holds through 3.0 m/s^2, degrades at 3.5)
    # (heading planner limits at the max clean heading accel from the spin ladder: 80 rad/s^2, 15.5 rad/s)
    items.append(("sweep_fwd", "sweep1_fwd30", sweep + ["--dirs", "0", "--acap", "3.0", "--amax-plan", "3.0",
                                                        "--vmax-plan", "2.5", "--alphamax-plan", "80",
                                                        "--wmax-plan", "15.5", "--suffix", "_fwd30", "--trials", "1"],
                  f"{qa}/sweep/*sweep1_fwd30.npz", "move"))
    # heading (spin-in-place) acceleration ladder: +/-170 deg out-and-back turns, 8 legs per recording
    for alpha in (5, 10, 20, 30, 40, 60, 80, 100, 120):
        items.append(("spin", f"spin_alpha{alpha:02d}",
                      [PY, "-u", f"{cal}/spin.py", "-r", robot, "--alphamax", str(alpha), "--resume",
                       "--abort-gyro", "25", "--out-dir", f"{qa}/spin"], f"{qa}/spin/*spin1_alpha{alpha:02d}.npz",
                      "move"))
    # single low-frequency forward/back sweep (0.25 Hz, 300 mm p2p) to show the clean response
    items.append(("sweep_lowf", "sweep_lowf_fwd",
                  [PY, "-u", f"{cal}/capture.py", "sweep", "-r", robot, "--heading-ref", "0.0", "--dirs", "0",
                   "--periods", "4", "--amp", "0.3", "--acap", "0.75", "--amax-plan", "1.5", "--vmax-plan", "1.5",
                   "--trials", "1", "--suffix", "_lowf", "--out-dir", f"{qa}/sweep"],
                  f"{qa}/sweep/*sweep1_lowf.npz", "move"))
    # follow-up sweeps: sideways at its max clean accel, forward amplitude linearity at 1 Hz, forward dense high
    # band with long averaging, forward 3.0 repeat; latency round trip. Heading planner at 80 rad/s^2.
    hdg = ["--alphamax-plan", "80", "--wmax-plan", "15.5"]
    items += [
        ("sweep_more", "sweep1_side15", sweep + ["--dirs", "90", "--acap", "1.5", "--amax-plan", "1.5", "--vmax-plan",
                                                 "1.5", "--suffix", "_side15", "--trials", "1"] + hdg,
         f"{qa}/sweep/*sweep1_side15.npz", "move"),
        ("sweep_more", "sweep1_lin1hz", sweep + ["--dirs", "0", "--periods", "1", "--amps", "0.019", "0.038", "0.076",
                                                 "0.152", "--min-time", "10", "--amax-plan", "3.0", "--vmax-plan", "2.5",
                                                 "--suffix", "_lin1hz", "--trials", "1"] + hdg,
         f"{qa}/sweep/*sweep1_lin1hz.npz", "move"),
        ("sweep_more", "sweep1_dense", sweep + ["--dirs", "0", "--periods", "0.625", "0.5", "0.4", "0.333", "0.286",
                                                "0.25", "--min-time", "20", "--acap", "3.0", "--amax-plan", "3.0",
                                                "--vmax-plan", "2.5", "--suffix", "_dense", "--trials", "1"] + hdg,
         f"{qa}/sweep/*sweep1_dense.npz", "move"),
        ("sweep_more", "sweep2_fwd30", sweep + ["--dirs", "0", "--acap", "3.0", "--amax-plan", "3.0", "--vmax-plan",
                                                "2.5", "--suffix", "_fwd30", "--trials", "2"] + hdg,
         f"{qa}/sweep/*sweep2_fwd30.npz", "move"),
        ("sweep_more", "latency1", [PY, "-u", f"{cal}/capture.py", "latency", "-r", robot, "--heading-ref", "0.0",
                                    "--duration", "60", "--trials", "1", "--out-dir", f"{qa}/latency"],
         f"{qa}/latency/*latency1.npz", "move"),
    ]
    # velocity-mode sweeps (BCM_GLOBAL_VELOCITY, no position planner): same position profile and target accel caps
    # as the position-mode sweeps, so the curves compare directly; the velocity ramp limit is 2x the target's peak
    vel_periods = ["--periods", "4", "2", "1.5", "1", "0.7", "0.5", "0.4", "0.333", "0.286", "0.25", "--min-time", "12"]
    items += [
        # (velocity mode has no heading hold: velocity reversals kick yaw; at 3.0 m/s^2 / 2.5 Hz that grew into a
        # 4.3 rad/s spin, so these run at half the position-mode caps)
        ("sweep_vel", "sweep1_vel_fwd15", sweep + vel_periods + ["--vel", "--vel-amax", "3.0", "--dirs", "0", "--acap",
                                                                "1.5", "--amax-plan", "3.0", "--vmax-plan", "2.5",
                                                                "--suffix", "_vel_fwd15", "--trials", "1"] + hdg,
         f"{qa}/sweep/*sweep1_vel_fwd15.npz", "move"),
        ("sweep_vel", "sweep1_vel_side075", sweep + vel_periods + ["--vel", "--vel-amax", "1.5", "--dirs", "90", "--acap",
                                                                  "0.75", "--amax-plan", "1.5", "--vmax-plan", "1.5",
                                                                  "--suffix", "_vel_side075", "--trials", "1"] + hdg,
         f"{qa}/sweep/*sweep1_vel_side075.npz", "move"),
        ("sweep_vel", "latency1", [PY, "-u", f"{cal}/capture.py", "latency", "-r", robot, "--heading-ref", "0.0",
                                   "--duration", "60", "--trials", "1", "--out-dir", f"{qa}/latency"],
         f"{qa}/latency/*latency1.npz", "move"),
    ]
    # heading bandwidth sweep at the clean heading limit (80 rad/s^2), XY held
    items.append(("sweep_hdg", "sweep1_hdg80",
                  sweep + ["--dirs", "w", "--periods", "4", "2", "1.5", "1", "0.7", "0.5", "0.4", "0.333", "0.25",
                           "--amp-deg", "120", "--alphacap", "80", "--alphamax-plan", "80", "--wmax-plan", "15.5",
                           "--amax-plan", "1.5", "--vmax-plan", "1.0", "--min-time", "10", "--abort-gyro", "20",
                           "--suffix", "_hdg80", "--trials", "1"],
                  f"{qa}/sweep/*sweep1_hdg80.npz", "move"))
    # translate while rotating: diagonal legs with a 170 deg turn during each leg (robot-frame travel direction
    # sweeps forward -> sideways -> backward; exercises rotation compensation), heading 3 rad/s, 10 rad/s^2
    for a in (1.5, 2.5):
        tag = f"{round(a * 10):02d}"
        items.append(("straight_rot", f"straight_rot170_amax{tag}",
                      straight + ["--amax", str(a), "--dtheta-deg", "170", "--wmax", "3.0", "--alphamax", "10.0",
                                  "--abort-gyro", "8.0", "--suffix", "_rot170"],
                      f"{qa}/straight/*straight1_amax{tag}_v40_rot170.npz", "move"))
    # extra sideways runs: 1.25 m/s^2 and a repeat at 1.0 m/s^2 (full 4-move runs)
    for a, name, suffix in ((1.25, "straight_side_amax125", "_side"), (1.0, "straight_side_amax10_r2", "_side_r2")):
        items.append(("straight_side_extra", name,
                      straight + ["--amax", str(a), "--dir-offset-deg", "90", "--suffix", suffix],
                      f"{qa}/straight/*straight1_amax{round(a * 10):02d}_v40{suffix}.npz", "move"))
    # game-style point-to-point driving: random large / medium / small targets at irregular times, some mid-move,
    # 30 rad/s^2, 90 s per trial. 2.0 m/s^2 (one trial) loses tracking on sideways moves (61 mm median peak error vs
    # 14 forward), so the repeated trials run at the 1.5 m/s^2 sideways ceiling
    game = [PY, "-u", f"{cal}/game_drive.py", "-r", robot, "--out-dir", f"{qa}/game"]
    items.append(("game", "game1_amax20", game + ["--trials", "1", "--amax", "2.0"], f"{qa}/game/*game1_amax20.npz", "move"))
    for trial in (1, 2, 3):
        items.append(("game", f"game{trial}_amax15", game + ["--trials", str(trial), "--amax", "1.5"],
                      f"{qa}/game/*game{trial}_amax15.npz", "move"))
    return items


def log(session, **entry):
    entry = dict(time=time.strftime("%Y-%m-%dT%H:%M:%S"), **entry)
    with open(session / "capture_log.jsonl", "a") as f:
        f.write(json.dumps(entry) + "\n")
    print(f"[{entry['time']}] {entry.get('name', '')}: {entry.get('status', '')} {entry.get('note', '')}", flush=True)


def poll(cond, timeout, period=0.2):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(period)
    return cond()


def start_bag(session, name, robot):
    env = dict(os.environ, CAPTURE_SNAPSHOT="0", CAPTURE_BAG_DIR=str(session))
    logf = open(session / f"{name}.bag.log", "w")
    p = subprocess.Popen([str(HERE / "capture_bag.sh"), name, robot], cwd=CONTROLS, env=env, stdout=logf,
                         stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True)
    ready = poll(lambda: f"Subscribed to topic '/robot_feedback/extended/robot{robot}'" in
                 (session / f"{name}.bag.log").read_text() or p.poll() is not None, 30)
    if not ready or p.poll() is not None:
        stop_bag(p)
        return None
    return p


def stop_bag(p):
    if p is None or p.poll() is not None:
        return p is not None and p.returncode == 0
    try:
        os.killpg(p.pid, signal.SIGTERM)
    except ProcessLookupError:
        pass
    if not poll(lambda: p.poll() is not None, 60):
        os.killpg(p.pid, signal.SIGKILL)
        p.wait()
        return False
    return p.returncode == 0


def bag_dir(session, name):
    d = sorted(Path(session).glob(f"{name}_*/"))
    return d[-1] if d else None


def bag_counts(d):
    """{topic: message count} and duration (s) from ros2 bag info."""
    r = subprocess.run(["ros2", "bag", "info", str(d)], capture_output=True, text=True, timeout=120)
    counts = {m.group(1): int(m.group(2)) for m in re.finditer(r"Topic: (\S+) \| Type: \S+ \| Count: (\d+)", r.stdout)}
    dur = re.search(r"Duration:\s+([\d.]+)s", r.stdout)
    return counts, float(dur.group(1)) if dur else 0.0


def check_recording(npz_glob, kind):
    """(ok, note) from the script's QA npz."""
    files = sorted(glob.glob(npz_glob))
    if not files:
        return False, "no QA recording written"
    path = files[-1]
    try:
        t, g = load(path)
    except SystemExit as e:
        return False, str(e)
    dt = np.diff(t)
    note = f"{len(t)} frames, {t[-1] - t[0]:.1f} s, max gap {dt.max() * 1e3:.0f} ms"
    if kind == "rest":
        ok = t[-1] - t[0] > 115 and dt.max() < 0.05 and np.all(g("motors_off") > 0.5)
        return ok, note
    meta, mlog = read_meta(path)
    if not meta.get("complete"):
        return False, note + "; incomplete"
    trips = [e.get("reason", "") for e in mlog if e.get("code")]
    if trips:
        robot = [r for r in trips if r not in ("vision stale", "telemetry stale")]
        return False, note + ("; ROBOT TRIP: " if robot else "; dropout: ") + "; ".join(trips)
    on = np.flatnonzero(g("motors_off") < 0.5)
    if len(on) == 0:
        return False, note + "; robot never driven"
    off_mid = int(g("motors_off")[on[0]:on[-1]].sum())
    if off_mid:
        return False, note + f"; motors off {off_mid} frames mid-drive (command timeout)"
    if any(np.nansum(g(f"merr{i}")) for i in range(4)):
        return False, note + "; ROBOT TRIP: motor master error"
    if np.nansum(g("active_brake")):
        return False, note + "; active brake engaged"
    return True, note


def battery(robot):
    try:
        r = subprocess.run(["ros2", "topic", "echo", "--once", f"/robot_feedback/basic/robot{robot}",
                            "--field", "battery_percent"], capture_output=True, text=True, timeout=15)
        return int(r.stdout.split()[0])
    except (subprocess.TimeoutExpired, ValueError, IndexError):
        return None


def position(robot, qa):
    """Drive to the field center at heading 0 and settle (outside any bag); leaves motors off."""
    r = subprocess.run([PY, str(HERE / "capture.py"), "hold", "-r", robot, "--duration", "5", "--trials", "1",
                        "--heading-ref", "0.0", "--out-dir", f"{qa}/position"], cwd=CONTROLS,
                       capture_output=True, text=True, stdin=subprocess.DEVNULL)
    ok = "1/1 holds" in r.stdout
    print("  positioned at center, heading 0" if ok else "  positioning failed:\n" + r.stdout[-500:], flush=True)
    return ok


def run_one(session, item, robot, min_battery, qa):
    block, name, cmd, npz_glob, kind = item
    for attempt in (1, 2):
        if STOP["flag"]:
            return "stopped"
        b = battery(robot)
        if b is not None and b < min_battery:
            log(session, name=name, status="stopped", note=f"battery {b}% < {min_battery}%")
            return "battery"
        for f in glob.glob(npz_glob):
            os.remove(f)  # a previous failed attempt's QA file would make --resume skip the re-run
        if kind == "rest" and not position(robot, qa):
            log(session, name=name, status="failed", note="could not position the robot at center, heading 0")
            return "robot problem"
        bag = start_bag(session, name, robot)
        if bag is None:
            log(session, name=name, status="failed", note="bag recorder did not start")
            d = bag_dir(session, name)
            if d:
                shutil.rmtree(d, ignore_errors=True)
            continue
        t0 = time.time()
        Path(npz_glob).parent.mkdir(parents=True, exist_ok=True)
        out = open(session / f"{name}.run{attempt}.log", "w")
        child = subprocess.Popen(cmd, cwd=CONTROLS, stdout=out, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
        while child.poll() is None:
            if STOP["flag"]:
                # stop the recording safely: SIGINT (robot off), resent until it exits
                for _ in range(100):
                    if child.poll() is not None:
                        break
                    child.send_signal(signal.SIGINT)
                    poll(lambda: child.poll() is not None, 0.5, 0.05)
            time.sleep(0.1)
        t1 = time.time()
        closed = stop_bag(bag)
        d = bag_dir(session, name)
        if STOP["flag"]:
            # a stopped recording's bag is kept, renamed <bag>_stopped (the operator decides later)
            kept = None
            if d:
                kept = d.with_name(d.name + "_stopped")
                d.rename(kept)
            log(session, name=name, status="stopped", bag=kept.name if kept else None,
                note="stopped by user; bag kept as *_stopped", t_start=t0, t_end=t1)
            return "stopped"
        ok_rec, note = check_recording(npz_glob, kind)
        counts, dur = bag_counts(d) if d and (d / "metadata.yaml").exists() else ({}, 0.0)
        ext = counts.get(f"/robot_feedback/extended/robot{robot}", 0)
        cmds = counts.get(f"/robot_motion_commands/robot{robot}", 0)
        ok_bag = closed and d is not None and (d / "metadata.yaml").exists() and dur > 0 and ext >= 80 * max(dur - 5.0, 1.0) \
            and (kind == "rest" or cmds > 0)
        note += f"; bag {dur:.0f} s, extended {ext} ({ext / dur if dur else 0:.0f} Hz), commands {cmds}"
        if ok_rec and ok_bag:
            log(session, name=name, block=block, status="kept", bag=d.name, note=note, t_start=t0, t_end=t1,
                attempt=attempt)
            return "kept"
        if d:
            shutil.rmtree(d, ignore_errors=True)
        log(session, name=name, block=block, status="discarded", note=note + ("" if ok_bag else "; BAG CHECK FAILED"),
            t_start=t0, t_end=t1, attempt=attempt)
        if "ROBOT TRIP" in note:
            return "robot problem"
    return "failed"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--session", required=True, help="session directory (bags, log, snapshots)")
    ap.add_argument("-r", "--robot", default="2")
    ap.add_argument("--qa-dir", default="/tmp/capture_qa")
    ap.add_argument("--only", nargs="+", default=None, help="blocks to run (rest hold star straight_fwd straight_side)")
    ap.add_argument("--from", dest="start", default=None, help="start at this recording name (skip earlier ones)")
    ap.add_argument("--min-battery", type=int, default=30, help="stop before a recording below this battery %%")
    ap.add_argument("--gate", action="store_true", help="after each kept recording wait for <session>/go")
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()
    session = Path(args.session).resolve()
    items = [i for i in plan(args.robot, args.qa_dir) if args.only is None or i[0] in args.only]
    if args.start:
        names = [i[1] for i in items]
        items = items[names.index(args.start):]
    if args.dry_run:
        for i in items:
            print(f"{i[0]:14s} {i[1]:24s} {' '.join(map(str, i[2][1:]))}")
        return
    session.mkdir(parents=True, exist_ok=True)
    Path(args.qa_dir).mkdir(parents=True, exist_ok=True)
    for i in items:
        Path(i[3]).parent.mkdir(parents=True, exist_ok=True)
    signal.signal(signal.SIGINT, lambda *_: STOP.__setitem__("flag", True))
    signal.signal(signal.SIGTERM, lambda *_: STOP.__setitem__("flag", True))
    if not (session / "params_start.json").exists():
        subprocess.run([PY, str(HERE / "param_snapshot.py"), "-r", args.robot, "--out", str(session / "params_start.json")],
                       cwd=CONTROLS)
    done = {json.loads(l)["name"] for l in open(session / "capture_log.jsonl")
            if json.loads(l).get("status") == "kept"} if (session / "capture_log.jsonl").exists() else set()
    for item in items:
        if item[1] in done:
            print(f"{item[1]}: kept earlier, skipped", flush=True)
            continue
        print(f"=== {item[1]}", flush=True)
        res = run_one(session, item, args.robot, args.min_battery, args.qa_dir)
        if res != "kept":
            print(f"session stopped at {item[1]} ({res})", flush=True)
            break
        if args.gate:
            # wait for the operator to verify this recording: touch <session>/go to continue,
            # <session>/stop to end the session
            print(f"GATE: {item[1]} kept; waiting for {session}/go (or /stop)", flush=True)
            if not poll(lambda: (session / "go").exists() or (session / "stop").exists() or STOP["flag"], 24 * 3600, 0.5) \
                    or (session / "stop").exists() or STOP["flag"]:
                (session / "stop").unlink(missing_ok=True)
                print("session stopped at the gate", flush=True)
                break
            (session / "go").unlink(missing_ok=True)
    subprocess.run([PY, str(HERE / "param_snapshot.py"), "-r", args.robot, "--out", str(session / "params_end.json")],
                   cwd=CONTROLS)
    print("session done", flush=True)


if __name__ == "__main__":
    main()
