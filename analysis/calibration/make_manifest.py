"""Write MANIFEST.md and manifest.json for a capture session directory.

One entry per bag directory: the kept recording it holds (block, purpose, the exact driver command
from run_capture.plan(), verification note), the bag's duration, start time, size and message counts
from its metadata.yaml, the QA npz, and the firmware / controls revisions from git.txt. Bags with no
kept log entry (stopped or partial) are listed separately, together with the parameter snapshots and
the log entries that explain them.

    python3 analysis/calibration/make_manifest.py analysis/data/capture_bags/s2_15DEC2026
"""

from __future__ import annotations

import argparse
import datetime as dt
import glob
import json
import re
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from run_capture import plan  # noqa: E402

PURPOSE = {
    "rest": "Motors off at the field center: sensor noise floors (gyro, raw IMU accel and its bias, vision) and "
            "telemetry timing",
    "hold": "Closed-loop position hold at the center, heading 0: jitter at rest under control",
    "star": "12-direction star, 3 trials per accel cap: directional differences with statistics",
    "star_hi": "12-direction star at high accel caps: degradation onset by direction",
    "straight_fwd": "Longest diagonal straightaways, robot forward/backward: accel ladder, peak speed, current saturation",
    "straight_side": "Straightaways driven sideways: sideways accel ceiling",
    "straight_side_extra": "Extra sideways straightaways (1.25 m/s^2, a repeat at 1.0 m/s^2 for repeatability)",
    "straight_diag": "Straightaways at 45 deg in the robot frame: diagonal accel ladder",
    "straight_rot": "Straightaways turning 170 deg during each leg: translate-while-rotating coupling",
    "spin": "+/-170 deg turns in place: angular accel ladder",
    "sweep": "Small-signal sinusoidal position sweep at 0/45/90 deg: linear bandwidth",
    "sweep_lowf": "Low-frequency forward position sweep",
    "sweep_fwd": "Forward/back position sweep at the 3.0 m/s^2 cap with the 80 rad/s^2 heading planner: bandwidth, "
                 "planner vs controller+robot split",
    "sweep_more": "Dense high-band, sideways and 1 Hz amplitude-linearity position sweeps",
    "sweep_vel": "Velocity-mode sweeps (planner bypassed) and the command-to-telemetry latency echo",
    "sweep_hdg": "Heading sinusoidal sweep at the 80 rad/s^2 cap, XY held: heading bandwidth",
    "game": "Game-style point-to-point driving: random large/medium/small targets at irregular times, some sent "
            "mid-move",
}


def bag_info(d):
    m = yaml.safe_load(open(d / "metadata.yaml"))["rosbag2_bagfile_information"]
    counts = {t["topic_metadata"]["name"]: t["message_count"] for t in m["topics_with_message_count"]}
    size = sum(f.stat().st_size for f in d.glob("*.mcap"))
    start = dt.datetime.fromtimestamp(m["starting_time"]["nanoseconds_since_epoch"] * 1e-9)
    return dict(start=start.strftime("%Y-%m-%d %H:%M:%S"), duration_s=round(m["duration"]["nanoseconds"] * 1e-9, 1),
                size_mb=round(size / 1e6, 1), messages=m["message_count"], counts=counts)


def revisions(d):
    p = d / "git.txt"
    if not p.exists():
        return {}
    out = {}
    for line in p.read_text().splitlines():
        if m := re.match(r"(\w[\w-]*): ([0-9a-f]{40})(.*)", line):
            out[m.group(1)] = (m.group(2)[:10] + m.group(3)).strip()
    return out


def rel_to(base):
    def rel(p):
        p = Path(p).resolve()
        return str(p.relative_to(base)) if p.is_relative_to(base) else str(p)
    return rel


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session")
    ap.add_argument("-r", "--robot", default="2")
    ap.add_argument("--qa-dir", default="/tmp/capture_qa")
    args = ap.parse_args()
    s = Path(args.session).resolve()
    rel = rel_to(s)
    logf = s / "logs" / "capture_log.jsonl"
    log = [json.loads(line) for line in open(logf if logf.exists() else s / "capture_log.jsonl")]
    items = {i[1]: i for i in plan(args.robot, args.qa_dir)}
    kept = {e["bag"]: e for e in log if e.get("status") == "kept" and e.get("bag")}
    verified = {e["name"]: e.get("note", "") for e in log if e.get("status") == "verified"}
    rx = f"/robot_feedback/extended/robot{args.robot}"
    cx = f"/robot_motion_commands/robot{args.robot}"

    runs, other = [], []
    # bags directly in the session (as recorded) or organized under bags/<group>/
    bag_dirs = [m.parent for m in s.rglob("metadata.yaml") if "qa" not in m.relative_to(s).parts]
    names = {d.name for d in bag_dirs}
    for d in sorted(bag_dirs,
                    key=lambda p: bag_info(p)["start"]):
        info = bag_info(d)
        e = kept.get(d.name)
        if e is None:  # kept under a bag name that was renamed afterwards (manual rescue): match by recording name
            name = re.sub(r"_\d{8}_\d{6}$", "", d.name)
            e = next((x for b, x in kept.items() if x["name"] == name and b not in names), None)
        entry = dict(bag=str(d.relative_to(s)), **{k: v for k, v in info.items() if k != "counts"},
                     extended_msgs=info["counts"].get(rx, 0), command_msgs=info["counts"].get(cx, 0),
                     extended_hz=round(info["counts"].get(rx, 0) / info["duration_s"], 1) if info["duration_s"] else 0,
                     revisions=revisions(d))
        if e is None:
            name = re.sub(r"_\d{8}_\d{6}(_stopped)?$", "", d.name)
            entry.update(name=name, notes=[x.get("note", "") for x in log if x.get("name") == name
                                           and x.get("status") != "kept"])
            other.append(entry)
            continue
        item = items.get(e["name"])
        block = e.get("block") or (item[0] if item else "")
        qa = sorted(glob.glob(item[3])) if item else []
        entry.update(name=e["name"], block=block, purpose=PURPOSE.get(block, ""), kept_at=e["time"],
                     attempt=e.get("attempt", 1), check=e.get("note", ""), verify=verified.get(e["name"], ""),
                     command=" ".join(map(str, item[2][1:])) if item else "", qa_npz=rel(qa[-1]) if qa else "")
        runs.append(entry)

    snaps = sorted(str(p.relative_to(s)) for p in s.rglob("params_*.json"))
    json.dump(dict(session=s.name, robot=int(args.robot), runs=runs, other_bags=other, param_snapshots=snaps,
                   generated=dt.datetime.now().strftime("%Y-%m-%dT%H:%M:%S")),
              open(s / "manifest.json", "w"), indent=1)

    total_mb = sum(r["size_mb"] for r in runs + other)
    L = [f"# Capture manifest: {s.name}", "",
         f"Robot {args.robot}. {len(runs)} kept recordings and {len(other)} other bags, {total_mb / 1e3:.2f} GB in total. "
         f"Generated by `analysis/calibration/make_manifest.py`; the machine-readable copy is `manifest.json`. Each bag "
         f"directory holds the MCAP, `metadata.yaml` and `git.txt` (firmware/controls revisions and diffs at recording "
         f"time). `logs/capture_log.jsonl` has every kept, discarded and verified entry; `README.md` explains the layout.", "",
         "Kept recordings passed both checks: the bag closed cleanly with extended telemetry at 90 Hz or more and "
         "motion commands present; and the QA recording was complete, with no safety trip, no mid-drive "
         "motors-off and no vision dropout.", ""]
    blocks = []
    for r in runs:
        if r["block"] not in blocks:
            blocks.append(r["block"])
    L += ["## Summary by block", "", "| Block | Recordings | Purpose |", "|---|---|---|"]
    for b in blocks:
        rs = [r for r in runs if r["block"] == b]
        L.append(f"| `{b}` | {len(rs)} | {PURPOSE.get(b, '')} |")
    L += ["", "## Kept recordings", "",
          "| # | Recording | Block | Start | Duration (s) | Ext. telemetry (Hz) | Commands | Size (MB) | Bag directory |",
          "|---|---|---|---|---|---|---|---|---|"]
    for n, r in enumerate(runs, 1):
        L.append(f"| {n} | `{r['name']}` | {r['block']} | {r['start']} | {r['duration_s']} | {r['extended_hz']} | "
                 f"{r['command_msgs']} | {r['size_mb']} | `{r['bag']}` |")
    L += ["", "## Recording details", ""]
    for r in runs:
        L += [f"### {r['name']}", "",
              f"* Purpose: {r['purpose']}",
              f"* Bag: `{r['bag']}` ({r['start']}, {r['duration_s']} s, {r['size_mb']} MB, {r['messages']} messages)",
              f"* Driver: `{r['command']}`" if r["command"] else "* Driver: (not in the current plan)",
              f"* QA npz: `{r['qa_npz']}`" if r["qa_npz"] else "* QA npz: (not found)",
              f"* Recording check (attempt {r['attempt']}): {r['check']}"]
        if r["verify"]:
            L.append(f"* verify_bag: {r['verify']}")
        if r["revisions"]:
            L.append("* Revisions: " + ", ".join(f"{k} {v}" for k, v in r["revisions"].items()))
        L.append("")
    if other:
        L += ["## Other bags (stopped or partial, not kept)", "",
              "| Bag | Start | Duration (s) | Ext. telemetry msgs | Notes |", "|---|---|---|---|---|"]
        for o in other:
            notes = "; ".join(x for x in o["notes"] if x).replace("|", "/")[:300]
            L.append(f"| `{o['bag']}` | {o['start']} | {o['duration_s']} | {o['extended_msgs']} | {notes} |")
        L.append("")
    L += ["## Parameter snapshots", "",
          "Firmware and bridge parameters read over the radio at each session start/restart "
          "(`params_mid_HHMM.json` are earlier end-of-session snapshots, renamed on restart):", "",
          ", ".join(f"`{p}`" for p in snaps), "",
          "## Known caveats", "",
          "* `star2_amax25` and `star2_amax30` each contain two stars: the file-name date rolled over at midnight, so "
          "trial 1 re-ran inside the trial-2 recording. Split them by the move log before analysis.",
          "* 15 to 25 'control loop scheduling lagged' errors per bag are real firmware timing on this branch.",
          "* Sideways 1.75 and 2.0 m/s^2 have one out-and-back each (deliberately: aggressive). Diagonal 2.5 is one run.",
          "* Session 1 (`capture_15DEC2026` npz) is superseded except the single 4.5 m/s^2 star."]
    (s / "MANIFEST.md").write_text("\n".join(L) + "\n")
    print(f"{len(runs)} kept, {len(other)} other bags, {total_mb / 1e3:.2f} GB -> {s / 'MANIFEST.md'}")


if __name__ == "__main__":
    main()
