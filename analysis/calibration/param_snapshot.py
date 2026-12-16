"""Snapshot every firmware radio parameter of a robot and the radio bridge's ROS parameters
to JSON (capture_bag.sh takes one at the start and end of each bag).

    python3 analysis/calibration/param_snapshot.py -r 2 --out params.json
"""

from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import get_param  # noqa: E402

HEADER = Path(__file__).resolve().parents[3] / "software-communication/ateam-common-packets/include/robot_parameters.h"


def parameter_names():
    """{id: name} of the ParameterName enum (falls back to ids 0..63 without the header)."""
    try:
        text = HEADER.read_text()
        body = text.split("typedef enum ParameterName", 1)[1].split("}", 1)[0]
        return {int(v): k for k, v in re.findall(r"^\s*(\w+)\s*=\s*(\d+)", body, re.M)}
    except (OSError, IndexError):
        return {i: f"PARAM_{i}" for i in range(64)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-r", "--robot", type=int, nargs="+", default=[2])
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    snap = dict(time=time.strftime("%Y-%m-%dT%H:%M:%S"), robots={}, bridge=None)
    names = parameter_names()
    for r in args.robot:
        vals = {}
        for pid, name in sorted(names.items()):
            v = get_param(r, pid, tries=2)
            vals[name] = dict(id=pid, value=v)
        snap["robots"][str(r)] = vals
        print(f"robot {r}: {sum(v['value'] is not None for v in vals.values())}/{len(vals)} parameters read")
    try:
        res = subprocess.run(["ros2", "param", "dump", "/radio_bridge"], capture_output=True, text=True, timeout=30)
        snap["bridge"] = res.stdout
    except subprocess.TimeoutExpired:
        pass
    Path(args.out).write_text(json.dumps(snap, indent=1))
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
