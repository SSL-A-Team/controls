"""Extract a capture bag to flat numpy arrays, without ROS.

Needs only `pip install mcap mcap-ros2-support numpy`: the bags embed their message definitions.
Writes <out>.npz with, per topic group, a `<group>__t_bag` array (host receive time, wall clock, s)
and one array per scalar field (dotted names flattened with `__`; fixed arrays get `_0`, `_1`, ...):

  ext   /robot_feedback/extended/robot<R>   extended telemetry, 100 Hz (+1 frame per applied vision)
  cmd   /robot_motion_commands/robot<R>     host motion commands
  basic /robot_feedback/basic/robot<R>      battery, error flags

    python3 bag_extract.py s2_15DEC2026/hold_20261215_224156 -r 2 -o /tmp/hold.npz
    python3 -c "import numpy as np; d=np.load('/tmp/hold.npz'); print([k for k in d if k.startswith('ext__body')][:20])"
"""

from __future__ import annotations

import argparse
import glob
from collections import defaultdict
from pathlib import Path

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

SKIP = {"current_samples_ma"}  # 20 kHz burst windows: kept only with --samples


def flatten(obj, prefix, out, samples):
    slots = getattr(obj, "__slots__", None)
    if slots is None:  # rosbags-style dataclass fallback
        slots = [k for k in vars(obj) if not k.startswith("_")]
    for k in slots:
        k = k.lstrip("_")
        if k in SKIP and not samples:
            continue
        v = getattr(obj, k)
        name = f"{prefix}__{k}"
        if hasattr(v, "__slots__") or hasattr(v, "__dict__") and not isinstance(v, (bytes, str)):
            flatten(v, name, out, samples)
        elif isinstance(v, (list, tuple, np.ndarray, bytes)):
            for i, x in enumerate(v):
                out[f"{name}_{i}"] = float(x)
        elif isinstance(v, (int, float, bool)):
            out[name] = float(v)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag", help="bag directory (or .mcap file)")
    ap.add_argument("-r", "--robot", default="2")
    ap.add_argument("-o", "--out", default=None, help="output .npz (default: <bag>.npz next to the bag)")
    ap.add_argument("--samples", action="store_true", help="also keep the per-motor 20 kHz current_samples_ma windows")
    args = ap.parse_args()
    p = Path(args.bag)
    files = sorted(glob.glob(str(p / "*.mcap"))) if p.is_dir() else [str(p)]
    topics = {f"/robot_feedback/extended/robot{args.robot}": "ext", f"/robot_motion_commands/robot{args.robot}": "cmd",
              f"/robot_feedback/basic/robot{args.robot}": "basic"}
    rows = defaultdict(list)
    for f in files:
        with open(f, "rb") as fh:
            r = make_reader(fh, decoder_factories=[DecoderFactory()])
            for _, ch, msg, m in r.iter_decoded_messages(topics=list(topics)):
                row = {"t_bag": msg.log_time * 1e-9}
                flatten(m, "", row, args.samples)
                rows[topics[ch.topic]].append(row)
    arrays = {}
    for g, rs in rows.items():
        keys = sorted({k for r in rs for k in r})
        for k in keys:
            arrays[f"{g}{k}" if k.startswith("__") else f"{g}__{k}"] = np.array([r.get(k, np.nan) for r in rs])
    out = args.out or str(p.with_suffix("")) + ".npz"
    np.savez_compressed(out, **arrays)
    print(f"{out}: " + ", ".join(f"{g} {len(rs)} msgs" for g, rs in rows.items()) + f", {len(arrays)} arrays")


if __name__ == "__main__":
    main()
