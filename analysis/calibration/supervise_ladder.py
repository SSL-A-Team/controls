"""Supervise a run_capture.py --gate acceleration ladder: at each gate verify the bag
(verify_bag.py) and compute the straightaway leg accel ratios; release the next level only
while the bag verifies and the accel ratio has not degraded, else stop the session.

Degraded: median accel ratio over the legs < --median-min, or any leg < --leg-min.

    python3 analysis/calibration/supervise_ladder.py SESSION RUN_LOG [--qa-dir /tmp/capture_qa]
"""

from __future__ import annotations

import argparse
import glob
import json
import re
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import star_profile as sp  # noqa: E402
from common import load, read_meta  # noqa: E402


def log(session, **e):
    e = dict(time=time.strftime("%Y-%m-%dT%H:%M:%S"), **e)
    with open(session / "capture_log.jsonl", "a") as f:
        f.write(json.dumps(e) + "\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("session")
    ap.add_argument("run_log")
    ap.add_argument("--qa-dir", default="/tmp/capture_qa")
    ap.add_argument("--median-min", type=float, default=0.95)
    ap.add_argument("--leg-min", type=float, default=0.90)
    ap.add_argument("--kind", choices=["diag", "spin"], default="diag")
    args = ap.parse_args()
    session, run_log = Path(args.session), Path(args.run_log)
    seen = set(re.findall(r"GATE: (\S+) kept", run_log.read_text()))
    while True:
        text = run_log.read_text()
        if re.search(r"session stopped|session done|Traceback", text):
            print(f"[{time.strftime('%T')}] session ended", flush=True)
            return
        gates = re.findall(r"GATE: (\S+) kept", text)
        gate = gates[-1] if gates else None
        if gate and gate not in seen and not (session / "go").exists():
            seen.add(gate)
            bag = sorted(session.glob(f"{gate}_2*/"))[-1]
            v = subprocess.run([sys.executable, str(HERE / "verify_bag.py"), str(bag)], capture_output=True, text=True)
            result = [l for l in v.stdout.splitlines() if l.startswith("RESULT")]
            ok_bag = bool(result) and result[0] == "RESULT: OK"
            if args.kind == "spin":
                import spin
                tag = gate.rsplit("alpha", 1)[1]
                npz = sorted(glob.glob(f"{args.qa_dir}/spin/*spin1_alpha{tag}.npz"))[-1]
                t, g = load(npz)
                meta, _ = read_meta(npz)
                legs = spin.legs(t, g, meta)
            else:
                tag = gate.rsplit("amax", 1)[1]
                npz = sorted(glob.glob(f"{args.qa_dir}/straight/*straight1_amax{tag}_v40_diag.npz"))[-1]
                t, g = load(npz)
                meta, _ = read_meta(npz)
                legs = sp.legs(t, g, sp.Model(sp.FF_LIMIT_A), meta)
            acc = np.array([l["acc_ratio"] for l in legs])
            dec = np.array([l["dec_ratio"] for l in legs])
            degraded = len(acc) == 0 or np.median(acc) < args.median_min or acc.min() < args.leg_min
            if args.kind == "spin":
                note = (f"{len(legs)} legs, acc/plan median {np.median(acc):.2f} min {acc.min():.2f}, dec/plan "
                        f"{dec.min():.2f}-{dec.max():.2f}, w peak {max(l['w_peak'] for l in legs):.1f} rad/s, overshoot "
                        f"{max(l['over_deg'] for l in legs):.1f} deg, drift {max(l['drift_mm'] for l in legs):.0f} mm, "
                        f"i_max {max(l['i_max'] for l in legs):.2f} A; bag {'OK' if ok_bag else result}")
            else:
                note = (f"{len(legs)} legs, acc/plan median {np.median(acc):.2f} min {acc.min():.2f}, dec/plan "
                        f"{dec.min():.2f}-{dec.max():.2f}, peak {max(l['v_peak'] for l in legs):.2f} m/s, xtrk "
                        f"{max(l['xtrack_mm'] for l in legs):.0f} mm, hdg {max(l['hdg_dev_deg'] for l in legs):.1f} deg; "
                        f"bag {'OK' if ok_bag else result}")
            print(f"[{time.strftime('%T')}] {gate}: {note}", flush=True)
            if ok_bag and not degraded:
                log(session, name=gate, status="verified", note=note)
                (session / "go").touch()
                print(f"  -> go", flush=True)
            else:
                log(session, name=gate, status="verified" if ok_bag else "verify failed",
                    note=note + ("; accel ratio degraded: ladder stopped" if degraded else ""))
                (session / "stop").touch()
                print(f"  -> stop ({'degraded' if degraded else 'bag check'})", flush=True)
        time.sleep(1)


if __name__ == "__main__":
    main()
