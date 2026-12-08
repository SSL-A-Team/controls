"""Per-robot: encoder (wheel velocity response) model K, T (ENC_MODEL_K / ENC_MODEL_T in
control-board/src/motion/params/controller_params.rs).

The firmware models the measured local velocity per axis as a first-order lag of the
compensated command u: dv/dt = (K u - v) / (T |u| + 1 ms). Here u is recovered from
the sent wheel speed setpoints (wheel2vel), v from the encoders, both in the robot
frame, and K, T are grid-fitted per axis by replaying the model over the recording
(100 Hz telemetry, so T below ~10 ms per m/s is not resolved).

Record on the floor (on the stand there is no load, so the fit says nothing about
driving). The fit does not depend on the controller's own K, T: it uses what was
actually sent. Bypassing the model (stage-test firmware, mask 1) only makes u
smoother.

    python analysis/calibration/encoder_model_fit.py --home=0,0,3.14 --heading-ref 3.14
    python analysis/calibration/encoder_model_fit.py --home=... --heading-ref ... --no-run --out rec.npz
"""

from __future__ import annotations

import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import stage_model as sm  # noqa: E402
from common import add_common_args, load, move, record_during, wheels  # noqa: E402


def replay(t, u, k, tc):
    v = np.zeros_like(u)
    for i in range(1, len(u)):
        dt = t[i] - t[i - 1]
        te = tc * abs(u[i - 1]) + 1e-3
        a = min(dt / te, 1.0)  # exact-ish for dt >> te
        v[i] = v[i - 1] + a * (k * u[i - 1] - v[i - 1])
    return v


def fit_axis(t, u, v, moving):
    best = None
    for k in np.arange(0.50, 1.101, 0.01):
        for tc in np.arange(0.0, 0.301, 0.005):
            e = replay(t, u, k, tc) - v
            r = float(np.sqrt(np.mean(e[moving] ** 2)))
            if best is None or r < best[2]:
                best = (k, tc, r)
    return best


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_args(ap)
    ap.add_argument("--no-run", action="store_true", help="fit an existing --out recording")
    args = ap.parse_args()
    if args.no_run:
        t, g = load(args.out)
    else:
        moves = [move(args, 0.2, 0, 0), move(args, 0, 0.2, 0), move(args, 0.15, 0.15, 0)]
        t, g = record_during(args, moves, duration=40)
    model = sm.Model()
    u = wheels(g, "vel_sp") @ model.wheel2vel.T
    v = wheels(g, "enc") @ model.wheel2vel.T
    active = g("bcm") > 1
    # split into contiguous active runs so the replay restarts at rest
    print(f"{len(t)} rows, {int(active.sum())} active")
    for ax, name in ((0, "x"), (1, "y")):
        moving = active & (np.abs(u[:, ax]) > 0.05)
        if moving.sum() < 50:
            print(f"  {name}: not enough motion")
            continue
        k, tc, r = fit_axis(t, np.where(active, u[:, ax], 0.0), v[:, ax], moving)
        r0 = float(np.sqrt(np.mean((replay(t, np.where(active, u[:, ax], 0.0), sm.ENC_MODEL_K[ax],
                                           sm.ENC_MODEL_T[ax]) - v[:, ax])[moving] ** 2)))
        print(f"  {name}: K = {k:.2f}, T = {tc:.3f} s per m/s  (rms {r * 1e3:.1f} mm/s; current "
              f"K {sm.ENC_MODEL_K[ax]}, T {sm.ENC_MODEL_T[ax]}: rms {r0 * 1e3:.1f} mm/s)")
    print("\nset ENC_MODEL_K / ENC_MODEL_T only if the fit is clearly better (rms) and repeatable over two runs.\n"
          "T = 0 is the edge of the fit grid: 100 Hz telemetry cannot resolve the lag, so leave T unless a\n"
          "1 kHz capture supports a change.")


if __name__ == "__main__":
    main()
