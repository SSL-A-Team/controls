"""Is the wheel-slip gain real wheel-over-ground slip, or lead/lag in disguise? (offline)

Splits the gap between the wheel speed setpoint and the body motion into
  gap1 = setpoint - encoder        (wheel loop: what ENC_MODEL in controls-simplify fits)
  gap2 = encoder  - kinematic      (wheel vs ground: what WHEEL_SLIP_COMP compensates)
where kinematic is the wheel speed implied by the KF body velocity, and regresses each against
  current   K * linear part of the wheel current setpoint   (slip, or P-loop droop)
  lag       tau * d(speed)/dt                               (first-order lag / lead)
  gain      c * speed                                       (steady-state gain, ENC_MODEL K)
Also splits accelerating / decelerating / cruising samples and scans a time shift between the
estimate and the encoders (a pure timing error looks like slip during acceleration).

Takes record.py / bag2npz.py recordings (fit-moves, slip-linear or the §6 profiles).
Telemetry i_meas is unsigned, so the fits use i_sp. Model-search recordings: check
params_start.json; with WHEEL_SLIP_COMP != 0 the setpoint already contains K*I and gap2
partly measures the compensation itself. Controls-simplify has no slip compensation, so
gap2 is clean there, but the setpoint includes the encoder-model inversion (gap1 then
measures what ENC_MODEL leaves; bypass it on a stage-test build to see the raw loop).

    python3 analysis/tdp/slip_vs_lag.py analysis/data/tdp/slip_linear_r3.npz analysis/data/tdp/fit_moves_r3.npz
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "calibration"))
from common import M, R, load, wheels  # noqa: E402

MP = np.linalg.pinv(M)  # local [Fx, Fy, Tz] -> wheel forces


def smooth_deriv(x, t, w=7):
    return np.gradient(np.convolve(x, np.ones(w) / w, mode="same"), t)


def fit(cols, y, names):
    A = np.column_stack(cols + [np.ones(len(y))])
    c, *_ = np.linalg.lstsq(A, y, rcond=None)
    r2 = 1 - np.sum((y - A @ c) ** 2) / np.sum((y - y.mean()) ** 2)
    return " ".join(f"{n}={v:+.3f}" for n, v in zip(names + ["b"], c)) + f"  R2={r2:.3f}"


def analyze(path):
    _, g = load(path)
    t = g("t_robot")
    v = np.stack([g("vx_l"), g("vy_l"), g("gyro")], 1)
    kin = v @ M / R
    enc, sp, i_sp = wheels(g, "enc"), wheels(g, "vel_sp"), wheels(g, "i_sp")
    F = i_sp @ M.T
    i_lin = np.stack([F[:, 0], F[:, 1], np.zeros(len(F))], 1) @ MP.T
    d = lambda x: np.stack([smooth_deriv(x[:, i], t) for i in range(x.shape[1])], 1)  # noqa: E731
    kin_d, sp_d = d(kin), d(sp)
    ax, ay = smooth_deriv(v[:, 0], t), smooth_deriv(v[:, 1], t)
    speed, accel, vdota = np.hypot(v[:, 0], v[:, 1]), np.hypot(ax, ay), v[:, 0] * ax + v[:, 1] * ay
    mov = speed > 0.05
    dt = np.median(np.diff(t))
    print(f"\n=== {path}: {mov.sum()} moving samples, peak {speed.max():.2f} m/s, dt {dt * 1e3:.1f} ms")

    flat = lambda x: x[mov].ravel()  # noqa: E731
    gap1, gap2, I = flat(sp - enc), flat(enc - kin), flat(i_lin)
    print(f"mean |gap1| {np.mean(np.abs(gap1)):.2f}, |gap2| {np.mean(np.abs(gap2)):.2f} rad/s; "
          f"corr(current, accel) {np.corrcoef(I, flat(kin_d))[0, 1]:.2f}")
    print("gap2 = encoder - kinematic (slip)")
    print("  current      ", fit([I], gap2, ["K"]))
    print("  lag          ", fit([flat(kin_d)], gap2, ["tau"]))
    print("  gain         ", fit([flat(kin)], gap2, ["c"]))
    print("  all          ", fit([I, flat(kin_d), flat(kin)], gap2, ["K", "tau", "c"]))
    print("gap1 = setpoint - encoder (wheel loop)")
    print("  current      ", fit([I], gap1, ["K"]))
    print("  lag          ", fit([flat(sp_d)], gap1, ["tau"]))

    print("gap2 by phase (slip: same K everywhere, nonzero at cruise; lag: ~0 at cruise)")
    for name, sel in (("cruise", mov & (accel < 0.3) & (speed > 0.1)),
                      ("accel ", mov & (vdota > 0.05)),
                      ("decel ", mov & (vdota < -0.05))):
        if sel.sum() < 20:
            print(f"  {name}: {sel.sum()} samples, skipped")
            continue
        ys, Is = (enc - kin)[sel].ravel(), i_lin[sel].ravel()
        print(f"  {name}: n={sel.sum():4d} mean|I| {np.mean(np.abs(Is)):.2f} A, "
              f"mean|gap2| {np.mean(np.abs(ys)):.2f} rad/s, {fit([Is], ys, ['K'])}")

    print("time shift, gap2 = enc(t) - kin(t + delta)")
    best = None
    for n in range(-15, 16):
        e = (enc - np.roll(kin, -n, axis=0))[mov][20:-20].ravel()
        rms, k = np.sqrt(np.mean(e ** 2)), np.polyfit(i_lin[mov][20:-20].ravel(), e, 1)[0]
        best = min(best or (rms, n, k), (rms, n, k))
        if n % 3 == 0:
            print(f"  {n * dt * 1e3:+5.0f} ms  rms {rms:.2f}  K {k:+.2f}")
    print(f"  best {best[1] * dt * 1e3:+.0f} ms: rms {best[0]:.2f}, K {best[2]:+.2f}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recordings", nargs="+")
    for p in ap.parse_args().recordings:
        analyze(p)


if __name__ == "__main__":
    main()
