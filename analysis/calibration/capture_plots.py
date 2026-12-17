"""Regenerate the figures of the 15-16 Dec 2026 robot 2 capture session (CAPTURE_REPORT.md).

Reads the QA npz files in <session>/qa/ (the session folder from the USB backup or
analysis/data/capture_bags/s2_15DEC2026) and writes PNGs to --out:

  accel_limits_summary.png  achieved/planned accel and heading deviation vs accel cap, per direction
  bode_forward.png          forward closed-loop response: small-signal (0.75 m/s^2) vs large-signal (3.0 m/s^2)
  bode_fwd_side_split.png   forward vs sideways, total vs controller+robot (trajectory -> pose), planner lag
  sweep_best_worst.png      time-domain sweeps: forward 0.25 Hz (clean) vs forward/sideways 2.86 Hz (noise-limited)
  sweep_lowf_fwd.png        forward 0.25 Hz large sweep: position, velocity, wheel currents
  sweep_detail_45deg.png    45 deg small-signal sweep at 2 Hz, x component (the regime first seen live; the
                            original sweep_live.png was captured live from ROS during the run)

    python3 analysis/calibration/capture_plots.py --session /media/<usb>/TDPBags_15DEC2026 --out /tmp/plots
"""

from __future__ import annotations

import argparse
import glob
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import capture  # noqa: E402
from common import load, read_meta, wheels  # noqa: E402

# Quick-look leg results (CAPTURE_PLAN.md section 6 / CAPTURE_REPORT.md): planner accel cap (m/s^2) ->
# achieved/planned accel, midpoint of the per-leg range in each recording.
ACCEL_RATIO = {
    "forward": [(1.0, 1.03), (1.5, 1.03), (2.0, 1.03), (2.5, 1.0), (3.0, 0.98), (3.5, 0.93), (4.0, 0.79)],
    "sideways": [(1.0, 0.98), (1.25, 1.01), (1.5, 0.98), (1.75, 0.87), (2.0, 0.74)],
    "diagonal 45°": [(1.5, 1.0), (2.0, 0.95), (2.5, 0.75)],
    "star (all 12 dirs)": [(1.0, 1.06), (1.5, 1.06), (2.0, 1.06), (2.5, 0.96), (3.0, 0.75)],
}
# peak heading deviation (deg) during the move
HEADING_SIDE = [(1.0, 3.6), (1.25, 9.2), (1.5, 15.5), (1.75, 23.5), (2.0, 24.5)]
HEADING_FWD_FIRST = [(3.5, 15.6)]
HEADING_DIAG_225 = (2.0, 19.0, 33.0)


def qa(session, pattern):
    f = sorted(glob.glob(str(Path(session) / "qa" / pattern)))
    if not f:
        raise SystemExit(f"no QA file {pattern} under {session}/qa")
    return f[-1]


def accel_limits(session, out):
    fig, axs = plt.subplots(1, 2, figsize=(11, 4))
    for (label, d), m in zip(ACCEL_RATIO.items(), "os^d"):
        axs[0].plot(*zip(*d), marker=m, label=label)
    axs[0].axhspan(0.9, 1.1, color="g", alpha=.08)
    axs[0].set_xlabel("planner accel cap [m/s²]"); axs[0].set_ylabel("achieved / planned accel")
    axs[0].set_title("Acceleration tracking"); axs[0].legend(); axs[0].grid(alpha=.3)
    axs[1].plot(*zip(*HEADING_SIDE), "s-", color="C1", label="sideways")
    axs[1].plot(*zip(*HEADING_FWD_FIRST), "o", color="C0", label="forward (first degraded)")
    a, lo, hi = HEADING_DIAG_225
    axs[1].plot([a, a], [lo, hi], "^-", color="C2", label="diagonal 225° legs")
    axs[1].set_xlabel("planner accel cap [m/s²]"); axs[1].set_ylabel("peak heading deviation [deg]")
    axs[1].set_title("Heading disturbance"); axs[1].legend(); axs[1].grid(alpha=.3)
    fig.tight_layout(); fig.savefig(out / "accel_limits_summary.png", dpi=110)


def bode_forward(session, out):
    fig, ax = plt.subplots(2, 1, figsize=(7.5, 6), sharex=True)
    for f, lab, mk in (("sweep/*sweep1_small.npz", "shared cap 0.75 m/s² (all dirs)", "o"),
                       ("sweep/*sweep1_fwd30.npz", "forward max 3.0 m/s², α 80 rad/s²", "s")):
        R = sorted((r for r in capture.sweep_report(qa(session, f)) if r["dir"] == 0), key=lambda r: r["freq_hz"])
        fq = [r["freq_hz"] for r in R]
        ax[0].plot(fq, [20 * math.log10(r["ratio"]) for r in R], mk + "-", label=lab)
        ax[1].plot(fq, [-r["lag_deg"] for r in R], mk + "-", label=lab)
    ax[0].axhline(0, c="k", lw=0.5); ax[0].axhline(-3, c="k", lw=0.5, ls="--"); ax[0].set_ylabel("gain (dB)")
    ax[0].legend(fontsize=8)
    ax[1].axhline(-90, c="k", lw=0.5, ls="--"); ax[1].set_ylabel("phase (deg)"); ax[1].set_xlabel("frequency (Hz)")
    ax[1].set_xscale("log")
    ax[0].set_title("forward/back closed-loop response (pose estimate vs commanded target)", fontsize=10)
    for a in ax:
        a.grid(True, which="both", lw=0.3)
    fig.tight_layout(); fig.savefig(out / "bode_forward.png", dpi=120)


def bode_split(session, out):
    fig, ax = plt.subplots(2, 2, figsize=(11, 6.5), sharex=True)
    sets = [("forward 3.0 m/s² (2 trials + dense)", ["sweep1_fwd30", "sweep2_fwd30", "sweep1_dense"], "C0"),
            ("sideways 1.5 m/s²", ["sweep1_side15"], "C1")]
    for lab, names, c in sets:
        R = sorted((r for n in names for r in capture.sweep_report(qa(session, f"sweep/*{n}.npz"))),
                   key=lambda r: r["freq_hz"])
        f = np.array([r["freq_hz"] for r in R])
        for j, (kr, kl, ls, sub) in enumerate((("ratio", "lag_deg", "-", "total"),
                                                ("plant_ratio", "plant_lag_deg", "--", "controller+robot"))):
            ax[0][j].plot(f, [20 * math.log10(r[kr]) for r in R], "o" + ls, c=c, ms=4, label=lab)
            ax[1][j].plot(f, [-r[kl] for r in R], "o" + ls, c=c, ms=4, label=lab)
            ax[0][j].set_title(f"{sub}: " + ("target → pose" if j == 0 else "firmware trajectory → pose"), fontsize=10)
        ax[1][0].plot(f, [-r["plan_lag_deg"] for r in R], ":", c=c, lw=1, label=lab + " planner only")
    for a in ax[0]:
        a.axhline(0, c="k", lw=.5); a.axhline(-3, c="k", lw=.5, ls="--"); a.set_ylabel("gain (dB)")
    for a in ax[1]:
        a.axhline(-90, c="k", lw=.5, ls="--"); a.set_ylabel("phase (deg)"); a.set_xlabel("Hz"); a.set_xscale("log")
    for a in ax.flat:
        a.grid(True, which="both", lw=.3)
    ax[0][0].legend(fontsize=7); ax[1][0].legend(fontsize=6)
    fig.tight_layout(); fig.savefig(out / "bode_fwd_side_split.png", dpi=120)


def _sweep_traces(g, toh, meta, log, d, T, pad_after=0.5):
    """(t from sweep start, target, trajectory, estimate, vision t, vision) in mm along direction d."""
    hx, hy, hth = (float(v) for v in meta["home"].split(","))
    sw, e = [(s, e) for s, e in zip(meta["sweeps"], [e for e in log if e["code"] == 0])
             if s["dir"] == d and s["period"] == T][0]
    t0, w, phi = e["sine_t0"], 2 * math.pi / T, hth + math.radians(d)
    m = (toh >= t0 - 0.5) & (toh <= t0 + T * sw["cycles"] + pad_after)
    proj = lambda x, y: ((x - hx) * math.cos(phi) + (y - hy) * math.sin(phi)) * 1e3  # noqa: E731
    tt = toh[m] - t0
    tgt = np.where(tt >= 0, 0.5 * sw["amp"] * (1 - np.cos(w * np.clip(tt, 0, T * sw["cycles"]))), 0) * 1e3
    mv = m & (g("vis_upd") > 0.5)
    return sw, tt, tgt, proj(g("traj_pos_x")[m], g("traj_pos_y")[m]), proj(g("x")[m], g("y")[m]), \
        toh[mv] - t0, proj(g("vis_x")[mv], g("vis_y")[mv])


def sweep_best_worst(session, out):
    p = qa(session, "sweep/*sweep1_small.npz")
    t, g = load(p); meta, log = read_meta(p)
    toh = t + np.min(g("t_host") - t)
    cases = [(0, 4.0, "best: forward 0.25 Hz"), (0, 0.35, "worst: forward 2.86 Hz"), (90, 0.35, "worst: sideways 2.86 Hz")]
    fig, axs = plt.subplots(len(cases), 1, figsize=(10, 8))
    for ax, (d, T, title) in zip(axs, cases):
        sw, tt, tgt, traj, est, tv, vis = _sweep_traces(g, toh, meta, log, d, T)
        ax.plot(tt, tgt, label="commanded target", lw=1.4); ax.plot(tt, traj, label="firmware trajectory", lw=1)
        ax.plot(tt, est, label="robot estimate", lw=1); ax.plot(tv, vis, ".", ms=3, label="vision")
        ax.set_title(f"{title}  (p2p {sw['amp'] * 1e3:.1f} mm, {sw['cycles']} cycles)", fontsize=10)
        ax.set_ylabel("mm along sweep")
        if T < 1:
            ax.set_xlim(-0.2, 4)
    axs[0].legend(fontsize=8, ncol=4); axs[-1].set_xlabel("s from sweep start (host clock)")
    fig.tight_layout(); fig.savefig(out / "sweep_best_worst.png", dpi=120)


def sweep_lowf(session, out):
    p = qa(session, "sweep/*sweep1_lowf.npz")
    t, g = load(p); meta, log = read_meta(p)
    toh = t + np.min(g("t_host") - t)
    T = meta["sweeps"][0]["period"]
    sw, tt, tgt, traj, est, tv, vis = _sweep_traces(g, toh, meta, log, meta["sweeps"][0]["dir"], T, pad_after=1.5)
    e = [e for e in log if e["code"] == 0][0]
    m = (toh >= e["sine_t0"] - 0.5) & (toh <= e["sine_t0"] + T * sw["cycles"] + 1.5)
    r = capture.sweep_report(p)[0]
    fig, ax = plt.subplots(3, 1, figsize=(10, 7.5), sharex=True, gridspec_kw=dict(height_ratios=[3, 1.3, 1.3]))
    ax[0].plot(tt, tgt, label="commanded target", lw=1.6); ax[0].plot(tt, traj, label="firmware trajectory", lw=1)
    ax[0].plot(tt, est, label="robot estimate", lw=1.2); ax[0].plot(tv, vis, ".", ms=2.5, label="vision")
    ax[0].set_ylabel("forward position (mm)"); ax[0].legend(fontsize=8, ncol=4, loc="upper right")
    ax[0].set_title(f"forward/back sweep {1 / T:.2f} Hz, {sw['amp'] * 1e3:.0f} mm p2p, {sw['cycles']} cycles: "
                    f"ratio {r['ratio']:.3f}, lag {r['lag_deg']:.1f} deg ({r['delay_ms']:.0f} ms)", fontsize=10)
    c, s = np.cos(g("th")[m]), np.sin(g("th")[m])
    ax[1].plot(tt, c * g("vx_l")[m] - s * g("vy_l")[m], label="estimate vx (global)", lw=1)
    ax[1].plot(tt, g("traj_vel_x")[m], label="trajectory vx", lw=1); ax[1].set_ylabel("m/s"); ax[1].legend(fontsize=8)
    ax[2].plot(tt, wheels(g, "i_sp")[m], lw=0.8); ax[2].set_ylabel("wheel current (A)")
    ax[2].set_xlabel("s from sweep start"); ax[2].legend(["FL", "BL", "BR", "FR"], fontsize=7, ncol=4)
    fig.tight_layout(); fig.savefig(out / "sweep_lowf_fwd.png", dpi=120)


def sweep_detail(session, out):
    p = qa(session, "sweep/*sweep1_small.npz")
    t, g = load(p); meta, log = read_meta(p)
    toh = t + np.min(g("t_host") - t)
    hx = float(meta["home"].split(",")[0])
    sw = [s for s in meta["sweeps"] if s["dir"] == 45 and s["period"] == 0.5][0]
    e = [e for s, e in zip(meta["sweeps"], [e for e in log if e["code"] == 0]) if s is sw][0]
    t0 = e["sine_t0"]; T = 0.5; w = 2 * math.pi / T
    m = (toh >= t0) & (toh <= t0 + T * sw["cycles"])
    tt = toh[m] - t0
    amp_x = sw["amp"] * math.cos(math.radians(45 + math.degrees(float(meta["home"].split(",")[2]))))
    fig, a = plt.subplots(figsize=(9, 3.2))
    a.plot(tt, 0.5 * amp_x * (1 - np.cos(w * tt)) * 1e3, label="commanded target", lw=1.2)
    a.plot(tt, (g("traj_pos_x")[m] - hx) * 1e3, label="firmware trajectory", lw=1)
    a.plot(tt, (g("x")[m] - hx) * 1e3, label="robot estimate", lw=1)
    a.set_xlabel("s"); a.set_ylabel("x (mm)"); a.legend(fontsize=8)
    a.set_title(f"45° small-signal sweep {sw['cycles']} x {T} s, x component (s from sweep start)")
    fig.tight_layout(); fig.savefig(out / "sweep_detail_45deg.png", dpi=130)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--session", default=str(HERE.parent / "data/capture_bags/s2_15DEC2026"))
    ap.add_argument("--out", default="/tmp/capture_plots")
    args = ap.parse_args()
    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    for f in (accel_limits, bode_forward, bode_split, sweep_best_worst, sweep_lowf, sweep_detail):
        f(args.session, out)
        print(f"{f.__name__} done")
    print(f"plots in {out}")


if __name__ == "__main__":
    main()
