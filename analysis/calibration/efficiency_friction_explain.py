"""Diagnostic plots that explain the efficiency / friction fit and its filtering, on one
recording (or one move of it), plus a filter-window sensitivity check over several.

    m * a_along = eff * F_motor_along - k(dir) * coulomb
    a: Savitzky-Golay (cubic, 15 samples = 150 ms) second derivative of the KF position;
    F_motor: wheel current setpoints * KT / R through the wheel geometry;
    iv fit: planned acceleration (derivative of the trajectory velocity) as the instrument.

Plots (--plots, default all):
  anatomy          one move: position (KF + vision fixes), velocity (KF derivative, planned,
                   encoders), acceleration (filtered, planned, raw double difference), force
                   (motor force, measured and predicted m*a); fitted samples, vision gaps
                   and tripped attempts shaded. Everything the fit consumes, on one time axis.
  filter_overlay   one move: the acceleration for several --windows and the raw double
                   difference (noise vs blunting at the accelerate/brake steps).
  filter_response  gain of the Savitzky-Golay second-derivative filters vs an ideal one,
                   their ratio, and where the planned motion has its energy (spectrum).
  lag              cross-correlation of measured acceleration and motor force with the
                   planned acceleration: the effective delay between plan and response.
  force_balance    one recording, one direction: measured m*a vs motor force along travel,
                   accelerating vs braking, with the ols and iv lines (slope = efficiency,
                   intercept = -friction). The ols line is flatter: regression dilution.
  iv_stages        the two regressions behind the iv estimate: motor force vs planned m*a
                   (first stage) and measured vs planned m*a (reduced form); iv efficiency =
                   ratio of their slopes.
  residuals        one recording: what the model leaves unexplained, over time, and binned
                   by time since the last vision fix.
  window_sweep     all selected recordings: efficiency and Coulomb vs filter window, matched
                   filtering vs the original (acceleration-only) smoothing, and the
                   trial-to-trial spread per window (is the result sensitive to the filter?).

The single-recording plots use --recording (default: the first selected recording).

    python analysis/calibration/efficiency_friction_explain.py \\
        analysis/data/efffric_13DEC2026/r4_13DEC2026_efffric1_amax10_testpatch.npz --move 2
    python analysis/calibration/efficiency_friction_explain.py analysis/data/efffric_13DEC2026 \\
        --robots 4 --amax 1.0 --plots window_sweep
"""

from __future__ import annotations

import argparse
import math
import os
import sys
from pathlib import Path

import numpy as np
from scipy.signal import freqz, savgol_coeffs, savgol_filter, welch

sys.path.insert(0, os.path.dirname(__file__))
import efficiency_friction as ef  # noqa: E402
import efficiency_friction_plots as efp  # noqa: E402
from common import M, R, load, wheels  # noqa: E402

PLOTS = ("anatomy", "filter_overlay", "filter_response", "lag", "force_balance", "iv_stages",
         "residuals", "window_sweep")
DT = 0.01
# fixed roles, categorical order
C_MEAS, C_PLAN, C_ENC, C_PRED = efp.SERIES[0], efp.SERIES[1], efp.SERIES[2], efp.SERIES[6]
C_RAW = "#b3b3b3"
SHADE_FIT, SHADE_VIS, SHADE_TRIP = "#e8f1fc", "#fde3d4", "#d9d9d9"
# one-hue ordinal ramp (light = short window, dark = long), reference blue steps 250..700
WINDOW_RAMP = ("#84b9f3", "#519ced", "#257de0", "#1b64be", "#1757ac", "#0e3d7e")


def window_color(i, n):
    """Ramp step for window i of n, spread over the ramp."""
    return WINDOW_RAMP[round(i * (len(WINDOW_RAMP) - 1) / max(1, n - 1))] if n > 1 else WINDOW_RAMP[2]


# ---------------- signals ----------------

def signals(rec, window=15):
    """Full 100 Hz grid of everything the fit uses (not only the fitted samples)."""
    t, g = load(rec.path)
    T = np.arange(t[0], t[-1], DT)
    f = lambda k: np.interp(T, t, g(k))
    th = np.interp(T, t, np.unwrap(g("th")))
    c, s = np.cos(th), np.sin(th)
    rot = lambda q: np.c_[c * q[:, 0] + s * q[:, 1], -s * q[:, 0] + c * q[:, 1]]
    X = np.c_[f("x"), f("y")]
    vf = savgol_filter(X, window, 3, deriv=1, delta=DT, axis=0)
    v = rot(vf)
    a = rot(savgol_filter(X, window, 3, deriv=2, delta=DT, axis=0))
    a_raw = rot(np.gradient(np.gradient(X, DT, axis=0), DT, axis=0))
    vp = np.c_[f("traj_vel_x"), f("traj_vel_y")]
    I = np.stack([np.interp(T, t, col) for col in wheels(g, "i_sp").T], 1)
    v_enc = np.stack([np.interp(T, t, col) for col in (wheels(g, "enc") @ ef.ENC_TO_LOCAL).T], 1)[:, :2]
    speed = np.hypot(v[:, 0], v[:, 1])
    t_host = f("t_host")
    keep = np.ones(len(T), bool)
    trips = []
    for t0, t1 in ef.tripped_windows(rec.log):
        keep &= ~((t_host >= t0) & (t_host <= t1))
        trips.append((np.interp(t0, t_host, T), np.interp(t1, t_host, T)))
    vu = g("vis_upd") > 0
    vis_t = t[vu]
    # raw IMU accelerometer (robot frame, bias not removed); only in newer recordings
    a_imu = np.c_[f("imu_ax"), f("imu_ay")] if "imu_ax" in g else None
    if a_imu is not None and not np.isfinite(a_imu).any():
        a_imu = None
    return dict(a_imu=a_imu, T=T, t0=T[0], X=X, vf=vf, v=v, a=a, a_raw=a_raw, v_plan=rot(vp),
                a_plan=rot(np.gradient(vp, DT, axis=0)), v_enc=v_enc,
                F=((ef.KT / R) * I @ M.T)[:, :2], speed=speed, t_host=t_host,
                sel=(speed > 0.1) & (np.abs(f("gyro")) < 1.0) & keep, trips=trips,
                vis_t=vis_t, vis_xy=np.c_[g("vis_x")[vu], g("vis_y")[vu]], mass=rec.mass)


def runs(mask):
    """(start, end) index pairs of the True runs of a boolean array."""
    e = np.flatnonzero(np.diff(np.r_[0, mask.astype(int), 0]))
    return e.reshape(-1, 2)


def vision_gaps(S, min_gap=0.15):
    d = np.diff(S["vis_t"])
    return [(S["vis_t"][i], S["vis_t"][i + 1]) for i in np.flatnonzero(d > min_gap)]


def move_window(rec, S, n):
    """Grid index range of move n (1-based): from the move log, else the n-th pair of
    motion legs."""
    done = [e for e in rec.log if e["code"] == 0]
    if done:
        if not 1 <= n <= len(done):
            raise SystemExit(f"--move {n}: the recording has {len(done)} finished moves")
        e = done[n - 1]
        idx = np.flatnonzero((S["t_host"] >= e["t_start"]) & (S["t_host"] <= e["t_end"]))
        moving = idx[S["speed"][idx] > 0.03]
        if len(moving):
            return max(0, moving[0] - 50), min(len(S["T"]), moving[-1] + 50)
        return idx[0], idx[-1] + 1
    legs = [(i, j) for i, j in runs(S["speed"] > 0.03) if j - i >= 25 and S["speed"][i:j].max() > 0.15]
    if len(legs) < 2 * n:
        raise SystemExit(f"--move {n}: found {len(legs) // 2} out-and-back moves")
    i, j = legs[2 * n - 2][0], legs[2 * n - 1][1]
    return max(0, i - 50), min(len(S["T"]), j + 50)


def principal(vec, mask):
    """Unit principal direction of 2D vectors over mask, signed so the first motion is positive."""
    q = vec[mask]
    p = np.linalg.svd(q - 0.0, full_matrices=False)[2][0]
    first = q[: max(1, len(q) // 4)]
    return p if (first @ p).mean() >= 0 else -p


def recording_fit(rec, method="iv"):
    return ef.fit([rec.design], iv=method == "iv")[:2]


def shade(ax, S, lo, hi, fit=True):
    T = S["T"] - S["t0"]
    t_lo, t_hi = T[lo], T[hi - 1]
    if fit:
        for i, j in runs(S["sel"][lo:hi]):
            ax.axvspan(T[lo + i], T[lo + j - 1], color=SHADE_FIT, lw=0, zorder=0)
    for a, b in vision_gaps(S):
        a, b = a - S["t0"], b - S["t0"]
        if b > t_lo and a < t_hi:
            ax.axvspan(max(a, t_lo), min(b, t_hi), color=SHADE_VIS, lw=0, zorder=0)
    for a, b in S["trips"]:
        a, b = a - S["t0"], b - S["t0"]
        if b > t_lo and a < t_hi:
            ax.axvspan(max(a, t_lo), min(b, t_hi), facecolor="none", edgecolor=SHADE_TRIP, hatch="///",
                       lw=0, zorder=0)


SHADE_NOTE = ("shading: blue = samples the fit uses, orange = vision gap > 0.15 s, hatched = tripped "
              "attempt (left out)")


def direction_mask(d, name):
    if name == "all":
        return np.ones(len(d["u"]), bool)
    return np.array([ef.direction_name(q) == name for q in d["u"]], bool)


def along(d, m):
    u = d["u"][m]
    return (d["F"][m] * u).sum(1), (d["ma"][m] * u).sum(1), (d["ma_plan"][m] * u).sum(1)


def slope_icpt(x, y):
    b = np.cov(x, y)[0, 1] / np.var(x, ddof=1)
    return b, y.mean() - b * x.mean()


# ---------------- plots ----------------

def plot_anatomy(plt, rec, args):
    S = signals(rec)
    lo, hi = move_window(rec, S, args.move)
    sl = slice(lo, hi)
    T = S["T"][sl] - S["t0"]
    moving = np.zeros(len(S["T"]), bool)
    moving[sl] = S["speed"][sl] > 0.03
    p = principal(S["v"], moving)            # robot frame
    pf = principal(S["vf"], moving)          # field frame
    eff, coul = recording_fit(rec)
    fig, axes = plt.subplots(4, 1, figsize=(9, 10), sharex=True)
    # position
    x0 = S["X"][lo]
    ax = axes[0]
    shade(ax, S, lo, hi)
    ax.plot(T, (S["X"][sl] - x0) @ pf * 1e3, color=C_MEAS, label="KF position")
    vm = (S["vis_t"] >= S["T"][lo]) & (S["vis_t"] <= S["T"][hi - 1])
    ax.plot(S["vis_t"][vm] - S["t0"], (S["vis_xy"][vm] - x0) @ pf * 1e3, "o", ms=3, color=C_PLAN,
            label="vision fixes")
    ax.set_ylabel("position along move (mm)")
    ax.legend(fontsize=8, loc="upper right")
    # velocity
    ax = axes[1]
    shade(ax, S, lo, hi)
    ax.plot(T, S["v_plan"][sl] @ p, color=C_PLAN, label="planned")
    ax.plot(T, S["v_enc"][sl] @ p, color=C_ENC, label="encoders")
    ax.plot(T, S["v"][sl] @ p, color=C_MEAS, label="KF position, 1st derivative")
    ax.set_ylabel("velocity (m/s)")
    ax.legend(fontsize=8, loc="upper right")
    # acceleration
    ax = axes[2]
    shade(ax, S, lo, hi)
    ax.plot(T, S["a_raw"][sl] @ p, color=C_RAW, lw=0.8, label="raw double difference")
    ax.plot(T, S["a_plan"][sl] @ p, color=C_PLAN, label="planned")
    if S["a_imu"] is not None:
        rest = S["speed"] < 0.01
        bias = np.nanmedian(S["a_imu"][rest], axis=0) if rest.any() else np.zeros(2)
        ax.plot(T, (S["a_imu"][sl] - bias) @ p, color=C_ENC, lw=1.0, label="IMU accelerometer (rest bias removed)")
    ax.plot(T, S["a"][sl] @ p, color=C_MEAS, label="KF position, Savitzky-Golay 2nd derivative")
    lim = 1.6 * max(np.abs(S["a_plan"][sl] @ p).max(), np.abs(S["a"][sl] @ p).max(), 0.5)
    ax.set_ylim(-lim, lim)
    ax.set_ylabel("acceleration (m/s²)")
    ax.legend(fontsize=8, loc="upper right")
    # force
    ax = axes[3]
    shade(ax, S, lo, hi)
    u = S["v"][sl] / np.maximum(S["speed"][sl], 1e-9)[:, None]
    k = np.array([ef.direction_factor(*q) for q in u])
    vdir = np.sign(S["v"][sl] @ p)
    pred = np.where(S["speed"][sl] > 0.03, eff * (S["F"][sl] @ p) - k * coul * vdir, np.nan)
    ax.plot(T, S["F"][sl] @ p, color=C_ENC, label="motor force F (from current setpoints)")
    ax.plot(T, pred, color=C_PRED, label=f"predicted m·a = {eff:.2f}·F − k·{coul:.2f} N")
    ax.plot(T, S["mass"] * (S["a"][sl] @ p), color=C_MEAS, label="measured m·a")
    ax.set_ylabel("force along move (N)")
    ax.set_xlabel("time in recording (s)")
    ax.legend(fontsize=8, loc="upper right")
    axes[0].set_title(f"{rec.path.name}, move {args.move} ({ef.direction_name(p) or 'mixed'})")
    efp.finish(fig, "anatomy", args, SHADE_NOTE + "; vision fixes are drawn when they reach the robot, "
               "so they trail the KF, which compensates the vision latency" + f"; iv fit of this recording: eff {eff:.2f}, "
               f"coulomb {coul:.2f} N; values projected on the move direction")


def plot_filter_overlay(plt, rec, args):
    S = signals(rec)
    lo, hi = move_window(rec, S, args.move)
    sl = slice(lo, hi)
    T = S["T"][sl] - S["t0"]
    moving = np.zeros(len(S["T"]), bool)
    moving[sl] = S["speed"][sl] > 0.03
    p = principal(S["v"], moving)
    fig, ax = plt.subplots(1, 1, figsize=(9, 4))
    shade(ax, S, lo, hi, fit=False)
    ax.plot(T, S["a_raw"][sl] @ p, color=C_RAW, lw=0.8, label="raw double difference")
    ax.plot(T, S["a_plan"][sl] @ p, color=C_PLAN, lw=1.5, ls="--", label="planned")
    for i, w in enumerate(args.windows):
        a = signals(rec, w)["a"][sl] @ p
        ax.plot(T, a, color=window_color(i, len(args.windows)), lw=1.5, label=f"{w} samples ({w * 10} ms)")
    lim = 2.0 * max(np.abs(S["a_plan"][sl] @ p).max(), 0.5)
    ax.set_ylim(-lim, lim)
    ax.set_xlabel("time in recording (s)")
    ax.set_ylabel("acceleration along move (m/s²)")
    ax.set_title(f"{rec.path.name}, move {args.move}: Savitzky-Golay window")
    efp.finish(fig, "filter_overlay", args, "cubic Savitzky-Golay second derivative of the KF position; "
               "longer windows: less noise, more blunting of the accelerate/brake steps; orange shading = "
               "vision gap > 0.15 s", legend_rows=1)


def plot_filter_response(plt, rec, args):
    f = np.linspace(0.05, 50, 2000)
    fig, axes = plt.subplots(3, 1, figsize=(7, 8), sharex=True)
    ideal = (2 * np.pi * f) ** 2
    axes[0].loglog(f, ideal, color=efp.TEXT2, ls=":", label="ideal 2nd derivative (2πf)²")
    for i, w in enumerate(args.windows):
        h = savgol_coeffs(w, 3, deriv=2, delta=DT, use="conv")
        _, H = freqz(h, worN=f, fs=1 / DT)
        col = window_color(i, len(args.windows))
        axes[0].loglog(f, np.abs(H), color=col, label=f"{w} samples ({w * 10} ms)")
        axes[1].semilogx(f, np.abs(H) / ideal, color=col)
    axes[0].set_ylabel("gain (1/s²)")
    axes[0].legend(fontsize=8)
    axes[1].axhline(1.0, color=efp.TEXT2, ls=":", lw=1)
    axes[1].set_ylim(-0.1, 1.3)
    axes[1].set_ylabel("gain / ideal")
    S = signals(rec)
    fr, P = welch(S["a_plan"], fs=1 / DT, nperseg=256, axis=0)
    fr2, P2 = welch(S["a"], fs=1 / DT, nperseg=256, axis=0)
    axes[2].semilogx(fr[1:], P.sum(1)[1:], color=C_PLAN, label="planned acceleration")
    axes[2].semilogx(fr2[1:], P2.sum(1)[1:], color=C_MEAS, label="measured (15-sample filter)")
    axes[2].set_yscale("log")
    axes[2].set_ylabel("power ((m/s²)²/Hz)")
    axes[2].set_xlabel("frequency (Hz)")
    axes[2].legend(fontsize=8)
    for ax in axes:
        for x, lab in ((20, "vision 20 Hz"), (50, "Nyquist")):
            ax.axvline(x, color=efp.TEXT2, lw=0.8, ls="--")
        ax.set_xlim(0.05, 50)
    axes[0].text(20, axes[0].get_ylim()[0] * 3, " vision\n 20 Hz", color=efp.TEXT2, fontsize=7)
    axes[0].set_title("Savitzky-Golay second-derivative filters (cubic, 100 Hz)")
    efp.finish(fig, "filter_response", args, f"spectra from {rec.path.name}; the filter should pass "
               "the band where the planned motion has power (gain/ideal near 1) and cut above it")


def xcorr(a, b, maxlag):
    """Normalised cross-correlation of 2D signals, summed over components; positive lag =
    a follows b."""
    a = a - a.mean(0)
    b = b - b.mean(0)
    norm = math.sqrt((a * a).sum() * (b * b).sum())
    lags = np.arange(-maxlag, maxlag + 1)
    r = [((a[l:] * b[: len(b) - l]).sum() if l >= 0 else (a[:l] * b[-l:]).sum()) / norm for l in lags]
    return lags * DT, np.array(r)


def plot_lag(plt, rec, args):
    S = signals(rec)
    fig, ax = plt.subplots(1, 1, figsize=(7, 3.8))
    series = [(S["a"], C_MEAS, "measured acceleration (KF position)"), (S["F"], C_ENC, "motor force")]
    if S["a_imu"] is not None:
        series.append((np.nan_to_num(S["a_imu"]), C_PRED, "IMU accelerometer"))
    for sig, col, lab in series:
        lag, r = xcorr(sig, S["a_plan"], 40)
        k = int(np.argmax(r))
        ax.plot(lag * 1e3, r, color=col, label=f"{lab}: peak at {lag[k] * 1e3:+.0f} ms (r {r[k]:.2f})")
        ax.plot(lag[k] * 1e3, r[k], "o", color=col)
    ax.axvline(0, color=efp.TEXT2, lw=0.8, ls=":")
    ax.set_xlabel("lag behind planned acceleration (ms)")
    ax.set_ylabel("correlation")
    ax.set_title(f"{rec.path.name}: response delay")
    ax.legend(fontsize=8)
    efp.finish(fig, "lag", args, "positive lag = the signal follows the plan; the motor force lag is the "
               "control delay, the acceleration lag adds vision latency and the filter")


def plot_force_balance(plt, rec, args):
    d = rec.design
    name = args.dir_name
    m = direction_mask(d, name)
    x, y, z = along(d, m)
    if len(x) < 30:
        raise SystemExit(f"force_balance: only {len(x)} samples for direction {name}")
    acc = z > 0
    fig, ax = plt.subplots(1, 1, figsize=(6.5, 5.5))
    ax.plot(x[acc], y[acc], "o", ms=3, alpha=0.35, color=C_MEAS, mew=0, label="accelerating")
    ax.plot(x[~acc], y[~acc], "o", ms=3, alpha=0.35, color=C_PLAN, mew=0, label="braking")
    xs = np.linspace(x.min(), x.max(), 2)
    b_ols, c_ols = slope_icpt(x, y)
    b_iv = np.cov(z, y)[0, 1] / np.cov(z, x)[0, 1]
    c_iv = y.mean() - b_iv * x.mean()
    ax.plot(xs, b_ols * xs + c_ols, color=efp.TEXT2, ls="--", label=f"ols: eff {b_ols:.2f}, friction {-c_ols:.2f} N")
    ax.plot(xs, b_iv * xs + c_iv, color=efp.TEXT, label=f"iv: eff {b_iv:.2f}, friction {-c_iv:.2f} N")
    for b, col in ((acc, C_MEAS), (~acc, C_PLAN)):
        ax.plot(x[b].mean(), y[b].mean(), "s", ms=9, color=col, mec=efp.SURFACE, mew=1.5)
    ax.axhline(0, color=efp.GRID, lw=1)
    ax.axvline(0, color=efp.GRID, lw=1)
    ax.set_xlabel("motor force along travel F (N)")
    ax.set_ylabel("measured m·a along travel (N)")
    ax.set_title(f"{rec.path.name}: {efp.DIR_LABEL.get(name, 'all directions')}")
    ax.legend(fontsize=8, loc="upper left")
    efp.finish(fig, "force_balance", args, "slope = efficiency, intercept = −friction; squares = phase "
               "means (the two clusters that pin the line); noise and feedback in F flatten the ols line "
               "(regression dilution), most at low acceleration; iv is not affected")


def plot_iv_stages(plt, rec, args):
    d = rec.design
    m = direction_mask(d, args.dir_name)
    x, y, z = along(d, m)
    b1, c1 = slope_icpt(z, x)
    b2, c2 = slope_icpt(z, y)
    r1 = np.corrcoef(z, x)[0, 1]
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.5))
    zs = np.linspace(z.min(), z.max(), 2)
    for ax, yy, b, c, lab, col in ((axes[0], x, b1, c1, "motor force F along travel (N)", C_ENC),
                                   (axes[1], y, b2, c2, "measured m·a along travel (N)", C_MEAS)):
        ax.plot(z, yy, "o", ms=3, alpha=0.35, color=col, mew=0)
        ax.plot(zs, b * zs + c, color=efp.TEXT, label=f"slope {b:.3f}")
        ax.set_xlabel("planned m·a along travel (N)")
        ax.set_ylabel(lab)
        ax.legend(fontsize=8, loc="upper left")
    axes[0].set_title(f"first stage: how the plan drives F (r = {r1:.2f})")
    axes[1].set_title("reduced form: how the plan moves the robot")
    fig.suptitle(f"{rec.path.name}, {efp.DIR_LABEL.get(args.dir_name, 'all directions')}: "
                 f"iv efficiency = {b2:.3f} / {b1:.3f} = {b2 / b1:.2f}", fontsize=10)
    efp.finish(fig, "iv_stages", args, "the plan is set before any disturbance, so it is uncorrelated with "
               "the noise in F; dividing the two slopes gives the efficiency without the dilution")


def plot_residuals(plt, rec, args):
    S = signals(rec)
    eff, coul = recording_fit(rec)
    sel = S["sel"]
    u = S["v"] / np.maximum(S["speed"], 1e-9)[:, None]
    k = np.array([ef.direction_factor(*q) for q in u[sel]])
    res = np.full(len(S["T"]), np.nan)
    res[sel] = S["mass"] * (S["a"][sel] * u[sel]).sum(1) - (eff * (S["F"][sel] * u[sel]).sum(1) - k * coul)
    idx = np.searchsorted(S["vis_t"], S["T"], side="right") - 1
    age = np.where(idx >= 0, S["T"] - S["vis_t"][np.maximum(idx, 0)], np.inf)
    fig, axes = plt.subplots(2, 1, figsize=(9, 7))
    ax = axes[0]
    T = S["T"] - S["t0"]
    shade(ax, S, 0, len(T), fit=False)
    ax.plot(T, res, ".", ms=2, color=C_MEAS)
    pa = (S["a_plan"] * u).sum(1)
    flips = np.flatnonzero((np.sign(pa[1:]) != np.sign(pa[:-1])) & (S["speed"][1:] > 0.1))
    for i in flips:
        ax.axvline(T[i], color=efp.TEXT2, lw=0.6, ls=":")
    ax.set_xlabel("time in recording (s)")
    ax.set_ylabel("residual m·a (N)")
    ax.set_title(f"{rec.path.name}: unexplained force (iv fit eff {eff:.2f}, coulomb {coul:.2f} N)")
    ax = axes[1]
    edges = np.array([0, 0.05, 0.1, 0.15, 0.25, 0.5, np.inf])
    xs, cs, ns = [], [], []
    for i in range(len(edges) - 1):
        m = sel & (age >= edges[i]) & (age < edges[i + 1])
        if m.sum() >= 5:
            xs.append(i)
            cs.append(efp.err_bar(np.abs(res[m]), args.err))
            ns.append(int(m.sum()))
    ax.errorbar(xs, [c[0] for c in cs], yerr=[[c[1] for c in cs], [c[2] for c in cs]], color=C_MEAS, marker="o",
                ls="none")
    labels = [f"{edges[i] * 1e3:.0f}–{edges[i + 1] * 1e3:.0f}" if np.isfinite(edges[i + 1]) else f">{edges[i] * 1e3:.0f}"
              for i in range(len(edges) - 1)]
    ax.set_xticks(xs, [f"{labels[x]}\nn={n}" for x, n in zip(xs, ns)])
    ax.set_xlabel("time since last vision fix (ms)")
    ax.set_ylabel("mean |residual| (N)")
    efp.finish(fig, "residuals", args, "top: residual per fitted sample, dotted lines = accelerate/brake "
               "steps, orange = vision gaps; bottom: residual size by vision age, "
               + efp.err_note(args).replace("over recordings", "over samples"))


def plot_window_sweep(plt, recs, args, colors):
    """iv (or --method) fit vs Savitzky-Golay window, matched filtering (motor force and plan
    get the acceleration's low-pass) vs the original (only the acceleration smoothed);
    bottom panel: trial-to-trial spread, to pick a window by precision once bias is flat."""
    robots = sorted({r.robot for r in recs}, key=str)
    method = args.methods[-1]
    fig, axes = plt.subplots(3, 1, figsize=(7.5, 9), sharex=True)
    W = np.array(args.windows)
    for k, rb in enumerate(robots):
        rs = [r for r in recs if r.robot == rb]
        loaded = [(load(r.path), r) for r in rs]
        for matched, ls, mfc in ((True, "-", None), (False, "--", efp.SURFACE)):
            vals = np.array([[ef.fit([ef.design(t, g, r.mass, ef.tripped_windows(r.log), window=int(w),
                                                matched=matched)], iv=method == "iv")[:2] for w in W]
                             for (t, g), r in loaded])  # recordings x windows x (eff, coul)
            off = (k - (len(robots) - 1) / 2) * 0.4 + (0.15 if not matched else 0)
            lab = f"r{rb} {'matched' if matched else 'original'} (n={len(rs)})"
            for i in range(2):
                c = [efp.err_bar(vals[:, j, i], args.err) for j in range(len(W))]
                axes[i].errorbar(W + off, [v[0] for v in c], yerr=[[v[1] for v in c], [v[2] for v in c]],
                                 color=colors[rb], marker="o", ls=ls, mfc=mfc or colors[rb],
                                 label=lab if i == 0 else None)
            if matched and len(rs) > 1:
                axes[2].plot(W + off, vals[:, :, 0].std(0, ddof=1), color=colors[rb], marker="o",
                             label=f"r{rb}")
    for ax, lab in zip(axes, ("efficiency", "Coulomb friction (N)", "efficiency std over trials")):
        ax.axvline(15, color=efp.TEXT2, lw=0.8, ls=":")
        ax.set_ylabel(lab)
    axes[2].set_xlabel("Savitzky-Golay window (samples, 10 ms each)")
    axes[0].legend(fontsize=7, ncol=2)
    axes[2].legend(fontsize=7)
    axes[0].set_title(f"{method} fit vs filter window (dotted = default 15)")
    am = ", ".join(f"{a:g}" for a in sorted({r.amax for r in recs}))
    efp.finish(fig, "window_sweep", args, f"{efp.err_note(args)}; accelerations {am} m/s²; solid = matched "
               "filtering (force and plan get the acceleration's low-pass), dashed = original (acceleration "
               "only); flat = the window does not bias the fit; bottom: matched, lower = more repeatable")


# ---------------- main ----------------

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("paths", nargs="+", help="recordings, folders (searched for r*.npz) or globs")
    one = ap.add_argument_group("single recording")
    one.add_argument("--recording", help="recording for the single-recording plots (default: first selected)")
    one.add_argument("--move", type=int, default=1, help="move number (1 forward, 2 sideways, 3 diagonal)")
    one.add_argument("--direction", choices=("auto", "fwd", "side", "diag", "all"), default="auto",
                     help="direction class for force_balance / iv_stages (auto: that of --move)")
    sel = ap.add_argument_group("selection (window_sweep, and the default --recording)")
    sel.add_argument("--robots", type=int, nargs="+")
    sel.add_argument("--amax", type=float, nargs="+")
    sel.add_argument("--trials", type=int, nargs="+")
    sel.add_argument("--days", nargs="+")
    sel.add_argument("--complete-only", action="store_true")
    out = ap.add_argument_group("output")
    out.add_argument("--plots", nargs="+", choices=PLOTS, default=list(PLOTS))
    out.add_argument("--windows", type=int, nargs="+", default=[7, 9, 15, 25, 41, 61],
                     help="Savitzky-Golay windows (odd samples) for filter_overlay / filter_response / window_sweep")
    out.add_argument("--method", choices=("iv", "ols", "both"), default="both", help="window_sweep fit method")
    out.add_argument("--err", choices=("ci95", "std", "minmax"), default="ci95")
    out.add_argument("--out-dir", default="effric_explain")
    out.add_argument("--format", choices=("png", "pdf", "svg"), default="png")
    out.add_argument("--show", action="store_true")
    ap.add_argument("--mass", type=float, default=2.7)
    args = ap.parse_args()
    args.methods = ("ols", "iv") if args.method == "both" else (args.method,)
    args.days = [d.upper() for d in args.days] if args.days else None
    bad = [w for w in args.windows if w % 2 == 0 or w < 5]
    if bad:
        ap.error(f"--windows must be odd and >= 5: {bad}")

    files = efp.find_files(args.paths + ([args.recording] if args.recording else []))
    everything = [efp.Recording(f, args.mass) for f in files]
    recs = [r for r in efp.select(everything, args) if not args.recording
            or os.path.abspath(r.path) != os.path.abspath(args.recording)]
    if args.recording:
        rec = next(r for r in everything if os.path.abspath(r.path) == os.path.abspath(args.recording))
    elif recs:
        rec = recs[0]
    else:
        raise SystemExit("no recordings selected")
    if args.recording and not recs:
        recs = [rec]

    import matplotlib
    if not args.show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    efp.style(plt)
    Path(args.out_dir).mkdir(parents=True, exist_ok=True)
    single = [p for p in args.plots if p != "window_sweep"]
    if single:
        print(f"single-recording plots: {rec.path.name}, move {args.move}")
        if args.direction == "auto":
            S = signals(rec)
            lo, hi = move_window(rec, S, args.move)
            mv = np.zeros(len(S["T"]), bool)
            mv[lo:hi] = S["speed"][lo:hi] > 0.03
            args.dir_name = ef.direction_name(principal(S["v"], mv)) or "all"
        else:
            args.dir_name = args.direction
    for name in single:
        globals()[f"plot_{name}"](plt, rec, args)
    if "window_sweep" in args.plots:
        print(f"window_sweep over {len(recs)} recordings")
        plot_window_sweep(plt, recs, args, efp.robot_colors(everything))
    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
