"""Plots of efficiency_friction.py recordings: fitted efficiency and Coulomb friction
per robot, acceleration and session, with error bars over the repeated recordings.

Give data folders (searched for *.npz recordings) or file globs; select robots,
accelerations, trials (recording repeats) and days with the flags. Figures are written
to --out-dir (one file per plot) and, with --show, opened.

Plots (--plots, default all):
  params       efficiency and Coulomb friction vs acceleration, iv and ols fits: whether
               the estimates are stable across conditions (an ols fit that drifts with
               acceleration while iv stays flat is regression dilution).
  direction    efficiency and friction force along travel for forward / sideways /
               diagonal moves (the roller-direction dependence of the omni wheels).
  slip         encoder / KF distance ratio per direction (wheel slip, surface + wheel wear).
  friction_v   friction force along travel vs speed, accelerating and braking separately:
               the friction-velocity map used to look for viscous / Stribeck terms and
               hysteresis that the Coulomb-only model leaves out.
  fit_check    measured vs model-predicted force along travel (fit quality; points off
               the diagonal are what the model does not explain).
  trials       single-recording estimates in recording order (repeatability, drift over
               a session, e.g. warming motors or a compacting surface).

Error bars (--err): ci95 (default; 95 % confidence interval of the mean over recordings,
Student t), std (sample standard deviation) or minmax (range). Each group's n is the
number of recordings.

    python analysis/calibration/efficiency_friction_plots.py analysis/data/efffric_13DEC2026 \\
        --robots 1 3 4 --amax 0.5 1.0 --out-dir /tmp/effric_plots
    python analysis/calibration/efficiency_friction_plots.py analysis/data/efffric_13DEC2026 \\
        ~/Downloads/team_08DEC2026_r134_marietta-*/ --plots params slip --method iv
"""

from __future__ import annotations

import argparse
import collections
import glob
import math
import os
import re
import sys
from pathlib import Path

import numpy as np
from scipy import stats as sstats

sys.path.insert(0, os.path.dirname(__file__))
import efficiency_friction as ef  # noqa: E402
from common import load, read_meta  # noqa: E402

PLOTS = ("params", "direction", "slip", "friction_v", "fit_check", "trials")
DIRS = ("fwd", "side", "diag")
DIR_LABEL = {"fwd": "forward", "side": "sideways", "diag": "diagonal"}

# Reference categorical palette, fixed order; a robot keeps its slot whatever the selection.
SERIES = ("#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647")
ORDINAL = ("#84b9f3", "#338ced", "#1b64be", "#0e3d7e")  # one-hue ramp for ordered accelerations
TEXT, TEXT2, GRID, SURFACE = "#191919", "#666666", "#e6e6e6", "#ffffff"
METHOD_STYLE = {"iv": dict(ls="-", mfc=None), "ols": dict(ls="--", mfc=SURFACE)}


# ---------------- data ----------------

class Recording:
    def __init__(self, path, mass):
        self.path = Path(path)
        self.meta, self.log = read_meta(path)
        robot, self.day, tag = ef.recording_key(path, self.meta)
        self.robot = int(robot.lstrip("r")) if robot.lstrip("r").isdigit() else robot
        self.amax = self.meta.get("amax", int(tag) / 10.0 if tag.isdigit() else math.nan)
        m = re.search(r"efffric(\d+)", self.path.name)
        self.trial = self.meta.get("trial", int(m[1]) if m else 0)
        self.complete = self.meta.get("complete", True) if self.log else True
        self.mass = mass
        self._design = None

    @property
    def design(self):
        if self._design is None:
            t, g = load(self.path)
            self._design = ef.design(t, g, self.mass, ef.tripped_windows(self.log))
        return self._design

    @property
    def label(self):
        return f"r{self.robot}"


def find_files(paths):
    files = set()
    for p in paths:
        p = os.path.expanduser(p)
        hits = glob.glob(p)
        for h in hits or [p]:
            if os.path.isdir(h):
                files.update(glob.glob(os.path.join(h, "**", "r*.npz"), recursive=True))
            elif h.endswith(".npz") and os.path.exists(h):
                files.add(h)
    return sorted(files)


def select(recs, args):
    keep = []
    for r in recs:
        if args.robots and r.robot not in args.robots:
            continue
        if args.amax and not any(abs(r.amax - a) < 1e-6 for a in args.amax):
            continue
        if args.trials and r.trial not in args.trials:
            continue
        if args.days and r.day.upper() not in args.days:
            continue
        if args.complete_only and not r.complete:
            continue
        keep.append(r)
    return keep


def err_bar(values, mode):
    """(centre, lower error, upper error) of single-recording values."""
    v = np.array([x for x in values if np.isfinite(x)], float)
    if len(v) == 0:
        return math.nan, math.nan, math.nan
    c = float(v.mean())
    if len(v) == 1:
        return c, 0.0, 0.0
    if mode == "minmax":
        return c, c - v.min(), v.max() - c
    s = float(v.std(ddof=1))
    if mode == "std":
        return c, s, s
    h = float(sstats.t.ppf(0.975, len(v) - 1) * s / math.sqrt(len(v)))
    return c, h, h


# ---------------- figure helpers ----------------

def style(plt):
    plt.rcParams.update({
        "figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE,
        "axes.edgecolor": TEXT2, "axes.labelcolor": TEXT, "axes.titlecolor": TEXT,
        "xtick.color": TEXT2, "ytick.color": TEXT2, "text.color": TEXT,
        "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8,
        "axes.spines.top": False, "axes.spines.right": False,
        "lines.linewidth": 1.5, "lines.markersize": 6, "errorbar.capsize": 3,
        "font.size": 9, "axes.titlesize": 10, "legend.frameon": False,
    })


def robot_colors(all_recs):
    robots = sorted({r.robot for r in all_recs}, key=str)
    return {rb: SERIES[i % len(SERIES)] for i, rb in enumerate(robots)}


def amax_colors(all_recs):
    am = sorted({r.amax for r in all_recs})
    ramp = ORDINAL if len(am) <= len(ORDINAL) else ORDINAL * (len(am) // len(ORDINAL) + 1)
    return {a: ramp[i] for i, a in enumerate(am)}


def facet(plt, nrows, ncols, w=4.2, h=3.0, sharey="row"):
    w = max(w, 6.0 / ncols)  # a single panel still leaves room for the legend and footnote
    fig, axes = plt.subplots(nrows, ncols, figsize=(w * ncols, h * nrows), squeeze=False, sharey=sharey)
    return fig, axes


def finish(fig, name, args, note, legend_rows=0):
    """Footnote (wrapped to the figure width) and an optional figure-level legend row
    above it, then save."""
    import textwrap
    w, h = fig.get_size_inches()
    lines = textwrap.wrap(note, width=int(w * 17))
    note_h = (0.02 + 0.13 * len(lines)) / h
    fig.text(0.01, 0.01, "\n".join(lines), color=TEXT2, fontsize=7, ha="left", va="bottom")
    bottom = note_h
    if legend_rows:
        handles, labels = [], []
        for ax in fig.axes:
            for hd, lb in zip(*ax.get_legend_handles_labels()):
                if lb not in labels:
                    handles.append(hd)
                    labels.append(lb)
        ncol = max(1, min(len(labels), int(w // 1.7)))
        legend_rows = math.ceil(len(labels) / ncol)
        leg_h = (0.1 + 0.2 * legend_rows) / h
        fig.legend(handles, labels, loc="lower center", bbox_to_anchor=(0.5, note_h), ncol=ncol,
                   fontsize=8, frameon=False)
        bottom += leg_h
    fig.tight_layout(rect=(0, bottom, 1, 1))
    out = Path(args.out_dir) / f"effric_{name}.{args.format}"
    fig.savefig(out, dpi=150)
    print(f"wrote {out}")


def err_note(args):
    return {"ci95": "error bars: 95 % CI of the mean over recordings",
            "std": "error bars: ±1 std over recordings",
            "minmax": "error bars: min-max over recordings"}[args.err]


# ---------------- plots ----------------

def plot_params(plt, recs, args, colors):
    days = sorted({r.day for r in recs})
    fig, axes = facet(plt, 2, len(days))
    robots = sorted({r.robot for r in recs}, key=str)
    for j, day in enumerate(days):
        for i, (q, ylab) in enumerate((("eff", "efficiency"), ("coulomb", "Coulomb friction (N)"))):
            ax = axes[i, j]
            for k, rb in enumerate(robots):
                for method in args.methods:
                    groups = collections.defaultdict(list)
                    for r in recs:
                        if r.robot == rb and r.day == day:
                            groups[r.amax].append(ef.metrics([r.design], method)[q])
                    if not groups:
                        continue
                    xs = sorted(groups)
                    c = [err_bar(groups[x], args.err) for x in xs]
                    off = (k - (len(robots) - 1) / 2) * 0.03 + (0.012 if method == "ols" else 0)
                    st = METHOD_STYLE[method]
                    ax.errorbar(np.array(xs) + off, [v[0] for v in c], yerr=[[v[1] for v in c], [v[2] for v in c]],
                                color=colors[rb], marker="o", ls=st["ls"], mfc=st["mfc"] or colors[rb],
                                label=f"r{rb} {method}" if j == 0 and i == 0 else None)
            ax.set_xlabel("acceleration limit (m/s²)")
            ax.set_ylabel(ylab)
            if i == 0:
                ax.set_title(day)
    if len(robots) * len(args.methods) >= 2:
        axes[0, 0].legend(fontsize=8, ncol=max(1, len(args.methods)))
    names = {"iv": "iv = instrumental variables (solid)", "ols": "ols = least squares (dashed, hollow)"}
    finish(fig, "params", args, "; ".join([err_note(args)] + [names[m] for m in args.methods])
           + "; points offset sideways for legibility")


def per_rec_along(r, method):
    m = ef.metrics([r.design], method)
    return {d: (m[f"{d}_eff"], m[f"{d}_N"]) for d in DIRS}


def plot_direction(plt, recs, args, colors):
    days = sorted({r.day for r in recs})
    fig, axes = facet(plt, 2, len(days))
    robots = sorted({r.robot for r in recs}, key=str)
    method = args.methods[-1]
    for j, day in enumerate(days):
        vals = {rb: [per_rec_along(r, method) for r in recs if r.robot == rb and r.day == day] for rb in robots}
        for i, (idx, ylab) in enumerate(((0, "efficiency along travel"), (1, "friction along travel (N)"))):
            ax = axes[i, j]
            for k, rb in enumerate(robots):
                if not vals[rb]:
                    continue
                c = [err_bar([v[d][idx] for v in vals[rb]], args.err) for d in DIRS]
                x = np.arange(len(DIRS)) + (k - (len(robots) - 1) / 2) * 0.15
                ax.errorbar(x, [v[0] for v in c], yerr=[[v[1] for v in c], [v[2] for v in c]], color=colors[rb],
                            marker="o", ls="none", label=f"r{rb} (n={len(vals[rb])})" if i == 0 else None)
            ax.set_xticks(range(len(DIRS)), [DIR_LABEL[d] for d in DIRS])
            ax.set_ylabel(ylab)
            if i == 0:
                ax.set_title(day)
                if len(robots) >= 2:
                    ax.legend(fontsize=8)
    am = ", ".join(f"{a:g}" for a in sorted({r.amax for r in recs}))
    finish(fig, "direction", args, f"{err_note(args)}; {method} fit; accelerations pooled: {am} m/s²")


def plot_slip(plt, recs, args, colors):
    days = sorted({r.day for r in recs})
    fig, axes = facet(plt, 1, len(days), h=3.2)
    robots = sorted({r.robot for r in recs}, key=str)
    for j, day in enumerate(days):
        ax = axes[0, j]
        ax.axhline(1.0, color=TEXT2, lw=1, ls=":")
        for k, rb in enumerate(robots):
            rs = [r for r in recs if r.robot == rb and r.day == day]
            if not rs:
                continue
            per = [ef.slip_metrics([r.design]) for r in rs]
            c = [err_bar([p[f"{d}_slip"] for p in per], args.err) for d in DIRS]
            x = np.arange(len(DIRS)) + (k - (len(robots) - 1) / 2) * 0.15
            ax.errorbar(x, [v[0] for v in c], yerr=[[v[1] for v in c], [v[2] for v in c]], color=colors[rb],
                        marker="o", ls="none", label=f"r{rb} (n={len(rs)})")
        ax.set_xticks(range(len(DIRS)), [DIR_LABEL[d] for d in DIRS])
        ax.set_ylabel("encoder / KF distance")
        ax.set_title(day)
        if len(robots) >= 2:
            ax.legend(fontsize=8)
    finish(fig, "slip", args, err_note(args) + "; 1.0 = no slip; diagonal values are less reliable "
           "(move segmentation)")


def friction_samples(r, eff):
    """Per-sample friction force along travel, speed, and whether accelerating."""
    d = r.design
    fu = (d["F"] * d["u"]).sum(1)
    mau = (d["ma"] * d["u"]).sum(1)
    plan = (d["ma_plan"] * d["u"]).sum(1)
    return eff * fu - mau, d["speed"], plan > 0


def plot_friction_v(plt, recs, args, colors):
    days = sorted({r.day for r in recs})
    robots = sorted({r.robot for r in recs}, key=str)
    fig, axes = facet(plt, 1, len(days), h=3.4)
    bins = np.arange(0.1, 1.01, 0.05)
    for j, day in enumerate(days):
        ax = axes[0, j]
        for rb in robots:
            rs = [r for r in recs if r.robot == rb and r.day == day]
            if not rs:
                continue
            eff = ef.fit([r.design for r in rs], iv=args.methods[-1] == "iv")[0]
            for phase, ls in ((True, "-"), (False, "--")):
                # per recording, per bin mean; error bars over recordings
                per = collections.defaultdict(list)
                for r in rs:
                    f, v, acc = friction_samples(r, eff)
                    m = acc == phase
                    idx = np.digitize(v[m], bins)
                    for b in np.unique(idx):
                        if 0 < b < len(bins) and (idx == b).sum() >= 5:
                            per[b].append(f[m][idx == b].mean())
                bs = sorted(b for b in per if len(per[b]) >= 2)
                if not bs:
                    continue
                c = [err_bar(per[b], args.err) for b in bs]
                x = (bins[np.array(bs) - 1] + bins[np.array(bs)]) / 2
                ax.errorbar(x, [v[0] for v in c], yerr=[[v[1] for v in c], [v[2] for v in c]], color=colors[rb],
                            marker="o", ms=4, ls=ls, mfc=colors[rb] if phase else SURFACE,
                            label=f"r{rb} {'accelerating' if phase else 'braking'}")
        ax.set_xlabel("speed (m/s)")
        ax.set_ylabel("friction force along travel (N)")
        ax.set_title(day)
    finish(fig, "friction_v", args, err_note(args) + f"; friction = eff·F_motor − m·a along travel with the "
           f"pooled {args.methods[-1]} efficiency per robot; a flat curve is pure Coulomb, a slope is "
           "viscous, accelerating/braking gaps are hysteresis or timing", legend_rows=1)


def plot_fit_check(plt, recs, args, colors):
    keys = sorted({(r.robot, r.day) for r in recs}, key=str)
    ncols = min(3, len(keys))
    nrows = math.ceil(len(keys) / ncols)
    fig, axes = facet(plt, nrows, ncols, w=3.4, h=3.2, sharey=False)
    method = args.methods[-1]
    for n, (rb, day) in enumerate(keys):
        ax = axes[n // ncols, n % ncols]
        ds = [r.design for r in recs if r.robot == rb and r.day == day]
        eff, coul = ef.fit(ds, iv=method == "iv")[:2]
        meas, pred = [], []
        for d in ds:
            fu = (d["F"] * d["u"]).sum(1)
            meas.append((d["ma"] * d["u"]).sum(1))
            pred.append(eff * fu - d["k"] * coul)
        meas, pred = np.concatenate(meas), np.concatenate(pred)
        lim = np.percentile(np.abs(np.r_[meas, pred]), 99.5)
        ax.hexbin(pred, meas, gridsize=40, extent=(-lim, lim, -lim, lim), mincnt=1, cmap="Blues", linewidths=0)
        ax.plot([-lim, lim], [-lim, lim], color=TEXT2, lw=1, ls=":")
        rms = float(np.sqrt(np.mean((meas - pred) ** 2)))
        ax.set_title(f"r{rb} {day}: eff {eff:.2f}, coul {coul:.2f} N, rms {rms:.2f} N", fontsize=8)
        ax.set_xlabel("predicted m·a along travel (N)")
        ax.set_ylabel("measured m·a along travel (N)")
        ax.set_aspect("equal")
    for n in range(len(keys), nrows * ncols):
        axes[n // ncols, n % ncols].set_visible(False)
    finish(fig, "fit_check", args, f"{method} fit pooled per robot and day; darker = more samples; "
           "dotted line = perfect fit")


def plot_trials(plt, recs, args, colors_amax):
    keys = sorted({(r.robot, r.day) for r in recs}, key=str)
    fig, axes = facet(plt, 2, len(keys), w=3.2, h=2.8)
    method = args.methods[-1]
    for j, (rb, day) in enumerate(keys):
        rs = sorted((r for r in recs if r.robot == rb and r.day == day), key=lambda r: (r.trial, r.amax))
        for i, (q, ylab) in enumerate((("eff", "efficiency"), ("coulomb", "Coulomb friction (N)"))):
            ax = axes[i, j]
            for a in sorted({r.amax for r in rs}):
                sub = [r for r in rs if r.amax == a]
                ax.plot([r.trial for r in sub], [ef.metrics([r.design], method)[q] for r in sub], marker="o",
                        color=colors_amax[a], label=f"{a:g} m/s²" if i == 0 else None)
            ax.set_xlabel("trial")
            ax.set_ylabel(ylab)
            ax.set_xticks(sorted({r.trial for r in rs}))
            if i == 0:
                ax.set_title(f"r{rb} {day}")
                if j == 0:
                    ax.legend(fontsize=7, title="amax", title_fontsize=7)
    finish(fig, "trials", args, f"{method} fit of each single recording, in recording order")


# ---------------- main ----------------

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("paths", nargs="+", help="data folders (searched for r*.npz) or file globs")
    sel = ap.add_argument_group("selection")
    sel.add_argument("--robots", type=int, nargs="+", help="robot ids to include (default: all)")
    sel.add_argument("--amax", type=float, nargs="+", help="accelerations to include, e.g. 0.5 1.0")
    sel.add_argument("--trials", type=int, nargs="+", help="trial (recording repeat) numbers to include")
    sel.add_argument("--days", nargs="+", help="sessions to include, e.g. 13DEC2026")
    sel.add_argument("--complete-only", action="store_true", help="drop recordings with unfinished moves")
    out = ap.add_argument_group("output")
    out.add_argument("--plots", nargs="+", choices=PLOTS, default=list(PLOTS), help="plots to make")
    out.add_argument("--method", choices=("iv", "ols", "both"), default="both",
                     help="fit method; both draws ols beside iv in 'params', other plots use iv")
    out.add_argument("--err", choices=("ci95", "std", "minmax"), default="ci95", help="error bar meaning")
    out.add_argument("--out-dir", default="effric_plots", help="where figures are written")
    out.add_argument("--format", choices=("png", "pdf", "svg"), default="png")
    out.add_argument("--show", action="store_true", help="also open the figures")
    ap.add_argument("--mass", type=float, default=2.7, help="robot mass (kg)")
    args = ap.parse_args()
    args.methods = ("ols", "iv") if args.method == "both" else (args.method,)
    if args.days:
        args.days = [d.upper() for d in args.days]

    files = find_files(args.paths)
    if not files:
        raise SystemExit("no recordings found")
    everything = []
    for f in files:
        try:
            everything.append(Recording(f, args.mass))
        except Exception as e:  # unreadable or foreign npz
            print(f"skipped {f}: {e}")
    recs = []
    for r in select(everything, args):
        try:
            if len(r.design["u"]) >= 30:
                recs.append(r)
            else:
                print(f"skipped {r.path.name}: too few moving samples")
        except SystemExit as e:
            print(f"skipped {r.path.name}: {e}")
    if not recs:
        raise SystemExit("no recordings left after selection")
    print(f"{len(recs)} recordings: robots {sorted({r.robot for r in recs}, key=str)}, "
          f"amax {sorted({r.amax for r in recs})}, days {sorted({r.day for r in recs})}")
    incomplete = [r.path.name for r in recs if not r.complete]
    if incomplete:
        print(f"note: {len(incomplete)} incomplete recordings included (--complete-only drops them)")

    import matplotlib
    if not args.show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    style(plt)
    Path(args.out_dir).mkdir(parents=True, exist_ok=True)
    colors = robot_colors(everything)  # fixed per robot, whatever is selected
    for name in args.plots:
        if name == "trials":
            plot_trials(plt, recs, args, amax_colors(everything))
        else:
            globals()[f"plot_{name}"](plt, recs, args, colors)
    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
