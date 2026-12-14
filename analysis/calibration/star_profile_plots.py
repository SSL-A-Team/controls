"""Plots of star_profile.py recordings: acceleration, braking and path-following vs travel
direction in the robot frame, compared across robots, firmware configs, days and runs, with
error bars over repeated recordings.

Give data folders (searched for r*_star*.npz recordings) or file globs; select robots,
accelerations, trials, days and configs with the flags. --by chooses what one series is
(robot, config, day, radius, run); fields that do not vary in the selection are left out
of the labels. Figures are written to --out-dir (one file per plot) and, with --show, opened.

The representation follows the omni-drive literature: the feasible acceleration of an
omnidirectional base is a direction-dependent envelope (Williams et al.'s acceleration
cones, Purwin & D'Andrea's acceleration envelope; "anisotropy" in maximum acceleration by
travel direction), bounded by actuator saturation (here the per-wheel FF current clamp)
and by wheel slip. So the measured points are drawn against the model envelope in polar
form, and also unrolled on a Cartesian direction axis, where error bars and small
differences between series are easier to read.

Plots (--plots, default all):
  envelope   polar: achieved acceleration (top) and braking (bottom) per commanded
             direction, one column per acceleration limit, over the model's feasible
             envelope (solid) and the commanded limit (dashed circle). Where a point sits
             on the envelope rather than the circle, the robot is current-limited.
  unrolled   the same on a 0-360 deg axis with error bars.
  ratio      achieved / planned acceleration and braking vs direction (1 = the firmware
             delivered its trajectory).
  deviation  max cross-track and heading error vs direction (path curving and yaw under
             saturation).
  settle     time to within 5 mm and overshoot vs direction.
  summary    per series vs acceleration limit: forward / sideways / diagonal achieved
             acceleration, anisotropy (forward / sideways) and the weakest direction.
  trials     per-recording medians in recording order (drift over a session: battery,
             warming motors, a compacting carpet), with battery minimum voltage.

Error bars (--err): ci95 (default; 95 % confidence interval of the mean, Student t), std
(sample standard deviation) or minmax (range). --err-over: recordings (each recording's
mean per direction is one sample, n = recordings; the default when a series has two or
more), legs (every leg is one sample) or auto.

    python analysis/calibration/star_profile_plots.py analysis/data/star_13DEC2026 \\
        --robots 2 3 --amax 1.5 3.0 --out-dir /tmp/star_plots
    python analysis/calibration/star_profile_plots.py analysis/data/star_* \\
        --robots 3 --by config --plots envelope deviation    # shipped vs nocap vs clip
    python analysis/calibration/star_profile_plots.py analysis/data/star_13DEC2026 \\
        --robots 3 --by run --err-over legs --plots unrolled trials
"""

from __future__ import annotations

import argparse
import collections
import glob
import math
import os
import re
import sys
import textwrap
from pathlib import Path

import numpy as np
from scipy import stats as sstats

sys.path.insert(0, os.path.dirname(__file__))
import star_profile as sp  # noqa: E402
from common import load, read_meta  # noqa: E402

PLOTS = ("envelope", "unrolled", "ratio", "deviation", "settle", "summary", "trials")
BY_FIELDS = ("robot", "config", "day", "radius", "run")
DIRS = ("fwd", "side", "diag")
DIR_LABEL = {"fwd": "forward", "side": "sideways", "diag": "diagonal"}

# Same reference palette as efficiency_friction_plots.py: fixed categorical order.
SERIES = ("#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647")
LINESTYLES = ("-", "--", ":", "-.")
MARKERS = ("o", "s", "^", "D")
TEXT, TEXT2, GRID, SURFACE = "#191919", "#666666", "#e6e6e6", "#ffffff"


# ---------------- data ----------------

class Recording:
    def __init__(self, path, model):
        self.path = Path(path)
        self.meta, self.log = read_meta(path)
        robot, self.day, tag, self.config = sp.recording_key(path, self.meta)
        self.robot = int(robot.lstrip("r")) if robot.lstrip("r").isdigit() else robot
        self.amax = float(self.meta.get("amax", int(tag) / 10.0 if tag.isdigit() else math.nan))
        m = re.search(r"star(\d+)", self.path.name)
        self.trial = self.meta.get("trial", int(m[1]) if m else 0)
        self.radius = float(self.meta.get("radius", math.nan))
        self.complete = self.meta.get("complete", True) if self.log else True
        self.model = model
        self._legs = None

    @property
    def legs(self):
        if self._legs is None:
            t, g = load(self.path)
            self._legs = sp.legs(t, g, self.model, self.meta, sp.tripped_windows(self.log))
        return self._legs

    @property
    def metrics(self):
        return sp.recording_metrics(self.legs)

    def field(self, name):
        return {"robot": f"r{self.robot}", "config": self.config, "day": self.day,
                "radius": f"{self.radius:.2f} m", "run": f"{self.day} #{self.trial} a{self.amax:g}"}[name]


def find_files(paths):
    files = set()
    for p in paths:
        p = os.path.expanduser(p)
        for h in glob.glob(p) or [p]:
            if os.path.isdir(h):
                files.update(glob.glob(os.path.join(h, "**", "r*_star*.npz"), recursive=True))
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
        if args.configs and r.config not in args.configs:
            continue
        if args.complete_only and not r.complete:
            continue
        keep.append(r)
    return keep


def err_bar(values, mode):
    """(centre, lower error, upper error) of a sample."""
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


class Series:
    """Recordings that form one plotted series, with a fixed colour and line style."""

    def __init__(self, key, label, recs, color, ls, marker="o", hollow=False):
        self.key, self.label, self.recs, self.color, self.ls = key, label, recs, color, ls
        self.marker, self.mfc = marker, SURFACE if hollow else color

    def err_over(self, args):
        if args.err_over != "auto":
            return args.err_over
        return "recordings" if len({r.path for r in self.recs}) >= 2 else "legs"

    def by_direction(self, q, args, amax=None):
        """{commanded direction: (centre, lo, hi, n)} of leg quantity q."""
        recs = [r for r in self.recs if amax is None or abs(r.amax - amax) < 1e-6]
        over = self.err_over(args)
        samples = collections.defaultdict(list)
        for r in recs:
            per = collections.defaultdict(list)
            for leg in r.legs:
                d = leg["cmd_dir"] if np.isfinite(leg.get("cmd_dir", math.nan)) else \
                    round(leg["dir_deg"] / args.bin_deg) * args.bin_deg % 360.0
                per[d].append(leg[q])
            for d, v in per.items():
                if over == "legs":
                    samples[d] += v
                else:
                    samples[d].append(float(np.nanmean(v)) if np.isfinite(v).any() else math.nan)
        out = {}
        for d in sorted(samples):
            c, lo, hi = err_bar(samples[d], args.err)
            out[d] = (c, lo, hi, sum(np.isfinite(samples[d])))
        return out


def make_series(recs, args):
    """Group recordings by --by; label with the --by fields that vary in the selection.
    Colour by the first varying field's value (so a robot keeps its colour when configs
    are compared), line style and marker (hollow after the first) by the second."""
    fields = [f for f in args.by if len({r.field(f) for r in recs}) > 1] or args.by[:1]
    groups = collections.defaultdict(list)
    for r in recs:
        groups[tuple(r.field(f) for f in args.by)].append(r)
    first = sorted({r.field(fields[0]) for r in recs}, key=str)
    second = sorted({r.field(fields[1]) for r in recs}, key=str) if len(fields) > 1 else []
    out = []
    for key in sorted(groups, key=str):
        rs = groups[key]
        vals = {f: rs[0].field(f) for f in args.by}
        color = SERIES[first.index(vals[fields[0]]) % len(SERIES)]
        k = second.index(vals[fields[1]]) if second else 0
        label = " ".join(vals[f] for f in fields)
        out.append(Series(key, label, rs, color, LINESTYLES[k % len(LINESTYLES)], MARKERS[k % len(MARKERS)], k > 0))
    return out


# ---------------- figure helpers ----------------

def style(plt):
    plt.rcParams.update({
        "figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE,
        "axes.edgecolor": TEXT2, "axes.labelcolor": TEXT, "axes.titlecolor": TEXT,
        "xtick.color": TEXT2, "ytick.color": TEXT2, "text.color": TEXT,
        "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8,
        "axes.spines.top": False, "axes.spines.right": False,
        "lines.linewidth": 1.5, "lines.markersize": 5, "errorbar.capsize": 3,
        "font.size": 9, "axes.titlesize": 10, "legend.frameon": False,
    })


def facet(plt, nrows, ncols, w=4.2, h=3.0, sharey="row", polar=False):
    w = max(w, 6.0 / ncols)
    kw = dict(subplot_kw=dict(projection="polar")) if polar else dict(sharey=sharey)
    return plt.subplots(nrows, ncols, figsize=(w * ncols, h * nrows), squeeze=False, **kw)


def finish(fig, name, args, note, legend=True):
    """Footnote, a figure-level legend row above it, then save."""
    w, h = fig.get_size_inches()
    lines = textwrap.wrap(note, width=int(w * 17))
    note_h = (0.02 + 0.13 * len(lines)) / h
    fig.text(0.01, 0.01, "\n".join(lines), color=TEXT2, fontsize=7, ha="left", va="bottom")
    bottom = note_h
    if legend:
        handles, labels = [], []
        for ax in fig.axes:
            for hd, lb in zip(*ax.get_legend_handles_labels()):
                if lb not in labels:
                    handles.append(hd)
                    labels.append(lb)
        if labels:
            ncol = max(1, min(len(labels), int(w // 1.7)))
            rows = math.ceil(len(labels) / ncol)
            fig.legend(handles, labels, loc="lower center", bbox_to_anchor=(0.5, note_h), ncol=ncol,
                       fontsize=8, frameon=False)
            bottom += (0.1 + 0.2 * rows) / h
    fig.tight_layout(rect=(0, bottom, 1, 1))
    out = Path(args.out_dir) / f"star_{name}.{args.format}"
    fig.savefig(out, dpi=150)
    print(f"wrote {out}")


def err_note(args, series):
    what = {"ci95": "95 % CI of the mean", "std": "±1 std", "minmax": "min-max"}[args.err]
    overs = sorted({s.err_over(args) for s in series})
    return f"error bars: {what} over {' / '.join(overs)}"


def amaxes(recs):
    return sorted({r.amax for r in recs})


def draw_dir(ax, s, data, label, polar=False, close=False):
    """One series of {direction: (c, lo, hi, n)} on a direction axis (deg, or polar rad)."""
    if not data:
        return
    d = np.array(list(data))
    c = np.array([v[0] for v in data.values()])
    lo = np.array([v[1] for v in data.values()])
    hi = np.array([v[2] for v in data.values()])
    x = np.radians(d) if polar else d
    if close and len(d) > 2:
        xl, cl = np.r_[x, x[0] + (2 * np.pi if polar else 360.0)], np.r_[c, c[0]]
    else:
        xl, cl = x, c
    ax.plot(xl, cl, color=s.color, ls=s.ls, lw=1.0, alpha=0.8)
    ax.errorbar(x, c, yerr=[lo, hi], color=s.color, marker=s.marker, mfc=s.mfc, ls="none", label=label,
                elinewidth=1.0)


def direction_axis(ax):
    ax.set_xlim(-5, 365)
    ax.set_xticks(range(0, 361, 45))
    ax.set_xlabel("direction in robot frame (deg; 0 fwd, 90 left)")


def model_curve(model, braking=False):
    ang = np.arange(0.0, 360.5, 1.0)
    return ang, np.array([model.feasible(a, braking=braking) for a in ang])


# ---------------- plots ----------------

def plot_envelope(plt, recs, series, args, model):
    am = amaxes(recs)
    fig, axes = facet(plt, 2, len(am), w=3.8, h=3.8, polar=True)
    for j, a in enumerate(am):
        for i, (q, braking, title) in enumerate((("a_acc", False, "acceleration"), ("a_dec", True, "braking"))):
            ax = axes[i, j]
            ang, mdl = model_curve(model, braking)
            ax.plot(np.radians(ang), mdl, color=TEXT, lw=1.0, label="model feasible (FF clamp)")
            ax.plot(np.radians(ang), np.full_like(ang, a), color=TEXT2, lw=1.0, ls="--", label="commanded limit")
            top = a * 1.2
            for s in series:
                data = s.by_direction(q, args, a)
                draw_dir(ax, s, data, s.label, polar=True, close=True)
                top = max([top] + [1.1 * (v[0] + v[2]) for v in data.values() if np.isfinite(v[0] + v[2])])
            ax.set_theta_zero_location("N")
            ax.set_rlim(0, top if args.rmax is None else args.rmax)
            ax.set_rlabel_position(112)
            ax.tick_params(labelsize=7)
            ax.set_title(f"{title} (m/s²), amax {a:g}", fontsize=9, pad=12)
    finish(fig, "envelope", args, err_note(args, series) + "; robot frame, forward up, left = 90 deg; "
           "the model envelope is clipped where it exceeds the axis (see unrolled); radius = achieved acceleration from the KF velocity slope over the planned acceleration (or "
           "braking) phase. Points on the dashed circle reached the commanded limit; points pulled in to "
           "the solid model envelope are current-limited; inside both is lost to friction, slip or control.")


def plot_unrolled(plt, recs, series, args, model):
    am = amaxes(recs)
    fig, axes = facet(plt, 2, len(am))
    for j, a in enumerate(am):
        for i, (q, braking, ylab) in enumerate((("a_acc", False, "achieved acceleration (m/s²)"),
                                                ("a_dec", True, "achieved braking (m/s²)"))):
            ax = axes[i, j]
            ang, mdl = model_curve(model, braking)
            ax.plot(ang, mdl, color=TEXT, lw=1.0, label="model feasible (FF clamp)")
            ax.axhline(a, color=TEXT2, lw=1.0, ls="--", label="commanded limit")
            for s in series:
                draw_dir(ax, s, s.by_direction(q, args, a), s.label)
            ax.set_ylim(0, a * 1.25 if args.rmax is None else args.rmax)
            direction_axis(ax)
            ax.set_ylabel(ylab)
            if i == 0:
                ax.set_title(f"amax {a:g} m/s²")
    finish(fig, "unrolled", args, err_note(args, series) + "; back legs count as the opposite direction")


def plot_dir_pair(plt, recs, series, args, name, quantities, note, ref=None):
    am = amaxes(recs)
    fig, axes = facet(plt, len(quantities), len(am))
    for j, a in enumerate(am):
        for i, (q, ylab) in enumerate(quantities):
            ax = axes[i, j]
            if ref is not None and ref[i] is not None:
                ax.axhline(ref[i], color=TEXT2, lw=1.0, ls=":")
            for s in series:
                draw_dir(ax, s, s.by_direction(q, args, a), s.label)
            direction_axis(ax)
            ax.set_ylabel(ylab)
            if i == 0:
                ax.set_title(f"amax {a:g} m/s²")
    finish(fig, name, args, err_note(args, series) + "; " + note)


def plot_ratio(plt, recs, series, args, model):
    plot_dir_pair(plt, recs, series, args, "ratio",
                  (("acc_ratio", "achieved / planned acceleration"), ("dec_ratio", "achieved / planned braking")),
                  "1 (dotted) = the firmware delivered its planned trajectory", ref=(1.0, 1.0))


def plot_deviation(plt, recs, series, args, model):
    plot_dir_pair(plt, recs, series, args, "deviation",
                  (("xtrack_mm", "max cross-track (mm)"), ("hdg_dev_deg", "max heading error (deg)")),
                  "per leg, max distance from the straight leg line and max heading error vs the trajectory "
                  "heading, up to the next leg (includes settling)")


def plot_settle(plt, recs, series, args, model):
    plot_dir_pair(plt, recs, series, args, "settle",
                  (("t5_s", "time to within 5 mm (s)"), ("over_mm", "overshoot along the leg (mm)")),
                  "time from the start of the leg's trajectory; leg length shown in the series' radius")


def plot_summary(plt, recs, series, args, model):
    quantities = (("fwd_acc", "forward accel (m/s²)", lambda: model.feasible(0.0)),
                  ("side_acc", "sideways accel (m/s²)", lambda: model.feasible(90.0)),
                  ("diag_acc", "diagonal accel (m/s²)", lambda: min(model.feasible(a) for a in (45, 135))),
                  ("fwd_side", "anisotropy (forward / sideways)", lambda: model.feasible(0.0) / model.feasible(90.0)),
                  ("min_acc", "weakest direction (m/s²)", lambda: min(model_curve(model)[1])),
                  ("xtrack_mm", "median max cross-track (mm)", None))
    fig, axes = facet(plt, 2, 3, w=3.4, h=2.8, sharey=False)
    am = amaxes(recs)
    for n, (q, ylab, ref) in enumerate(quantities):
        ax = axes[n // 3, n % 3]
        if ref is not None:
            ax.axhline(ref(), color=TEXT, lw=1.0, label="model at FF clamp")
        if q.endswith("_acc"):
            ax.plot(am, am, color=TEXT2, lw=1.0, ls="--", label="commanded limit")
        for k, s in enumerate(series):
            xs, c = [], []
            for a in am:
                rs = [r for r in s.recs if abs(r.amax - a) < 1e-6]
                if rs:
                    vals = [r.metrics[q] for r in rs]
                    if s.err_over(args) == "legs" and q in sp.QUANTITIES:
                        vals = [leg[q] for r in rs for leg in r.legs]
                    xs.append(a)
                    c.append(err_bar(vals, args.err))
            if not xs:
                continue
            off = (k - (len(series) - 1) / 2) * 0.02 * (max(am) - min(am) + 1)
            ax.errorbar(np.array(xs) + off, [v[0] for v in c], yerr=[[v[1] for v in c], [v[2] for v in c]],
                        color=s.color, ls=s.ls, marker=s.marker, mfc=s.mfc, label=s.label)
        ax.set_xlabel("acceleration limit (m/s²)")
        ax.set_ylabel(ylab)
    finish(fig, "summary", args, err_note(args, series).replace("legs", "recordings (legs for medians)")
           + "; direction classes: forward |cos| > 0.95, sideways |sin| > 0.95, diagonal both < 0.85; "
           "points offset sideways for legibility")


def plot_trials(plt, recs, series, args, model):
    quantities = (("acc_ratio", "median achieved / planned accel"), ("xtrack_mm", "median max cross-track (mm)"),
                  ("vbus_min", "min battery voltage (V)"))
    fig, axes = facet(plt, len(quantities), 1, w=7.0, h=2.2, sharey=False)
    for s in series:
        rs = sorted(s.recs, key=lambda r: (r.day, r.meta.get("recorded", ""), r.trial, r.amax))
        x = np.arange(len(rs))
        for i, (q, ylab) in enumerate(quantities):
            ax = axes[i, 0]
            if q == "vbus_min":
                y = [min((leg[q] for leg in r.legs), default=math.nan) for r in rs]
            else:
                y = [r.metrics[q] for r in rs]
            ax.plot(x, y, color=s.color, ls=s.ls, marker=s.marker, mfc=s.mfc, label=s.label if i == 0 else None)
            ax.set_ylabel(ylab, fontsize=8)
    axes[-1, 0].set_xlabel("recording, in recording order within each series")
    finish(fig, "trials", args, "one point per recording (all accelerations, in order); a trend within a "
           "series is drift over the session")


# ---------------- main ----------------

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("paths", nargs="+", help="data folders (searched for r*_star*.npz) or file globs")
    sel = ap.add_argument_group("selection")
    sel.add_argument("--robots", type=int, nargs="+", help="robot ids to include (default: all)")
    sel.add_argument("--amax", type=float, nargs="+", help="accelerations to include, e.g. 1.5 3.0")
    sel.add_argument("--trials", type=int, nargs="+", help="trial (recording repeat) numbers to include")
    sel.add_argument("--days", nargs="+", help="sessions to include, e.g. 13DEC2026")
    sel.add_argument("--configs", nargs="+", help="firmware config labels to include, e.g. shipped nocap")
    sel.add_argument("--complete-only", action="store_true", help="drop recordings with unfinished spokes")
    out = ap.add_argument_group("output")
    out.add_argument("--plots", nargs="+", choices=PLOTS, default=list(PLOTS), help="plots to make")
    out.add_argument("--by", nargs="+", choices=BY_FIELDS, default=["robot", "config"],
                     help="what makes one series (compare robots, configs, days, radii or single runs)")
    out.add_argument("--err", choices=("ci95", "std", "minmax"), default="ci95", help="error bar meaning")
    out.add_argument("--err-over", choices=("auto", "recordings", "legs"), default="auto",
                     help="error bar sample: per-recording means, or every leg; auto = recordings when a "
                          "series has two or more")
    out.add_argument("--bin-deg", type=float, default=15.0,
                     help="direction bin for recordings without commanded directions in their metadata")
    out.add_argument("--rmax", type=float, default=None, help="fixed acceleration axis limit (m/s²)")
    out.add_argument("--out-dir", default="star_plots", help="where figures are written")
    out.add_argument("--format", choices=("png", "pdf", "svg"), default="png")
    out.add_argument("--show", action="store_true", help="also open the figures")
    mdl = ap.add_argument_group("model")
    mdl.add_argument("--mass", type=float, default=None, help="robot mass (kg); default DEFAULT_PHYS_MASS")
    mdl.add_argument("--ff-limit", type=float, default=sp.FF_LIMIT_A,
                     help="per-wheel FF current clamp (A) of the model envelope")
    args = ap.parse_args()
    if args.days:
        args.days = [d.upper() for d in args.days]
    model = sp.Model(args.ff_limit, MASS=args.mass)

    files = find_files(args.paths)
    if not files:
        raise SystemExit("no recordings found")
    everything = []
    for f in files:
        try:
            everything.append(Recording(f, model))
        except Exception as e:  # unreadable or foreign npz
            print(f"skipped {f}: {e}")
    recs = []
    for r in select(everything, args):
        try:
            if len(r.legs) >= 2:
                recs.append(r)
            else:
                print(f"skipped {r.path.name}: no complete legs")
        except SystemExit as e:
            print(f"skipped {r.path.name}: {e}")
    if not recs:
        raise SystemExit("no recordings left after selection")
    series = make_series(recs, args)
    print(f"{len(recs)} recordings: robots {sorted({r.robot for r in recs}, key=str)}, amax {amaxes(recs)}, "
          f"days {sorted({r.day for r in recs})}, configs {sorted({r.config for r in recs})}")
    for s in series:
        print(f"  series {s.label}: {len(s.recs)} recordings, {sum(len(r.legs) for r in s.recs)} legs, "
              f"error bars over {s.err_over(args)}")
    incomplete = [r.path.name for r in recs if not r.complete]
    if incomplete:
        print(f"note: {len(incomplete)} incomplete recordings included (--complete-only drops them)")

    import matplotlib
    if not args.show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    style(plt)
    Path(args.out_dir).mkdir(parents=True, exist_ok=True)
    for name in args.plots:
        globals()[f"plot_{name}"](plt, recs, series, args, model)
    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
