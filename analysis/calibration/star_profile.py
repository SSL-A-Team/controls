"""Per-robot: acceleration and tracking performance vs travel direction (star profile).

Python port of kenobi's TdpMotionPlay "star" pattern (TDP 2027 runbook F1/F2) that runs
without kenobi, in the style of efficiency_friction.py.

The question: how hard can the robot accelerate in each direction of its own frame, how
close does that come to what the model says the per-wheel feed-forward current clamp
allows, and how far does it curve off a straight line or yaw while doing it. Forward
should reach about twice sideways; a firmware config that clips wheel currents badly
should show up as cross-track and heading deviation in the directions where the model
says a wheel saturates.

1. Record: from --home, at the fixed home heading, one out-and-back position move
   (firmware trajectory, no planner) of --radius m along each of --directions directions
   in the robot frame, all in this process on one ROS node, recording ExtendedTelemetry
   until the last spoke ends. Each spoke starts from rest at home and holds --dwell s at
   each end. --extra-angles adds spokes at chosen robot-frame directions (e.g. a wheel
   axis or where the model's polar has a notch), --extra-repeats times each. --radius is
   one value, one per --amax, or auto: the distance the trajectory needs to reach --vmax
   (vmax^2 / amax, times --auto-factor for some cruise), so higher accelerations get the
   room to reach full speed; auto is clamped to what fits the area. A spoke that trips on
   stale vision is re-run (--retries). --amax and --trials loop over several recordings, named
   r{robot}_{DDMMMYYYY}_star{trial}_amax{30}_rad{035}{_config}{suffix}.npz in --out-dir; each file
   keeps its run metadata and per-spoke log. --record-only skips the analysis so
   recordings come back to back; analyze them all later with --fit-files.

2. Analyze every leg (out and back are separate legs, each starting from rest), found
   from the trajectory velocity in the telemetry:
       dir_deg      travel direction in the robot frame (0 forward, 90 left)
       a_plan       planned acceleration (slope of the trajectory speed), m/s^2
       a_acc        achieved acceleration (slope of the KF speed along the leg over the
                    planned acceleration phase); a_dec the same over the braking phase
       a_model      feasible acceleration of the model along dir: largest acceleration
                    every wheel can add on top of full Coulomb compensation within the
                    per-wheel FF clamp (--ff-limit); d_model the braking equivalent
       xtrack_mm    max distance from the straight leg line
       hdg_dev_deg  max heading error vs the trajectory heading
       track_mm     RMS |trajectory - estimate| while the trajectory moves
       t5_s         time from leg start until within 5 mm of the leg's end
       over_mm      overshoot past the end along the leg
       i_max, tlim  max wheel current setpoint (A), any torque_limited flag
   then per robot / day / accel / config a direction table (one row per commanded
   direction; back legs count as the opposite direction) and statistics over the
   recordings (pooled = all legs of the group).

    # 24 directions x 3 trials at 2 accels on the test patch, analyze later
    # (--area defaults to the vision field from ROS /field; --home center = its center)
    python analysis/calibration/star_profile.py -r 3 --home center --heading-ref 3.14 \\
        --directions 24 --extra-angles 30 60 --extra-repeats 2 \\
        --amax 1.5 3.0 --radius 0.3 auto --trials 3 --config shipped --out-dir 'analysis/data/star_{date}' --record-only --resume --no-pause
    python analysis/calibration/star_profile.py --fit-files 'analysis/data/star_*/r*.npz' \\
        --csv analysis/data/star.csv --plot analysis/data/star_figures
"""

from __future__ import annotations

import argparse
import collections
import glob
import math
import os
import random
import re
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
from common import (CONTROLS_ROOT, M, R, add_common_args, load, read_meta,  # noqa: E402
                    record_moves, resolve_area, resolve_home, save_recording, test_cmd, wheels)

FF_LIMIT_A = 6.63  # control-board WHEEL_FF_CURRENT_LIMIT_A (controller_params.rs)
TETHER_BOX = 0.25  # m, small_move_test SafetyLimits absolute box without TDP_AREA
TRIP_EXCLUDE_AFTER = 1.0  # s after a tripped attempt ends (the robot coasts) also left out


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


# ---------------- model ----------------

def phys_constants():
    """Plain-number DEFAULT_PHYS_* constants of defaults.rs the model needs."""
    src = (CONTROLS_ROOT / "ateam-controls/src/defaults.rs").read_text()
    out = {}
    for n in ("MASS", "IZ", "MOTOR_TORQUE_CONSTANT", "COULOMB_XY", "EFFICIENCY_XY"):
        m = re.search(rf"DEFAULT_PHYS_{n}: f32 = ([0-9.]+);", src)
        if not m:
            raise SystemExit(f"DEFAULT_PHYS_{n} is not a plain number in defaults.rs")
        out[n] = float(m.group(1))
    return out


def direction_factor(d):
    """RobotModel::friction_direction_factor: roller speed along unit local d, 1 sideways."""
    D = M[:2]
    roller = lambda x, y: float(np.abs(x * D[1] - y * D[0]).sum())  # noqa: E731
    return roller(*d) / roller(0.0, 1.0)


class Model:
    """numpy mirror of the firmware feed-forward (step Coulomb friction scaled by the
    roller direction factor, divided by output efficiency) and the per-wheel FF clamp."""

    def __init__(self, ff_limit=FF_LIMIT_A, **override):
        p = phys_constants()
        p.update({k: v for k, v in override.items() if v is not None})
        self.p, self.ff_limit = p, ff_limit
        inertia = np.diag([p["MASS"], p["MASS"], p["IZ"]])
        # local accel -> wheel current (A)
        self.a2i = np.linalg.pinv(M.T).T @ inertia * R / p["MOTOR_TORQUE_CONSTANT"] / p["EFFICIENCY_XY"]
        self.m = p["MASS"]

    def feasible(self, dir_deg, braking=False):
        """Largest linear acceleration (m/s^2) along robot-frame dir_deg (against it when
        braking) that every wheel can add on top of full Coulomb compensation of motion
        along dir_deg (firmware ControlContext::feasible_linear_accel)."""
        d = np.array([math.cos(math.radians(dir_deg)), math.sin(math.radians(dir_deg))])
        f = self.p["COULOMB_XY"] * direction_factor(d) * d  # friction compensation force (N)
        i_fric = self.a2i @ np.r_[f / self.m, 0.0]
        i_unit = self.a2i @ np.r_[-d if braking else d, 0.0]
        s = math.inf
        for i in range(4):
            if abs(i_unit[i]) < 1e-9:
                continue
            head = self.ff_limit - i_fric[i] if i_unit[i] > 0 else self.ff_limit + i_fric[i]
            s = min(s, head / abs(i_unit[i]))
        return max(s, 0.0)


# ---------------- analysis ----------------

def spokes_done(log):
    """Spokes in a record_moves log whose last attempt finished. Counted by attempt order
    (attempt 1 starts a spoke), not by offset as common.moves_done does, so repeated
    --extra-angles spokes each count."""
    last = []
    for e in log:
        if e["attempt"] == 1:
            last.append(e["code"])
        elif last:
            last[-1] = e["code"]
    return sum(c == 0 for c in last)


def tripped_windows(log):
    """(t_start, t_end) host-clock windows of the tripped attempts in a record_moves log."""
    return [(e["t_start"], e["t_end"] + TRIP_EXCLUDE_AFTER) for e in log if e["code"] != 0]


def slope(t, y):
    return float(np.polyfit(t, y, 1)[0]) if len(t) >= 3 else math.nan


def legs(t, g, model, meta, exclude=()):
    """One dict per leg of one recording (see the module doc). A leg is a run of moving
    trajectory; positioning moves (shorter than half the spoke radius or not starting or
    ending at home) and legs overlapping a tripped attempt are dropped."""
    pos = np.stack([g("x"), g("y")], 1)
    th = np.unwrap(g("th"))
    c, s = np.cos(th), np.sin(th)
    v_g = np.stack([c * g("vx_l") - s * g("vy_l"), s * g("vx_l") + c * g("vy_l")], 1)
    tp = np.stack([g("traj_pos_x"), g("traj_pos_y")], 1)
    tv = np.stack([g("traj_vel_x"), g("traj_vel_y")], 1)
    t_host = g("t_host")
    I = np.abs(wheels(g, "i_sp"))
    tlim = wheels(g, "tlim") > 0.5
    vbus = wheels(g, "vbus")
    home = np.array([float(v) for v in str(meta.get("home", "nan,nan,nan")).split(",")][:2])
    # Recordings with moves between several poses (straightaway.py) list each commanded
    # segment [x0, y0, x1, y1]; a leg must run one of them (either way), which also drops
    # the repositioning moves between them.
    segments = np.array(meta.get("segments", []), float).reshape(-1, 4)
    radius = float(meta.get("radius", 0.0))
    amax = float(meta.get("amax", math.nan))
    cmd_dirs = sorted({round(float(a) % 360.0, 2) for a in meta.get("directions_deg", [])}
                      | {round((float(a) + 180.0) % 360.0, 2) for a in meta.get("directions_deg", [])})

    moving = np.hypot(tv[:, 0], tv[:, 1]) > 0.02
    edges = np.flatnonzero(np.diff(np.r_[0, moving.astype(int), 0])).reshape(-1, 2)
    rows = []
    for k, (a, b) in enumerate(edges):
        a0 = max(a - 1, 0)
        start, end = tp[a0], tp[min(b, len(t) - 1)]
        length = float(np.linalg.norm(end - start))
        if b - a < 10 or length < max(0.05, 0.5 * radius):
            continue
        if len(segments):
            fwd = np.hypot(*(segments[:, :2] - start).T) + np.hypot(*(segments[:, 2:] - end).T)
            rev = np.hypot(*(segments[:, 2:] - start).T) + np.hypot(*(segments[:, :2] - end).T)
            if min(fwd.min(), rev.min()) > 0.06:
                continue
            out_leg = fwd.min() <= rev.min()
        elif np.all(np.isfinite(home)) and min(np.linalg.norm(start - home), np.linalg.norm(end - home)) > 0.03:
            continue
        else:
            out_leg = np.linalg.norm(start - home) <= 0.03
        if any(t_host[a] <= t1 and t_host[b - 1] >= t0 for t0, t1 in exclude):
            continue
        d = (end - start) / length
        dir_deg = math.degrees(math.atan2(d[1], d[0]) - th[a]) % 360.0
        cmd_dir = (min(cmd_dirs, key=lambda c: abs(math.remainder(dir_deg - c, 360.0)))
                   if cmd_dirs else math.nan)
        nxt = edges[k + 1][0] if k + 1 < len(edges) else len(t)  # hold window ends at the next leg
        tt = t - t[a]
        v_plan = tv[a:b] @ d
        v_kf = v_g[a:b] @ d
        pk = int(np.argmax(v_plan))
        acc = np.arange(0, pk)
        acc = acc[v_plan[acc] < 0.9 * v_plan[pk]]
        dec = np.arange(pk, b - a)
        dec = dec[v_plan[dec] < 0.9 * v_plan[pk]]
        rel = pos[a:nxt] - start
        along = rel @ d
        xtrack = np.abs(rel[:, 0] * d[1] - rel[:, 1] * d[0])
        # rows without a trajectory (robot off: traj all zero) have no heading setpoint
        has_traj = np.any(np.stack([g("traj_pos_x"), g("traj_pos_y"), g("traj_pos_w")], 1)[a:nxt] != 0.0, axis=1)
        hdg = np.abs(wrap(g("th")[a:nxt] - g("traj_pos_w")[a:nxt]))[has_traj]
        track = np.linalg.norm(tp[a:b] - pos[a:b], axis=1)
        err = np.linalg.norm(pos[a:nxt] - end, axis=1)
        r5 = np.flatnonzero(err < 0.005)
        a_plan = slope(tt[a:b][acc], v_plan[acc])
        a_acc = slope(tt[a:b][acc], v_kf[acc])
        d_plan = -slope(tt[a:b][dec], v_plan[dec])
        a_dec = -slope(tt[a:b][dec], v_kf[dec])
        rows.append(dict(
            leg="out" if out_leg else "back",
            dir_deg=dir_deg, cmd_dir=cmd_dir, length_m=length, a_cmd=amax, v_peak=float(v_kf.max()),
            a_plan=a_plan, a_acc=a_acc, a_model=model.feasible(dir_deg),
            d_plan=d_plan, a_dec=a_dec, d_model=model.feasible(dir_deg, braking=True),
            acc_ratio=a_acc / a_plan if a_plan > 0 else math.nan,
            dec_ratio=a_dec / d_plan if d_plan > 0 else math.nan,
            xtrack_mm=float(xtrack.max() * 1e3), hdg_dev_deg=float(np.degrees(hdg.max())),
            track_mm=float(np.sqrt((track ** 2).mean()) * 1e3),
            t_plan_s=float(tt[b - 1]), t5_s=float(tt[a + r5[0]]) if len(r5) else math.nan,
            over_mm=float(max(0.0, along.max() - length) * 1e3),
            final_mm=float(err[-1] * 1e3),
            i_max=float(I[a:b].max()), tlim=bool(tlim[a:b].any()), vbus_min=float(vbus[a:b].min())))
    return rows


def dir_class(dir_deg):
    """'fwd', 'side' or 'diag' for a robot-frame direction, None in between."""
    ax, ay = abs(math.cos(math.radians(dir_deg))), abs(math.sin(math.radians(dir_deg)))
    return "fwd" if ax > 0.95 else "side" if ay > 0.95 else "diag" if max(ax, ay) < 0.85 else None


def nanmed(v):
    v = np.array([x for x in v if np.isfinite(x)], float)
    return float(np.median(v)) if len(v) else math.nan


QUANTITIES = ("acc_ratio", "dec_ratio", "a_acc", "a_dec", "xtrack_mm", "hdg_dev_deg", "track_mm",
              "t5_s", "over_mm", "final_mm", "i_max")


def recording_metrics(rows):
    """Per-recording (or pooled) summary: medians over legs, direction-class accelerations,
    the weakest direction and the share of legs with a torque_limited flag."""
    out = {q: nanmed([r[q] for r in rows]) for q in QUANTITIES}
    for c in ("fwd", "side", "diag"):
        out[f"{c}_acc"] = nanmed([r["a_acc"] for r in rows if dir_class(r["dir_deg"]) == c])
    out["fwd_side"] = out["fwd_acc"] / out["side_acc"] if out["side_acc"] > 0 else math.nan
    out["min_acc"] = float(np.nanmin([r["a_acc"] for r in rows])) if rows else math.nan
    out["tlim_frac"] = float(np.mean([r["tlim"] for r in rows])) if rows else math.nan
    return out


def recording_key(path, meta):
    """(robot, date, amax tag, config) for grouping, from the metadata or else the file name."""
    if meta.get("robot") is not None:
        return (f"r{meta['robot']}", meta.get("date", "?"), f"{round(meta['amax'] * 10):02d}",
                meta.get("config") or "-")
    m = re.search(r"r(\d+)_(\d{2}[A-Z]{3}\d{4})_star\d+_amax(\d+)", Path(path).name)
    return (f"r{m[1]}", m[2], m[3], "-") if m else (Path(path).stem, "?", "?", "-")


STAT_NAMES = ("n", "pooled", "mean", "std", "var", "min", "median", "max")


def stats(values, pooled):
    v = np.array([x for x in values if np.isfinite(x)], float)
    if len(v) == 0:
        return dict(n=0, pooled=pooled, mean=math.nan, std=math.nan, var=math.nan,
                    min=math.nan, median=math.nan, max=math.nan)
    var = float(np.var(v, ddof=1)) if len(v) > 1 else math.nan
    return dict(n=len(v), pooled=pooled, mean=float(v.mean()), std=math.sqrt(var) if len(v) > 1 else math.nan,
                var=var, min=float(v.min()), median=float(np.median(v)), max=float(v.max()))


def write_csv(path, rows, fields):
    import csv
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=fields, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow({k: (f"{v:.6g}" if isinstance(v, float) else v) for k, v in r.items()})
    print(f"wrote {path}")


def direction_table(rows, bin_deg):
    """Legs by commanded robot-frame direction (or, for recordings without it, binned to
    bin_deg): list of (direction deg, legs)."""
    bins = collections.defaultdict(list)
    for r in rows:
        c = r.get("cmd_dir", math.nan)
        bins[c if np.isfinite(c) else round(r["dir_deg"] / bin_deg) * bin_deg % 360.0].append(r)
    return sorted(bins.items())


def print_direction_table(rows, bin_deg):
    print(f"    {'dir':>5s} {'n':>3s} {'a_plan':>6s} {'a_acc':>11s} {'a_mdl':>5s} {'a_dec':>11s} {'d_mdl':>5s}"
          f" {'xtrk mm':>7s} {'hdg deg':>7s} {'track':>5s} {'t5 s':>5s} {'Imax':>5s} tlim")
    for center, rs in direction_table(rows, bin_deg):
        f = lambda q: np.array([r[q] for r in rs], float)  # noqa: E731
        sd = lambda q: float(np.nanstd(f(q), ddof=1)) if len(rs) > 1 else math.nan  # noqa: E731
        print(f"    {center:5.1f} {len(rs):3d} {np.nanmean(f('a_plan')):6.2f}"
              f" {np.nanmean(f('a_acc')):5.2f}+-{sd('a_acc'):4.2f} {rs[0]['a_model']:5.2f}"
              f" {np.nanmean(f('a_dec')):5.2f}+-{sd('a_dec'):4.2f} {rs[0]['d_model']:5.2f}"
              f" {np.nanmean(f('xtrack_mm')):7.1f} {np.nanmean(f('hdg_dev_deg')):7.2f}"
              f" {np.nanmean(f('track_mm')):5.1f} {np.nanmean(f('t5_s')):5.2f} {np.nanmax(f('i_max')):5.2f}"
              f" {sum(r['tlim'] for r in rs):3d}")


SUMMARY_QUANTITIES = QUANTITIES + ("fwd_acc", "side_acc", "diag_acc", "fwd_side", "min_acc", "tlim_frac")


def report(files, model, csv_path=None, stats_detail=True, bin_deg=15.0, plot_dir=None):
    """Recording health and per-recording summaries, then per robot / day / accel / config
    the direction table over all legs and statistics over the single-recording values.
    csv_path: write the summary there and every leg to *_legs.csv."""
    groups = collections.defaultdict(list)
    all_legs = []
    print(f"{'file':52s} {'rows':>5s} {'dur s':>5s} {'vision':>6s} {'spokes':>6s} {'legs':>4s} | "
          f"{'acc/plan':>8s} {'dec/plan':>8s} {'fwd/side':>8s} {'min acc':>7s} {'xtrk mm':>7s} {'hdg deg':>7s}"
          f" {'t5 s':>5s} {'tlim':>4s}")
    for p in files:
        try:
            t, g = load(p)
        except SystemExit as e:
            print(f"{Path(p).name[:52]:52s} skipped: {e}")
            continue
        meta, log = read_meta(p)
        rows = legs(t, g, model, meta, tripped_windows(log))
        n = meta.get("n_moves", 0)
        done = f"{spokes_done(log)}/{n}" if log else "-"
        m = recording_metrics(rows)
        print(f"{Path(p).name[:52]:52s} {len(t):5d} {np.ptp(t):5.1f} {g('vis_upd').mean():6.2f} {done:>6s}"
              f" {len(rows):4d} | {m['acc_ratio']:8.2f} {m['dec_ratio']:8.2f} {m['fwd_side']:8.2f}"
              f" {m['min_acc']:7.2f} {m['xtrack_mm']:7.1f} {m['hdg_dev_deg']:7.2f} {m['t5_s']:5.2f}"
              f" {m['tlim_frac']:4.0%}")
        if len(rows) < 2:
            print("    (no complete legs: did the spokes run?)")
            continue
        key = recording_key(p, meta)
        for r in rows:
            all_legs.append(dict(file=Path(p).name, robot=key[0], day=key[1], amax=key[2], config=key[3], **r))
        groups[key].append((rows, m))

    summary = []
    print("\nper robot / day / accel / config: direction table over all legs (mean +- std), and "
          "statistics of the single-recording values")
    for robot, day, config in sorted({(k[0], k[1], k[3]) for k in groups}):
        tags = sorted({k[2] for k in groups if (k[0], k[1], k[3]) == (robot, day, config)})
        for tag in tags + (["all"] if len(tags) > 1 else []):
            entries = [e for k, v in groups.items()
                       if (k[0], k[1], k[3]) == (robot, day, config) and tag in (k[2], "all") for e in v]
            rows = [r for e in entries for r in e[0]]
            pooled = recording_metrics(rows)
            radii = sorted({round(r["length_m"], 2) for r in rows})
            print(f"\n{robot} {day} amax {tag} config {config}: {len(entries)} recordings, {len(rows)} legs, "
                  f"leg length {radii[0]:.2f}" + (f"-{radii[-1]:.2f}" if radii[-1] > radii[0] else "") + " m")
            if stats_detail and tag != "all":
                print_direction_table(rows, bin_deg)
                print(f"  {'':12s}" + "".join(f"{s:>8s}" for s in STAT_NAMES[1:]))
            for q in SUMMARY_QUANTITIES:
                st = stats([e[1][q] for e in entries], pooled[q])
                summary.append(dict(robot=robot, day=day, amax=tag, config=config, quantity=q, **st))
                if stats_detail and tag != "all":
                    print(f"  {q:12s}" + "".join(f"{st[s]:8.3f}" for s in STAT_NAMES[1:]))
            if not stats_detail or tag == "all":
                print(f"  acc/plan {pooled['acc_ratio']:.2f}  dec/plan {pooled['dec_ratio']:.2f}  "
                      f"fwd {pooled['fwd_acc']:.2f} side {pooled['side_acc']:.2f} m/s^2 (x{pooled['fwd_side']:.2f})  "
                      f"min {pooled['min_acc']:.2f}  xtrack {pooled['xtrack_mm']:.1f} mm  "
                      f"hdg {pooled['hdg_dev_deg']:.2f} deg  t5 {pooled['t5_s']:.2f} s  tlim {pooled['tlim_frac']:.0%}")
    print("\nratios are achieved / planned acceleration (1 = the firmware delivered its trajectory);\n"
          "a_mdl / d_mdl = the model's feasible accel / braking at the FF clamp, the ceiling a planned\n"
          "accel above it cannot reach. Distances/times are medians over legs; pooled = all legs of\n"
          "the group, mean..max over single-recording medians (std, var with n-1).")
    if csv_path:
        csv_path = Path(csv_path)
        write_csv(csv_path, summary, ["robot", "day", "amax", "config", "quantity", *STAT_NAMES])
        write_csv(csv_path.with_name(csv_path.stem + "_legs.csv"), all_legs,
                  ["file", "robot", "day", "amax", "config", "leg", "dir_deg", "cmd_dir", "length_m", "a_cmd", "v_peak",
                   "a_plan", "a_acc", "a_model", "d_plan", "a_dec", "d_model", "acc_ratio", "dec_ratio",
                   "xtrack_mm", "hdg_dev_deg", "track_mm", "t_plan_s", "t5_s", "over_mm", "final_mm",
                   "i_max", "tlim", "vbus_min"])
    if plot_dir and all_legs:
        plot(all_legs, model, plot_dir)
    return summary


def plot(all_legs, model, out_dir):
    """star_accel_polar (achieved accel and braking vs direction over the model) and
    star_deviation (cross-track and heading deviation vs direction), one series per
    amax / config."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    series = collections.defaultdict(list)
    for r in all_legs:
        series[f"{r['robot']} a{r['amax']} {r['config']}".replace(" -", "")].append(r)
    ang = np.arange(0, 361, 2.0)
    fig, axs = plt.subplots(1, 2, subplot_kw=dict(projection="polar"), figsize=(9, 4.6))
    for ax, q, mq, title in ((axs[0], "a_acc", False, "acceleration"), (axs[1], "a_dec", True, "braking")):
        ax.plot(np.radians(ang), [model.feasible(a, braking=mq) for a in ang], "k-", lw=0.9, label="model feasible")
        for label, rs in series.items():
            line, = ax.plot(np.radians([r["dir_deg"] for r in rs]), [r[q] for r in rs], "o", ms=3, label=label)
            ax.plot(np.radians([r["dir_deg"] for r in rs]), [r["a_plan" if q == "a_acc" else "d_plan"] for r in rs],
                    "x", ms=3, color=line.get_color(), alpha=0.5)
        ax.set_theta_zero_location("N")
        ax.set_title(f"{title} (m/s$^2$), robot frame, forward up; x = planned", fontsize=9)
    axs[0].legend(loc="lower left", bbox_to_anchor=(0.0, -0.25), fontsize=7, ncol=2)
    fig.tight_layout()
    for ext in ("pdf", "png"):
        fig.savefig(out / f"star_accel_polar.{ext}", dpi=200)
    fig, axs = plt.subplots(1, 2, figsize=(9, 3), sharex=True)
    for label, rs in series.items():
        rs = sorted(rs, key=lambda r: r["dir_deg"])
        axs[0].plot([r["dir_deg"] for r in rs], [r["xtrack_mm"] for r in rs], "o", ms=3, label=label)
        axs[1].plot([r["dir_deg"] for r in rs], [r["hdg_dev_deg"] for r in rs], "o", ms=3, label=label)
    axs[0].set_ylabel("max cross-track (mm)")
    axs[1].set_ylabel("max heading error (deg)")
    for ax in axs:
        ax.set_xlabel("direction in robot frame (deg)")
        ax.set_xticks(range(0, 361, 45))
    axs[0].legend(fontsize=7)
    fig.tight_layout()
    for ext in ("pdf", "png"):
        fig.savefig(out / f"star_deviation.{ext}", dpi=200)
    print(f"wrote {out}/star_accel_polar.{{pdf,png}}, star_deviation.{{pdf,png}}")


# ---------------- recording ----------------

def spoke_dirs(args, trial):
    """Robot-frame directions (deg) of every spoke, in recording order: --directions evenly
    spaced from --dir-offset-deg, then --extra-angles (--extra-repeats times each);
    --shuffle randomizes the order (seeded by the trial, so it is reproducible)."""
    dirs = [args.dir_offset_deg + 360.0 * k / args.directions for k in range(args.directions)]
    dirs += [a for _ in range(args.extra_repeats) for a in args.extra_angles]
    if args.shuffle:
        random.Random(trial).shuffle(dirs)
    return dirs


def spoke_offsets(args, dirs, radius):
    """Field-frame (dx, dy) of spokes of length radius along robot-frame dirs (home heading)."""
    theta = float(args.home.split(",")[2])
    return [(round(radius * math.cos(theta + math.radians(a)), 4),
             round(radius * math.sin(theta + math.radians(a)), 4)) for a in dirs]


def max_radius(args):
    """Largest spoke length (m) whose ends all stay --margin inside the area (or the tether
    box) from --home, over every direction of the star."""
    hx, hy, th = (float(v) for v in args.home.split(","))
    if args.area:
        v = [float(x) for x in args.area.split(",")]
        cx, cy, hl, hw = v[0], v[1], v[2] / 2.0, v[3] / 2.0
        yaw = math.radians(v[4]) if len(v) == 5 else 0.0
    else:
        cx, cy, hl, hw, yaw = 0.0, 0.0, TETHER_BOX, TETHER_BOX, 0.0
    hl, hw = hl - args.margin, hw - args.margin
    dx, dy = hx - cx, hy - cy
    px, py = math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy
    if abs(px) > hl or abs(py) > hw:
        return 0.0
    r = math.inf
    for a in set(spoke_dirs(args, 1)):
        ux, uy = math.cos(th + math.radians(a) - yaw), math.sin(th + math.radians(a) - yaw)
        for p, u, h in ((px, ux, hl), (py, uy, hw)):
            if abs(u) > 1e-9:
                r = min(r, ((h if u > 0 else -h) - p) / u)
    return max(r, 0.0)


def run_radius(args, i, amax, r_fit):
    """Spoke length for the i-th --amax: its --radius entry (one value applies to all);
    auto = distance to reach --vmax at amax times --auto-factor, clamped to r_fit."""
    spec = args.radius[i] if len(args.radius) > 1 else args.radius[0]
    if spec != "auto":
        r = float(spec)
        if r > r_fit + 1e-9:
            raise SystemExit(f"--radius {r} leaves the {'area' if args.area else 'tether box'} "
                             f"(margin {args.margin} m) from --home {args.home}; at most {r_fit:.2f} m fits")
        return r
    want = args.auto_factor * args.vmax ** 2 / amax
    if want > r_fit:
        r = math.floor(r_fit * 100) / 100
        print(f"note: amax {amax}: auto radius {want:.2f} m (reaches {args.vmax} m/s) does not fit; "
              f"using {r:.2f} m, peak {math.sqrt(amax * r):.2f} m/s")
        return r
    return round(want, 2)


def planned_runs(args, date):
    """(trial, amax, radius, path) of every recording to make, in recording order."""
    r_fit = max_radius(args)
    radii = [run_radius(args, i, a, r_fit) for i, a in enumerate(args.amax)]
    if not args.out_dir:
        if args.trials > 1 or len(args.amax) > 1:
            raise SystemExit("several --amax or --trials need --out-dir")
        return [(1, args.amax[0], radii[0], Path(args.out))]
    out = Path(args.out_dir.replace("{date}", date))
    cfg = f"_{args.config}" if args.config else ""
    return [(n, a, r, out / f"r{args.robot}_{date}_star{n}_amax{round(a * 10):02d}_rad{round(r * 100):03d}"
             f"{cfg}{args.suffix}.npz")
            for n in range(1, args.trials + 1) for a, r in zip(args.amax, radii)]


def is_complete(path):
    if not path.exists():
        return False
    meta, _ = read_meta(path)
    return bool(meta.get("complete"))


def record_run(args, trial, amax, radius, path, date):
    """One star, saved to path. Returns "ok" (all spokes finished), "dropout" (lost vision
    or telemetry: worth re-running) or "tripped" (a safety trip)."""
    dirs = spoke_dirs(args, trial)
    offsets = spoke_offsets(args, dirs, radius)
    cmds = [test_cmd("small_move_test", args, "--dx", dx, "--dy", dy, "--dtheta-deg", 0.0,
                     "--amax", amax, "--alphamax", 10.0 * amax / 3.0, "--vmax", args.vmax, "--wmax", 3.0,
                     "--cycles", 1, "--hold", args.dwell) for dx, dy in offsets]
    rows, columns, log = record_moves(args, cmds, retries=args.retries)
    done = spokes_done(log)
    if any(e["code"] == 1 for e in log):
        raise SystemExit(f"spoke refused ({log[-1]['reason']}): check --home, --area, --radius and the robot position")
    if len(rows) == 0:
        print("  nothing recorded; not saved")
        return "dropout"
    meta = dict(robot=args.robot, trial=trial, amax=amax, vmax=args.vmax, date=date, home=args.home,
                heading_ref=args.heading_ref, area=os.environ.get("TDP_AREA", ""), suffix=args.suffix,
                config=args.config, radius=radius, directions_deg=dirs, extra_angles=args.extra_angles, dwell=args.dwell,
                n_moves=len(cmds), complete=done == len(cmds), mass=args.mass,
                recorded=time.strftime("%Y-%m-%dT%H:%M:%S"))
    path.parent.mkdir(parents=True, exist_ok=True)
    save_recording(path, rows, columns, log, meta)
    retried = sum(e["attempt"] > 1 for e in log)
    print(f"  saved {len(rows)} rows, {done}/{len(cmds)} spokes" + (f" ({retried} retried)" if retried else "")
          + f" -> {path}")
    if done == len(cmds):
        return "ok"
    return "dropout" if all(e["reason"] in ("", "vision stale") for e in log) else "tripped"


def ask(prompt, default=""):
    try:
        return input(prompt).strip().lower() or default
    except EOFError:
        return default


def record_all(args, model):
    if args.area:
        os.environ["TDP_AREA"] = args.area  # read by the move test's SafetyLimits
    if args.abort_speed is not None:
        os.environ["TDP_MAX_SPEED"] = str(args.abort_speed)
    date = time.strftime("%d%b%Y").upper()
    runs = planned_runs(args, date)
    trip = args.abort_speed if args.abort_speed is not None else 0.8
    for amax, radius in sorted({(a, r) for _, a, r, _ in runs}):
        peak = min(args.vmax, math.sqrt(amax * radius))
        print(f"amax {amax}: radius {radius:.2f} m, peak {peak:.2f} m/s, {len(spoke_dirs(args, 1))} spokes")
        if peak > 0.9 * trip:
            print(f"warning: spokes peak near {peak:.2f} m/s, the speed trip is {trip:.2f} m/s "
                  "(lower --radius / --vmax, or raise --abort-speed if untethered)")
    if args.dry_run:
        for trial, amax, radius, path in runs:
            print(f"  trial {trial} amax {amax} radius {radius:.2f} -> {path}")
        return []
    made = []
    for i, (trial, amax, radius, path) in enumerate(runs):
        if args.resume and is_complete(path):
            print(f"=== trial {trial} amax {amax}: {path.name} complete, skipped")
            continue
        auto_reruns = 1
        while True:
            print(f"=== r{args.robot} trial {trial} amax {amax}  ({i + 1}/{len(runs)})")
            status = record_run(args, trial, amax, radius, path, date)
            if status == "ok":
                break
            if args.no_pause and status == "dropout" and auto_reruns:
                auto_reruns -= 1
                print("  incomplete (lost vision or telemetry); re-running once")
                continue
            if status == "tripped":  # check the robot before choosing; Enter quits
                a = ask("  safety trip: [r]e-run, [s]kip, [q]uit (default)? ", "q")
            else:
                a = ask("  incomplete: [r]e-run (default), [s]kip, [q]uit? ", "r")
            if a.startswith("q"):
                return made
            if a.startswith("s"):
                break
        if path.exists():
            made.append(path)
            if not args.record_only:
                report([str(path)], model, stats_detail=False, bin_deg=args.bin_deg)
        if i + 1 < len(runs) and not args.no_pause:
            if ask("re-centre the robot if needed; Enter to continue, q to quit ").startswith("q"):
                break
    return made


def main():
    class Formatter(argparse.RawDescriptionHelpFormatter, argparse.ArgumentDefaultsHelpFormatter):
        pass

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=Formatter)
    rec = ap.add_argument_group("recording (robot, bridge and vision running)")
    star = ap.add_argument_group("star pattern")
    ana = ap.add_argument_group("analysis (no robot needed)")
    add_common_args(rec, pose_required=False, amax_nargs="+")
    rec.add_argument("--trials", type=int, default=1, help="recordings per --amax value")
    rec.add_argument("--out-dir", type=str, default=None,
                     help="directory for named recordings ({date} becomes DDMMMYYYY); replaces --out")
    rec.add_argument("--suffix", type=str, default="", help="file name suffix, e.g. _testpatch")
    rec.add_argument("--config", type=str, default="",
                     help="firmware config label (e.g. shipped, nocap, clip): in the file name and metadata, "
                          "and a separate group in the analysis")
    rec.add_argument("--area", type=str, default="ros",
                     help="field area the spokes must stay in (sets TDP_AREA, untethered): 'ros' reads the "
                          "vision field from /field, or 'cx,cy,length,width[,yaw_deg]'; 'none' is the "
                          "+/-0.25 m tether box")
    rec.add_argument("--abort-speed", type=float, default=None,
                     help="KF speed (m/s) that trips the move test (sets TDP_MAX_SPEED); default 2.5 with --area, "
                          "else the tether 0.8")
    rec.add_argument("--dry-run", action="store_true",
                     help="print the planned recordings (radius, spokes, file names) without moving the robot")
    rec.add_argument("--retries", type=int, default=2, help="re-runs of a spoke that trips on stale vision")
    rec.add_argument("--record-only", action="store_true", help="record without analysis (later with --fit-files)")
    rec.add_argument("--resume", action="store_true", help="skip recordings in --out-dir that are already complete")
    rec.add_argument("--no-pause", action="store_true",
                     help="do not wait for Enter between recordings; a recording that lost vision or telemetry "
                          "is re-run once automatically, and repeated failures or safety trips still ask")
    star.add_argument("--radius", nargs="+", default=["0.3"], metavar="M|auto",
                      help="spoke length (m): one value for every --amax, or one per --amax; auto = distance "
                           "to reach --vmax at that amax (x --auto-factor), clamped to the area")
    star.add_argument("--auto-factor", type=float, default=1.25,
                      help="auto radius = factor x vmax^2 / amax (1 just reaches vmax; more adds cruise)")
    star.add_argument("--directions", type=int, default=12, help="spokes, evenly spaced in the robot frame")
    star.add_argument("--extra-angles", type=float, nargs="+", default=[], metavar="DEG",
                      help="extra spokes at these robot-frame directions (0 forward, 90 left)")
    star.add_argument("--extra-repeats", type=int, default=1, help="spokes per --extra-angles direction")
    star.add_argument("--dir-offset-deg", type=float, default=0.0,
                      help="robot-frame direction of the first spoke (e.g. 7.5 to interleave a 24-spoke star)")
    star.add_argument("--shuffle", action="store_true",
                      help="randomize the spoke order per trial (decorrelates direction from battery and heat)")
    star.add_argument("--vmax", type=float, default=2.0, help="linear speed limit of the spokes (m/s)")
    star.add_argument("--dwell", type=float, default=1.0, help="hold at each end of a spoke (s)")
    star.add_argument("--margin", type=float, default=0.1, help="distance spoke ends keep from the area edge (m)")
    ana.add_argument("--fit-files", "--analyze", nargs="+", metavar="GLOB",
                     help="analyze existing recordings (no robot needed)")
    ana.add_argument("--no-run", action="store_true", help="analyze the existing --out recording")
    ana.add_argument("--mass", type=float, default=None, help="robot mass (kg) for the model; default DEFAULT_PHYS_MASS")
    ana.add_argument("--ff-limit", type=float, default=FF_LIMIT_A,
                     help="per-wheel FF current clamp (A) of the model, WHEEL_FF_CURRENT_LIMIT_A")
    ana.add_argument("--bin-deg", type=float, default=15.0, help="direction bin of the direction table (deg)")
    ana.add_argument("--csv", type=str, default=None,
                     help="write the summary statistics here (and every leg to *_legs.csv)")
    ana.add_argument("--plot", type=str, default=None, metavar="DIR",
                     help="write star_accel_polar and star_deviation figures to DIR")
    ana.add_argument("--brief", action="store_true", help="pooled values only, no direction or statistics table")
    args = ap.parse_args()
    model = Model(args.ff_limit, MASS=args.mass)
    if args.mass is None:
        args.mass = model.p["MASS"]

    if args.fit_files or args.no_run:
        files = ([args.out] if args.no_run else
                 sorted({f for pat in args.fit_files for f in (glob.glob(os.path.expanduser(pat)) or [pat])}))
        report(files, model, args.csv, not args.brief, args.bin_deg, args.plot)
        return
    if args.home is None or args.heading_ref is None:
        ap.error("--home and --heading-ref are required to record")
    args.area = resolve_area(args.area)
    args.home = resolve_home(args.home, args.area, args.heading_ref)
    if len(args.home.split(",")) != 3:
        ap.error("--home must be 'x,y,theta'")
    if len(args.radius) not in (1, len(args.amax)):
        ap.error("--radius takes one value or one per --amax")
    for v in args.radius:
        try:
            if v != "auto" and float(v) <= 0:
                raise ValueError
        except ValueError:
            ap.error(f"--radius {v!r}: a positive length (m) or auto")
    if args.directions < 0 or (args.directions == 0 and not args.extra_angles):
        ap.error("need --directions > 0 or --extra-angles")
    if args.abort_speed is None and args.area:
        args.abort_speed = 2.5

    made = record_all(args, model)
    if made and not args.record_only and len(made) > 1:
        print("\nall recordings of this session:")
        report([str(p) for p in made], model, args.csv, not args.brief, args.bin_deg, args.plot)
    elif made and not args.record_only and (args.csv or args.plot):
        report([str(p) for p in made], model, args.csv, False, args.bin_deg, args.plot)


if __name__ == "__main__":
    main()
