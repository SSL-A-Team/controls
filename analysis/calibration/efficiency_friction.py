"""Per-robot: linear output efficiency and Coulomb friction
(DEFAULT_PHYS_EFFICIENCY_XY, DEFAULT_PHYS_COULOMB_XY in ateam-controls/src/defaults.rs).

1. Record: forward, sideways and diagonal out-and-back position moves, all in this
   process on one ROS node (one discovery wait per recording), recording
   ExtendedTelemetry until the last move ends. A move that trips on stale vision is
   re-run (--retries). --amax and --trials loop over several recordings, named
   r{robot}_{DDMMMYYYY}_efffric{trial}_amax{05}{suffix}.npz in --out-dir; each file
   also keeps its run metadata and per-move log. --record-only skips the fit so
   recordings come back to back; fit them all later with --fit-files.

2. Fit the model
       m * a_local = eff * F_motor_local - k(dir) * coulomb * dir
   over moving samples. F_motor comes from the wheel current setpoints, a_local from the
   KF position (Savitzky-Golay second derivative), and k(dir) is the firmware's roller
   direction factor (1 sideways). The coulomb printed is in the firmware's units
   (ground force for sideways motion, N).

   The least-squares fit (--method ols) treats F_motor as exact. In closed loop the
   controller's response to disturbances also lands in F_motor, which pulls eff (and
   coulomb with it) toward zero, more so at low accelerations (regression dilution).
   The instrumental-variables fit (--method iv) uses the planned acceleration (derivative of
   the trajectory velocity, robot frame), which disturbances do not move, as the
   instrument for F_motor. Both are printed by default; use iv.

3. Validate (--validate): the fit only covers the model's terms, so a fitted value
   can track worse than the compiled one (robot 2, Dec 2: fit 3.97 N / 0.90; 3.97 N with
   efficiency 0.72 tracked best). A/B candidates [coulomb_lin, coulomb_ang, viscous_lin,
   viscous_ang, eff_lin, eff_ang] (set as radio parameters FRICTION_MODEL and EFFICIENCY) on
   the move set and keep the one with the lowest tracking error.

    # record 5 trials at 3 accelerations, fit later
    python analysis/calibration/efficiency_friction.py -r 1 --home=-0.465,-0.10,0 --heading-ref 0 \\
        --area=-0.515,0,1.03,1.32,0 --amax 0.5 1.0 1.5 --trials 5 \\
        --out-dir 'analysis/data/efffric_{date}' --suffix _testpatch --record-only --resume
    python analysis/calibration/efficiency_friction.py --fit-files 'analysis/data/efffric_*/r*.npz'

    python analysis/calibration/efficiency_friction.py --home=0,0,3.14 --heading-ref 3.14 \\
        --skip-fit --validate 3.97,0.097,0,0,0.72,0.72 3.86,0.097,0,0,0.72,0.72
"""

from __future__ import annotations

import argparse
import collections
import glob
import math
import os
import re
import sys
import time
from pathlib import Path

import numpy as np
from scipy.signal import savgol_filter

sys.path.insert(0, os.path.dirname(__file__))
from common import (CONTROLS_ROOT, M, R, add_common_args, load, move, moves_done, read_meta,  # noqa: E402
                    record_moves, save_recording, set_friction, validate, wheels)

KT = 0.0335  # motor torque constant (N m / A), DF45M024053-A2
MOVES = ((0.2, 0.0), (0.0, 0.2), (0.15, 0.15))  # field-frame out-and-back moves (m) from home
ENC_TO_LOCAL = np.linalg.pinv(M.T / R).T  # wheel speeds (rad/s) -> local [vx, vy, w]


def direction_factor(dx, dy):
    """Firmware RobotModel::friction_direction_factor: roller speed along (dx, dy),
    normalized to 1 for sideways (local y) motion."""
    D = M[:2].T  # wheel drive directions
    roller = lambda x, y: np.abs(x * D[:, 1] - y * D[:, 0]).sum()
    return roller(dx, dy) / roller(0.0, 1.0)


def direction_name(u):
    """'fwd', 'side' or 'diag' for a local unit travel direction, None in between."""
    ax, ay = abs(u[0]), abs(u[1])
    return "fwd" if ax > 0.95 else "side" if ay > 0.95 else "diag" if max(ax, ay) < 0.85 else None


# ---------------- fitting ----------------

TRIP_EXCLUDE_AFTER = 1.0  # s after a tripped attempt ends (the robot coasts) also left out of the fit


def tripped_windows(log):
    """(t_start, t_end) host-clock windows of the tripped attempts in a record_moves log."""
    return [(e["t_start"], e["t_end"] + TRIP_EXCLUDE_AFTER) for e in log if e["code"] != 0]


def accel_filter(x, window, integrals):
    """Apply exactly the low-pass that the Savitzky-Golay second derivative of position puts
    on acceleration: integrate `integrals` times (2 for an acceleration-like signal, 1 for a
    velocity), then take the same second derivative. The cubic fit cancels the integration
    constants, so this is that filter's response divided by the ideal (2 pi f)^2."""
    y = np.asarray(x, float)
    for _ in range(integrals):
        y = np.cumsum(y, axis=0) * 0.01
    return savgol_filter(y, window, 3, deriv=2, delta=0.01, axis=0)


def design(t, g, mass, exclude=(), window=15, matched=True):
    """Per-sample fit inputs of one recording, on a uniform 100 Hz grid, keeping samples
    moving faster than 0.1 m/s and turning slower than 1 rad/s and outside the exclude
    windows (t_host clock: the tripped attempts of the recording's move log). Velocity and
    acceleration: Savitzky-Golay cubic over `window` samples (odd, 10 ms each). matched (default):
    the motor force and the planned acceleration get the same low-pass as the measured
    acceleration (accel_filter), so all three are compared over the same time scale; False is
    the original fit, where only the acceleration was smoothed. Forces in N (local x, y):
    F motor force from the current setpoints, ma measured m * a, ma_plan planned m * a;
    u unit travel direction, speed (m/s), k roller direction factor. slip: (direction, encoder distance /
    KF distance) per move."""
    T = np.arange(t[0], t[-1], 0.01)
    f = lambda k: np.interp(T, t, g(k))
    th = np.interp(T, t, np.unwrap(g("th")))
    c, s = np.cos(th), np.sin(th)
    rot = lambda q: np.c_[c * q[:, 0] + s * q[:, 1], -s * q[:, 0] + c * q[:, 1]]  # field -> local
    X = np.c_[f("x"), f("y")]
    v = rot(savgol_filter(X, window, 3, deriv=1, delta=0.01, axis=0))
    a = rot(savgol_filter(X, window, 3, deriv=2, delta=0.01, axis=0))
    vp = np.c_[f("traj_vel_x"), f("traj_vel_y")]
    a_plan = rot(accel_filter(vp, window, 1) if matched else np.gradient(vp, 0.01, axis=0))
    I = np.stack([np.interp(T, t, col) for col in wheels(g, "i_sp").T], 1)
    F = ((KT / R) * I @ M.T)[:, :2]
    if matched:
        F = accel_filter(F, window, 2)
    v_enc = np.stack([np.interp(T, t, col) for col in (wheels(g, "enc") @ ENC_TO_LOCAL).T], 1)[:, :2]
    speed = np.hypot(v[:, 0], v[:, 1])
    keep = np.ones(len(T), dtype=bool)
    if len(exclude):
        t_host = f("t_host")
        for t0, t1 in exclude:
            keep &= ~((t_host >= t0) & (t_host <= t1))
    sel = (speed > 0.1) & (np.abs(f("gyro")) < 1.0) & keep
    u = v[sel] / speed[sel, None]
    slip = []
    moving = speed > 0.03
    for i, j in np.flatnonzero(np.diff(np.r_[0, moving.astype(int), 0])).reshape(-1, 2):
        if j - i < 25 or speed[i:j].max() < 0.15 or not keep[i:j].all():
            continue
        um = v[i + np.argmax(speed[i:j])] / speed[i:j].max()
        name = direction_name(um)
        if name:
            slip.append((name, float((v_enc[i:j] @ um).sum() / (v[i:j] @ um).sum())))
    return dict(F=F[sel], ma=mass * a[sel], ma_plan=mass * a_plan[sel], u=u, speed=speed[sel],
                k=np.array([direction_factor(*q) for q in u]), slip=slip)


def fit(designs, iv=True):
    """Pooled fit over recordings: (eff, coulomb, residual N, samples, instrument
    strength). iv=False is the least-squares (ols) fit. Strength is the correlation of the
    planned with the measured motor force term; low values are expected at low
    accelerations (that is the dilution the iv fit removes), weak_instrument() says when
    there are too few samples for it."""
    A, Z, b = [], [], []
    for d in designs:
        fr = (-d["k"][:, None] * d["u"]).ravel()
        A.append(np.c_[d["F"].ravel(), fr])
        Z.append(np.c_[d["ma_plan"].ravel(), fr])
        b.append(d["ma"].ravel())
    n = sum(len(d["u"]) for d in designs)
    if n < 30:
        return math.nan, math.nan, math.nan, n, math.nan
    A, Z, b = np.vstack(A), np.vstack(Z), np.concatenate(b)
    try:  # the iv fit needs planned acceleration (traj_vel in telemetry)
        beta = np.linalg.solve(Z.T @ A, Z.T @ b) if iv else np.linalg.lstsq(A, b, rcond=None)[0]
    except np.linalg.LinAlgError:
        return math.nan, math.nan, math.nan, n, math.nan
    resid = float(np.sqrt(np.mean((A @ beta - b) ** 2)))
    with np.errstate(invalid="ignore", divide="ignore"):
        strength = float(np.corrcoef(A[:, 0], Z[:, 0])[0, 1])
    return float(beta[0]), float(beta[1]), resid, n, strength


def weak_instrument(r, n):
    """First-stage F statistic below 10: too little planned-acceleration signal."""
    return not (r * r / max(1e-12, 1.0 - r * r) * (2 * n - 2) >= 10.0)


def fit_along(designs, name, iv=True):
    """Fit along the travel direction for one direction class: (eff, friction force along
    travel N). iv=False is the least-squares (ols) form."""
    x, y, z = [], [], []
    for d in designs:
        m = np.array([direction_name(q) == name for q in d["u"]], dtype=bool)
        if not m.any():
            continue
        u = d["u"][m]
        x.append((d["F"][m] * u).sum(1))
        y.append((d["ma"][m] * u).sum(1))
        z.append((d["ma_plan"][m] * u).sum(1))
    if sum(map(len, x)) < 30:
        return math.nan, math.nan
    x, y, z = map(np.concatenate, (x, y, z))
    den = np.cov(z, x)[0, 1] if iv else np.var(x, ddof=1)
    if not abs(den) > 1e-12:
        return math.nan, math.nan
    eff = (np.cov(z, y)[0, 1] if iv else np.cov(x, y)[0, 1]) / den
    return float(eff), float(eff * x.mean() - y.mean())


METHODS = {"ols": False, "iv": True}  # ordinary least squares, instrumental variables


def metrics(designs, method):
    """Every fitted quantity of one method over these recordings (pooled), as a dict."""
    iv = METHODS[method]
    eff, coul, resid, n, strength = fit(designs, iv=iv)
    out = dict(eff=eff, coulomb=coul, resid_N=resid, samples=n)
    if iv:
        out["instrument_r"] = strength
    for name in ("fwd", "side", "diag"):
        out[f"{name}_eff"], out[f"{name}_N"] = fit_along(designs, name, iv=iv)
    return out


def slip_metrics(designs):
    """Median encoder / KF distance ratio per direction class (method independent)."""
    out = {}
    for name in ("fwd", "side", "diag"):
        v = [s for d in designs for k, s in d["slip"] if k == name]
        out[f"{name}_slip"] = float(np.median(v)) if v else math.nan
    return out


def recording_key(path, meta):
    """(robot, date, amax tag) for grouping, from the metadata or else the file name."""
    if meta.get("robot") is not None:
        return f"r{meta['robot']}", meta.get("date", "?"), f"{round(meta['amax'] * 10):02d}"
    m = re.search(r"r(\d+)_(\d{2}[A-Z]{3}\d{4})_efffric\d+_amax(\d+)", Path(path).name)
    return (f"r{m[1]}", m[2], m[3]) if m else (Path(path).stem, "?", "?")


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


def report(files, mass, methods=("ols", "iv"), csv_path=None, stats_detail=True):
    """Recording health and per-recording fits, then per robot / day / accel (and all accels
    of a robot-day) the pooled fit and statistics over the single-recording fits.
    csv_path: write the summary there and the per-recording values to *_recordings.csv."""
    groups = collections.defaultdict(list)
    per_rec = []
    hdr = " | ".join(f"{m + ' eff/coul':>12s}" for m in methods)
    print(f"{'file':52s} {'rows':>5s} {'dur s':>5s} {'vision':>6s} {'moves':>5s} | {hdr} | slip (encoder / KF distance)")
    for p in files:
        try:
            t, g = load(p)
        except SystemExit as e:
            print(f"{Path(p).name[:52]:52s} skipped: {e}")
            continue
        meta, log = read_meta(p)
        d = design(t, g, mass, tripped_windows(log))
        m = {k: metrics([d], k) for k in methods}
        done = f"{moves_done(log, meta.get('n_moves', 3))}/{meta.get('n_moves', 3)}" if log else "-"
        print(f"{Path(p).name[:52]:52s} {len(t):5d} {np.ptp(t):5.1f} {g('vis_upd').mean():6.2f} {done:>5s} | "
              + " | ".join(f"{m[k]['eff']:5.2f} / {m[k]['coulomb']:4.2f}" for k in methods) + " | "
              + " ".join(f"{k}:{s:.2f}" for k, s in d["slip"]))
        if len(d["u"]) < 30:
            print("    (too few moving samples: did the moves run?)")
            continue
        key = recording_key(p, meta)
        sl = slip_metrics([d])
        for k in methods:
            per_rec.append(dict(file=Path(p).name, robot=key[0], day=key[1], amax=key[2], method=k,
                                vision=float(g("vis_upd").mean()), moves=done, **m[k], **sl))
        groups[key].append((d, m, sl))

    summary = []
    quantities = ["eff", "coulomb", "fwd_eff", "fwd_N", "side_eff", "side_N", "diag_eff", "diag_N"]
    print("\nper robot / day / accel: pooled fit over all recordings, and statistics of the "
          "single-recording fits")
    for robot, day in sorted({k[:2] for k in groups}):
        tags = sorted({k[2] for k in groups if k[:2] == (robot, day)})
        for tag in tags + (["all"] if len(tags) > 1 else []):
            entries = [e for k, v in groups.items() if k[:2] == (robot, day) and tag in (k[2], "all") for e in v]
            ds = [e[0] for e in entries]
            slp = slip_metrics(ds)
            print(f"\n{robot} {day} amax {tag}: {len(ds)} recordings   slip fwd/side/diag "
                  + "/".join(f"{slp[f'{n}_slip']:.2f}" for n in ("fwd", "side", "diag")))
            for k in methods:
                pooled = metrics(ds, k)
                if stats_detail:
                    print(f"  {k:3s} {'':10s}" + "".join(f"{s:>8s}" for s in STAT_NAMES[1:]))
                for q in quantities + ["resid_N"]:
                    st = stats([e[1][k][q] for e in entries], pooled[q])
                    summary.append(dict(robot=robot, day=day, amax=tag, method=k, quantity=q, **st))
                    if stats_detail and q in quantities:
                        print(f"      {q:10s}" + "".join(f"{st[s]:8.3f}" for s in STAT_NAMES[1:]))
                if not stats_detail:
                    print(f"  {k:3s} eff {pooled['eff']:.2f}  coulomb {pooled['coulomb']:.2f} N  "
                          f"resid {pooled['resid_N']:.2f} N")
                if k == "iv" and weak_instrument(pooled.get("instrument_r", math.nan), pooled["samples"]):
                    print("      weak instrument (first-stage F < 10): iv fit unreliable")
            for q, v in slp.items():
                summary.append(dict(robot=robot, day=day, amax=tag, method="-", quantity=q,
                                    **stats([e[2][q] for e in entries], v)))
    print("\niv = instrumental-variables fit (use this), ols = ordinary least squares (diluted at low accel).\n"
          "pooled = one fit over all recordings of the group; mean..max are over single-recording fits\n"
          "(std, var with n-1). Per-direction N is the friction force along travel; slip > 1 means the\n"
          "wheels turned further than the KF says the robot moved.")
    if csv_path:
        csv_path = Path(csv_path)
        write_csv(csv_path, summary, ["robot", "day", "amax", "method", "quantity", *STAT_NAMES])
        write_csv(csv_path.with_name(csv_path.stem + "_recordings.csv"), per_rec,
                  ["file", "robot", "day", "amax", "method", "vision", "moves", "samples", "eff", "coulomb",
                   "resid_N", "instrument_r", *quantities[2:], "fwd_slip", "side_slip", "diag_slip"])
    return summary


# ---------------- recording ----------------

FRICTION_CONSTANTS = ("COULOMB_XY", "COULOMB_W", "VISCOUS_XY", "VISCOUS_W", "EFFICIENCY_XY", "EFFICIENCY_W")


def current_friction_model():
    """Compiled friction and efficiency defaults from defaults.rs (candidate order)."""
    src = (CONTROLS_ROOT / "ateam-controls/src/defaults.rs").read_text()
    vals = []
    for n in FRICTION_CONSTANTS:
        m = re.search(rf"DEFAULT_PHYS_{n}: f32 = ([0-9.]+);", src)
        if not m:
            raise SystemExit(f"DEFAULT_PHYS_{n} is not a plain number in defaults.rs")
        vals.append(float(m.group(1)))
    return vals


def planned_runs(args, date):
    """(trial, amax, path) of every recording to make, in recording order."""
    if not args.out_dir:
        if args.trials > 1 or len(args.amax) > 1:
            raise SystemExit("several --amax or --trials need --out-dir")
        return [(1, args.amax[0], Path(args.out))]
    out = Path(args.out_dir.replace("{date}", date))
    return [(n, a, out / f"r{args.robot}_{date}_efffric{n}_amax{round(a * 10):02d}{args.suffix}.npz")
            for n in range(1, args.trials + 1) for a in args.amax]


def is_complete(path):
    if not path.exists():
        return False
    meta, _ = read_meta(path)
    return bool(meta.get("complete"))


def record_run(args, trial, amax, path, date):
    """One recording of the move set, saved to path. Returns "ok" (all moves finished),
    "dropout" (lost vision or telemetry: worth re-running) or "tripped" (a safety trip)."""
    cmds = [move(args, dx, dy, 0, amax=amax) for dx, dy in MOVES]
    rows, columns, log = record_moves(args, cmds, retries=args.retries, record_imu=args.record_imu)
    done = moves_done(log, len(MOVES))
    if any(e["code"] == 1 for e in log):
        raise SystemExit(f"move refused ({log[-1]['reason']}): check --home, --area and the robot position")
    if len(rows) == 0:
        print("  nothing recorded; not saved")
        return "dropout"
    try:
        compiled = current_friction_model()
    except SystemExit:
        compiled = None
    meta = dict(robot=args.robot, trial=trial, amax=amax, date=date, home=args.home, heading_ref=args.heading_ref,
                area=os.environ.get("TDP_AREA", ""), suffix=args.suffix, n_moves=len(MOVES),
                complete=done == len(MOVES), compiled_friction=compiled, mass=args.mass, imu=args.record_imu,
                recorded=time.strftime("%Y-%m-%dT%H:%M:%S"))
    path.parent.mkdir(parents=True, exist_ok=True)
    save_recording(path, rows, columns, log, meta)
    retried = sum(e["attempt"] > 1 for e in log)
    print(f"  saved {len(rows)} rows, {done}/{len(MOVES)} moves" + (f" ({retried} retried)" if retried else "")
          + f" -> {path}")
    if done == len(MOVES):
        return "ok"
    return "dropout" if all(e["reason"] in ("", "vision stale") for e in log) else "tripped"


def ask(prompt, default=""):
    try:
        return input(prompt).strip().lower() or default
    except EOFError:
        return default


def record_all(args):
    if args.area:
        os.environ["TDP_AREA"] = args.area  # read by the move test's SafetyLimits
    date = time.strftime("%d%b%Y").upper()
    runs = planned_runs(args, date)
    made = []
    for i, (trial, amax, path) in enumerate(runs):
        if args.resume and is_complete(path):
            print(f"=== trial {trial} amax {amax}: {path.name} complete, skipped")
            continue
        auto_reruns = 1
        while True:
            print(f"=== r{args.robot} trial {trial} amax {amax}  ({i + 1}/{len(runs)})")
            status = record_run(args, trial, amax, path, date)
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
                report([str(path)], args.mass, args.methods, stats_detail=False)
        if i + 1 < len(runs) and not args.no_pause:
            if ask("re-centre the robot if needed; Enter to continue, q to quit ").startswith("q"):
                break
    return made


def main():
    class Formatter(argparse.RawDescriptionHelpFormatter, argparse.ArgumentDefaultsHelpFormatter):
        pass

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=Formatter)
    rec = ap.add_argument_group("recording (robot, bridge and vision running)")
    fitg = ap.add_argument_group("fitting (no robot needed)")
    val = ap.add_argument_group("validation")
    add_common_args(rec, pose_required=False, amax_nargs="+")
    fitg.add_argument("--mass", type=float, default=2.7, help="robot mass (kg), DEFAULT_PHYS_MASS")
    rec.add_argument("--trials", type=int, default=1, help="recordings per --amax value")
    rec.add_argument("--out-dir", type=str, default=None,
                    help="directory for named recordings ({date} becomes DDMMMYYYY); replaces --out")
    rec.add_argument("--suffix", type=str, default="", help="file name suffix, e.g. _testpatch")
    rec.add_argument("--area", type=str, default=None,
                    help="'cx,cy,length,width[,yaw_deg]' field area the moves must stay in (sets TDP_AREA)")
    rec.add_argument("--record-imu", action="store_true",
                     help="also record the raw IMU accelerometer (imu_ax, imu_ay; robot frame, bias not "
                          "removed) for efficiency_friction_explain.py")
    rec.add_argument("--retries", type=int, default=2, help="re-runs of a move that trips on stale vision")
    rec.add_argument("--record-only", action="store_true", help="record without fitting (fit later with --fit-files)")
    rec.add_argument("--resume", action="store_true", help="skip recordings in --out-dir that are already complete")
    rec.add_argument("--no-pause", action="store_true",
                     help="do not wait for Enter between recordings; a recording that lost vision or telemetry "
                          "is re-run once automatically, and repeated failures or safety trips still ask")
    fitg.add_argument("--fit-files", nargs="+", metavar="GLOB", help="fit existing recordings (no robot needed)")
    fitg.add_argument("--no-run", action="store_true", help="fit the existing --out recording")
    fitg.add_argument("--method", choices=("iv", "ols", "both"), default="both",
                    help="fit method(s) to report: iv (instrumental variables), ols (ordinary least squares)")
    fitg.add_argument("--csv", type=str, default=None,
                    help="write the summary statistics here (and per-recording fits to *_recordings.csv)")
    fitg.add_argument("--brief", action="store_true", help="pooled values only, no statistics table")
    val.add_argument("--validate", nargs="*", default=[],
                    help="candidates 'coul_lin,coul_ang,visc_lin,visc_ang,eff_lin,eff_ang' to A/B "
                         "(set as FRICTION_MODEL and EFFICIENCY)")
    val.add_argument("--repeats", type=int, default=2, help="move-set repeats per validation candidate")
    val.add_argument("--skip-fit", action="store_true", help="only run --validate")
    args = ap.parse_args()
    args.methods = ("ols", "iv") if args.method == "both" else (args.method,)

    if args.fit_files or args.no_run:
        files = ([args.out] if args.no_run else
                 sorted({f for pat in args.fit_files for f in (glob.glob(os.path.expanduser(pat)) or [pat])}))
        report(files, args.mass, args.methods, args.csv, not args.brief)
        return
    if args.home is None or args.heading_ref is None:
        ap.error("--home and --heading-ref are required to record")

    if not args.skip_fit:
        made = record_all(args)
        if made and not args.record_only and len(made) > 1:
            print("\nall recordings of this session:")
            report([str(p) for p in made], args.mass, args.methods, args.csv, not args.brief)
        if made and not args.record_only and not args.validate:
            t, g = load(made[-1])
            eff, coulomb = fit([design(t, g, args.mass, tripped_windows(read_meta(made[-1])[1]))], iv=args.method != "ols")[:2]
            cur = current_friction_model()
            fit_c = [round(coulomb, 2), *cur[1:]]
            fit_ce = [round(coulomb, 2), *cur[1:4], round(eff, 2), cur[5]]
            fmt = lambda v: ",".join(f"{x:g}" for x in v)  # noqa: E731
            print("\nnext: --validate three candidates (iv fit of the last recording; prefer a pooled\n"
                  "--fit-files value). Order: coulomb_lin, coulomb_ang, viscous_lin, viscous_ang, eff_lin,\n"
                  "eff_ang; the fit only estimates coulomb_lin and eff_lin, the rest stay compiled:\n"
                  f"  1 compiled defaults          {fmt(cur)}\n"
                  f"  2 fitted coulomb_lin         {fmt(fit_c)}\n"
                  f"  3 fitted coulomb_lin + eff   {fmt(fit_ce)}\n"
                  f"  --skip-fit --validate {fmt(cur)} {fmt(fit_c)} {fmt(fit_ce)}")
    if args.validate:
        args.amax = args.amax[0]
        validate(args, set_friction, args.validate, "FRICTION_MODEL + EFFICIENCY")
        print("\nKeep the compiled defaults unless a candidate is better by more than ~1 mm on every\n"
              "repeat. To adopt one, set these constants (one set for all robots):")
        for i, name in enumerate(FRICTION_CONSTANTS):
            print(f"  field {i + 1} -> DEFAULT_PHYS_{name}")


if __name__ == "__main__":
    main()
