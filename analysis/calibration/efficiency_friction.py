"""Per-robot: linear output efficiency and Coulomb friction
(DEFAULT_PHYS_EFFICIENCY_XY, DEFAULT_PHYS_COULOMB_XY in ateam-controls/src/defaults.rs).

1. Fit: records forward, sideways and diagonal position moves, then least-squares fits
       m * a_local = eff * F_motor_local - k(dir) * coulomb * dir
   over moving samples, where F_motor comes from the wheel current setpoints, a_local
   from the KF position (Savitzky-Golay second derivative), and k(dir) is the firmware's
   roller direction factor (1 sideways). The coulomb printed is in the firmware's units
   (ground force for sideways motion, N).
2. Validate (--validate): the fit only covers the model's terms, so a fitted value
   can track worse than the compiled one (robot 2, Dec 2: fit 3.97 N / 0.90; 3.97 N with
   efficiency 0.72 tracked best). A/B candidates [coulomb_lin, coulomb_ang, viscous_lin,
   viscous_ang, eff_lin, eff_ang] (set as radio parameters FRICTION_MODEL and EFFICIENCY) on
   the move set and keep the one with the lowest tracking error.

    python analysis/calibration/efficiency_friction.py --home=0,0,3.14 --heading-ref 3.14
    python analysis/calibration/efficiency_friction.py --home=0,0,3.14 --heading-ref 3.14 \
        --skip-fit --validate 3.97,0.097,0,0,0.72,0.72 3.86,0.097,0,0,0.72,0.72
"""

from __future__ import annotations

import argparse
import math
import os
import re
import sys

import numpy as np
from scipy.signal import savgol_filter

sys.path.insert(0, os.path.dirname(__file__))
from common import CONTROLS_ROOT, M, R, add_common_args, load, move, record_during, set_friction, validate, wheels  # noqa: E402

KT = 0.0335  # motor torque constant (N m / A), DF45M024053-A2


def direction_factor(dx, dy):
    """Firmware RobotModel::friction_direction_factor: roller speed along (dx, dy),
    normalized to 1 for sideways (local y) motion."""
    D = M[:2].T  # wheel drive directions
    roller = lambda x, y: np.abs(x * D[:, 1] - y * D[:, 0]).sum()
    return roller(dx, dy) / roller(0.0, 1.0)


def fit(t, g, mass):
    # uniform 100 Hz resample of the KF position and current setpoints
    T = np.arange(t[0], t[-1], 0.01)
    x, y = np.interp(T, t, g("x")), np.interp(T, t, g("y"))
    th = np.interp(T, t, np.unwrap(g("th")))
    sg = lambda s, k: savgol_filter(s, 15, 3, deriv=k, delta=0.01)
    vx, vy, ax, ay = sg(x, 1), sg(y, 1), sg(x, 2), sg(y, 2)
    c, s = np.cos(th), np.sin(th)
    v_l = np.stack([c * vx + s * vy, -s * vx + c * vy], 1)
    a_l = np.stack([c * ax + s * ay, -s * ax + c * ay], 1)
    I = np.stack([np.interp(T, t, col) for col in wheels(g, "i_sp").T], 1)
    F = (KT / R) * I @ M.T  # motor-side local [Fx, Fy, Tz]

    speed = np.linalg.norm(v_l, axis=1)
    sel = np.where((speed > 0.1) & (np.abs(np.interp(T, t, g("gyro"))) < 1.0))[0][::2]
    rows, rhs = [], []
    for k in sel:
        u = v_l[k] / speed[k]
        kd = direction_factor(*u)
        for j in range(2):
            rows.append([F[k, j], -kd * u[j]])
            rhs.append(mass * a_l[k, j])
    A, b = np.array(rows), np.array(rhs)
    if len(sel) < 30:
        raise SystemExit(f"only {len(sel)} moving samples; did the moves run?")
    (eff, coulomb), *_ = np.linalg.lstsq(A, b, rcond=None)
    resid = np.sqrt(np.mean((A @ np.array([eff, coulomb]) - b) ** 2))
    return eff, coulomb, resid, len(sel)


# defaults.rs constants (DEFAULT_PHYS_*) in candidate order: FRICTION_MODEL then EFFICIENCY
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


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_args(ap)
    ap.add_argument("--mass", type=float, default=2.7, help="robot mass (kg), DEFAULT_PHYS_MASS")
    ap.add_argument("--no-run", action="store_true", help="fit an existing --out recording")
    ap.add_argument("--validate", nargs="*", default=[],
                    help="candidates 'coul_lin,coul_ang,visc_lin,visc_ang,eff_lin,eff_ang' to A/B "
                         "(set as FRICTION_MODEL and EFFICIENCY)")
    ap.add_argument("--repeats", type=int, default=2, help="move-set repeats per validation candidate")
    ap.add_argument("--skip-fit", action="store_true", help="only run --validate")
    args = ap.parse_args()

    if not args.skip_fit:
        if args.no_run:
            t, g = load(args.out)
        else:
            moves = [move(args, 0.2, 0, 0), move(args, 0, 0.2, 0), move(args, 0.15, 0.15, 0)]
            t, g = record_during(args, moves, duration=40)
        eff, coulomb, resid, n = fit(t, g, args.mass)
        print(f"fit over {n} moving samples (residual {resid:.2f} N):")
        print(f"  efficiency_xy = {eff:.3f}   -> DEFAULT_PHYS_EFFICIENCY_XY")
        print(f"  coulomb_xy    = {coulomb:.2f} N -> DEFAULT_PHYS_COULOMB_XY (fitted; validate before using)")
        print(f"  (forward motion sees k = {direction_factor(1, 0):.2f} of that)")
        if not args.validate:
            cur = current_friction_model()
            fit_c = [round(coulomb, 2), *cur[1:]]
            fit_ce = [round(coulomb, 2), *cur[1:4], round(eff, 2), cur[5]]
            fmt = lambda v: ",".join(f"{x:g}" for x in v)  # noqa: E731
            print("\nnext: --validate three candidates\n"
                  "(coulomb_lin, coulomb_ang, viscous_lin, viscous_ang, eff_lin, eff_ang; the fit only\n"
                  "estimates coulomb_lin and eff_lin, the rest stay at the compiled defaults):\n"
                  f"  1 compiled defaults          {fmt(cur)}\n"
                  f"  2 fitted coulomb_lin         {fmt(fit_c)}\n"
                  f"  3 fitted coulomb_lin + eff   {fmt(fit_ce)}\n"
                  f"  --skip-fit --validate {fmt(cur)} {fmt(fit_c)} {fmt(fit_ce)}")
    if args.validate:
        validate(args, set_friction, args.validate, "FRICTION_MODEL + EFFICIENCY")
        print("\nKeep the compiled defaults unless a candidate is better by more than ~1 mm on every\n"
              "repeat. To adopt one, set these constants (one set for all robots):")
        for i, name in enumerate(FRICTION_CONSTANTS):
            print(f"  field {i + 1} -> DEFAULT_PHYS_{name}")


if __name__ == "__main__":
    main()
