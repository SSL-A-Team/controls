"""Stage checks from the ~100 Hz extended telemetry (no debug probe needed).

Works on recordings from ros_scripts/telem_record.py or ros_scripts/stand_test.py.
Telemetry carries fewer signals than the 1 kHz stage capture (hf_stage_check.py), so
the checks here are the relations visible in it:

  T0   telemetry rate and gaps
  S11  steady-state encoder model gain: compensated command (from the sent wheel
       speeds) / vel_u = 1/K per local axis, angular command passed through
  S9   wheel feed-forward current reconstructed from accel_u (exact while the
       slope limit is inactive): equals the motor current setpoint when the wheel
       speed loop is off; otherwise the difference is the speed loop's current
  S12  speed loop current vs (setpoint - encoder) speed error: gain fit
  S13  motor current setpoint within the wheel current limit; torque_limited count;
       motor voltage command within the motor board's voltage cap model

    python analysis/telem_stage_check.py rec.npz [--t0 2 --t1 20]
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stage_model as sm  # noqa: E402

# Wheel motor voltage cap (motor-controller/bin/wheel-torque/motor_config.h)
R_LOOP_OHM = 0.864
KE_V_PER_RADS = 858 / 256 / 1000 * 10  # MOTOR_KE_MV_PER_DRAD_Q8 -> V/(rad/s)
CAP_HEADROOM, CAP_MARGIN_A, CAP_KE_TOL = 0.25, 0.5, 0.10


def voltage_cap(i_cmd, hall_rads):
    i_allow = np.abs(i_cmd) * (1 + CAP_HEADROOM) + CAP_MARGIN_A
    bemf = KE_V_PER_RADS * np.abs(hall_rads)
    against = np.sign(hall_rads) * np.sign(i_cmd) < 0
    cap = R_LOOP_OHM * i_allow + np.where(against, -bemf * (1 + CAP_KE_TOL), bemf * (1 - CAP_KE_TOL))
    return np.maximum(cap, 0.0)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("npz")
    ap.add_argument("--t0", type=float, default=None, help="window start (s from the first row)")
    ap.add_argument("--t1", type=float, default=None)
    ap.add_argument("--wheel-loop", choices=["on", "off"], default=None,
                    help="wheel speed loop state (default: from a stand_test recording, else on)")
    ap.add_argument("--phys", action="append", default=[], help="Phys override k=v (see stage_model.Phys)")
    args = ap.parse_args()

    z = np.load(args.npz, allow_pickle=True)
    cols = list(z["columns"])
    wheel_loop = args.wheel_loop or (str(z["wheel_loop"]) if "wheel_loop" in z and str(z["wheel_loop"]) in ("on", "off")
                                     else "on")
    a = np.array(z["data"], float)
    if "vel_u_x" not in cols:
        raise SystemExit("recording has no controller stage columns; record with the current telem_record.py")
    t = a[:, cols.index("t_robot")]
    o = np.argsort(t)
    a, t = a[o], t[o]
    t, u = np.unique(t, return_index=True)
    a = a[u]
    rel = t - t[0]
    sel = np.ones(len(t), bool)
    if args.t0 is not None:
        sel &= rel >= args.t0
    if args.t1 is not None:
        sel &= rel <= args.t1
    a, t = a[sel], t[sel]
    g = lambda k: a[:, cols.index(k)]  # noqa: E731
    w4 = lambda f: np.stack([g(f"{f}{i}") for i in range(4)], 1)  # noqa: E731
    phys = sm.Phys()
    for kv in args.phys:
        k, v = kv.split("=")
        setattr(phys, k, float(v))
    model = sm.Model(phys)

    results = []

    def res(stage, desc, val, ok, note=""):
        results.append((stage, desc, val, ok, note))

    dt = np.diff(t)
    res("T0", "telemetry rate [Hz]", 1 / np.median(dt), 80 < 1 / np.median(dt) < 130)
    res("T0", "gaps > 50 ms", int((dt > 0.05).sum()), (dt > 0.05).mean() < 0.01, f"longest {dt.max() * 1e3:.0f} ms")

    th = g("th")
    vu_g = np.column_stack([g("vel_u_x"), g("vel_u_y"), g("vel_u_w")])
    vu = vu_g.copy()
    vu[:, :2] = sm.rot_apply(-th, vu_g[:, :2])  # vel_u is reported in the global frame
    au = np.column_stack([g("acc_u_x"), g("acc_u_y"), g("acc_u_w")])
    sp, enc, hall = w4("vel_sp"), w4("enc"), w4("hall")
    isp, tlim = w4("i_sp"), w4("tlim")
    vmot = w4("vmot")
    active = (g("bcm") > 1) & np.any(np.abs(sp) + np.abs(isp) > 0, axis=1)
    if active.sum() < 20:
        raise SystemExit("fewer than 20 active control rows in the window")

    # S11 steady state: vel_u roughly constant and moving.
    vcomp = sp @ model.wheel2vel.T
    dvu = np.vstack([np.zeros((1, 3)), np.abs(np.diff(vu, axis=0))])
    steady = active & (dvu[:, 0] < 0.01) & (dvu[:, 1] < 0.01)
    res("S11", "angular command passes through (median |err|) [rad/s]",
        float(np.median(np.abs(vcomp[active, 2] - vu[active, 2]))),
        np.median(np.abs(vcomp[active, 2] - vu[active, 2])) < 0.02)
    for i, ax in enumerate("xy"):
        m = steady & (np.abs(vu[:, i]) > 0.1)
        if m.sum() >= 10:
            gain = float(np.median(vcomp[m, i] / vu[m, i]))
            want = 1.0 / sm.ENC_MODEL_K[i]
            res("S11", f"steady-state compensated / vel_u, {ax} (expect 1/K = {want:.3f})", gain, abs(gain - want) < 0.02,
                f"n={int(m.sum())}")
        else:
            res("S11", f"steady-state gain {ax}", float("nan"), True, "no steady motion on this axis: skipped")

    # S9: FF current from accel_u.
    i_ff = au @ model.accel2wheel.T / phys.kt
    loop = isp - i_ff
    unsat = active[:, None] & (np.abs(isp) < sm.WHEEL_TOTAL_CURRENT_LIMIT_A - 0.1)
    if wheel_loop == "off":
        resid = float(np.percentile(np.abs(loop[unsat]), 95))
        res("S9", "FF current (from accel_u) == motor setpoint, p95 |diff| [A]", resid, resid < 0.1,
            "wheel speed loop off: the motors get the FF current only")
    else:
        e = sp - enc
        big = unsat & (np.abs(e) > 2.0)
        if big.sum() > 20:
            kp = float(np.sum(loop[big] * e[big]) / np.sum(e[big] ** 2))
            res("S12", "speed loop current / speed error fit [A/(rad/s)] (info)", kp, True,
                "1.03 nominal; loose at 100 Hz, use the stand speed-step test / HF capture")
        res("S12", "speed loop share of the current, rms [A] (info)", float(np.sqrt(np.mean(loop[active] ** 2))), True)

    # S13 limits.
    lim = sm.WHEEL_TOTAL_CURRENT_LIMIT_A
    res("S13", "max |motor current setpoint| [A]", float(np.abs(isp).max()), np.abs(isp).max() <= lim + 0.05,
        f"limit {lim:.2f} A")
    res("S13", "torque_limited rows (any wheel)", int(np.any(tlim > 0, axis=1).sum()), True, "info")
    if np.any(np.abs(vmot) > 0):
        cap = voltage_cap(isp, hall)
        over = (np.abs(vmot) - cap)[active]
        res("S13", "motor voltage command - voltage cap model, max [V]", float(over.max()), over.max() < 0.5,
            f"at cap ({'>'}cap-0.2 V) {100 * (over > -0.2).mean():.1f} % of rows")
    merr = w4("merr")
    res("S13", "motor master_error rows", int(np.any(merr > 0, axis=1).sum()), not np.any(merr > 0))

    print(f"{args.npz}: {len(t)} rows ({t[-1] - t[0]:.1f} s), {int(active.sum())} active\n")
    print(f"{'stage':6s} {'check':62s} {'value':>10s}  result")
    for stage, desc, val, ok, note in results:
        print(f"{stage:6s} {desc:62s} {val:10.4g}  {'PASS' if ok else 'FAIL'}  {note}")
    fails = sum(not r[3] for r in results)
    print(f"\n{len(results) - fails}/{len(results)} checks pass")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
