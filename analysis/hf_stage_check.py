"""Stage-by-stage check of a controller stage capture (1 kHz, `hf-capture-stages`).

Every stage output in the capture is recomputed from the captured inputs of that
stage with the Python mirror of the firmware (stage_model.py) and the residual is
compared with the capture quantization. A failing stage points at the stage whose
implementation (or parameter) differs from the design.

    python analysis/hf_stage_check.py rtt.log [--bypass 0] [--mode track] [--plot out.png]

--mode track   position / trajectory tracking maneuvers (S4-S6: the tracking law)
--mode vel     velocity maneuvers (LOCAL/GLOBAL_VELOCITY): reference velocity plus
               the angular rate feedback, no position feedback
--mode open    open-loop maneuvers (*_ACCEL_OPEN_LOOP): reference only
--mode output  anything else: only S7-S11 are checked
--bypass       stage bypass mask the `stage-test` firmware ran with
               (radio parameter DEBUG_CONTROL_STAGE_BYPASS_BIT_MASK)
--phys k=v     physical parameter overrides when PHYS_* params were changed by radio,
               e.g. --phys coulomb_xy=0 --phys eff_xy=1
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stage_model as sm  # noqa: E402
from hf_capture_decode import load_set_valid  # noqa: E402

XYW = ("x", "y", "w")


def cols(d, prefix, axes):
    return np.column_stack([d[f"{prefix}{a}"] for a in axes])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", help="RTT log with HFCAP rows, or an .npz written by hf_capture_decode.py")
    ap.add_argument("--bypass", type=int, default=0)
    ap.add_argument("--mode", choices=["track", "vel", "open", "output"], default="track")
    ap.add_argument("--phys", action="append", default=[], help="Phys field override k=v")
    ap.add_argument("--fb-xy", type=float, nargs=3, default=sm.POS_FB_XY, metavar=("K", "MAX", "AJ"))
    ap.add_argument("--fb-w", type=float, nargs=4, default=sm.POS_FB_W, metavar=("K", "MAX", "AJ", "VEL_K"))
    ap.add_argument("--plot", default=None, help="write a per-stage residual figure")
    ap.add_argument("--t0", type=float, default=0.0, help="analyze from this time into the capture (s)")
    ap.add_argument("--t1", type=float, default=None,
                    help="analyze up to this time into the capture (s), e.g. before a safety trip locks the motors out")
    args = ap.parse_args()

    if args.log.endswith(".npz"):
        z = np.load(args.log)
        names, a = list(z["names"]), z["data"]
        valid = z["valid"] if "valid" in z else np.ones(len(a), bool)
    else:
        set_name, names, a, valid = load_set_valid(args.log)
        if set_name != "stages":
            raise SystemExit(f"{set_name} capture; build the control board with --features hf-capture-stages")
    i0 = int(round(args.t0 * 1000))
    i1 = len(a) if args.t1 is None else int(round(args.t1 * 1000))
    a = a[i0:i1]
    valid = np.asarray(valid, bool)[i0:i1]
    d = {n: a[:, i] for i, n in enumerate(names)}
    n = len(a)
    phys = sm.Phys()
    for kv in args.phys:
        k, v = kv.split("=")
        if not hasattr(phys, k):
            raise SystemExit(f"unknown Phys field {k}")
        setattr(phys, k, float(v))
    model = sm.Model(phys)
    bp = args.bypass
    print(f"{n} samples ({n / 1000:.2f} s), bypass mask {bp} "
          f"[{', '.join(k for k, b in sm.BYPASS.items() if bp & b) or 'none'}], mode {args.mode}")

    results = []  # (stage, description, max residual, tolerance, unit)
    series = {}

    def row_mask(m):
        """Validity for a residual over all m = n rows, or m = n - 1 consecutive-row pairs."""
        if m == len(valid):
            return valid
        if m == len(valid) - 1:
            return valid[1:] & valid[:-1]
        raise ValueError(f"residual over {m} rows of {len(valid)}: pass vmask")

    def check(stage, desc, got, want, tol, unit, vmask=None):
        """tol may be per sample (broadcast against the residual). Rows lost to RTT
        overflow (interpolated by the decoder) are not checked: residuals over all
        rows (or consecutive pairs) are masked automatically; for a row subset, pass
        vmask = valid[subset]."""
        res = np.asarray(got, float) - np.asarray(want, float)
        if res.ndim >= 1 and len(res):
            vm = row_mask(len(res)) if vmask is None else np.asarray(vmask, bool)
            res = res.copy()
            res[~vm] = np.nan
        r = np.abs(res)
        t = np.asarray(tol, float)
        if t.ndim == 1 and r.ndim == 2 and len(t) == len(r):
            t = t[:, None]
        t = np.broadcast_to(t, r.shape)
        fin = np.isfinite(r)
        if not fin.any():
            results.append((stage, desc, float("nan"), float("nan"), unit))
            return
        excess = np.where(fin, r - t, -np.inf)
        worst = np.unravel_index(np.argmax(excess), r.shape)
        mx = float(r[worst]) if excess[worst] > 0 else float(r[fin].max())
        results.append((stage, desc, mx, float(t[worst]) if excess[worst] > 0 else float(t[fin].max()), unit))
        series[f"{stage} {desc}"] = res

    # S0: loop timing - consecutive ticks, no skipped control cycles.
    # Only between rows that were actually captured (interpolated ticks are not real).
    vi = np.flatnonzero(valid)
    dt_tick = np.diff(np.round(d["tick"][vi])) % 256  # the captured control sequence number wraps at 256
    skipped = int(np.sum(dt_tick != (np.diff(vi) % 256)))
    if len(vi) < len(valid):
        print(f"   {len(valid) - len(vi)} rows lost to RTT overflow are excluded from the checks")
    results.append(("S0", "control ticks consecutive (count of gaps)", skipped, 0, "gaps"))

    ref_pos = cols(d, "ref_", ("x", "y", "th"))
    ref_vel = cols(d, "ref_v", XYW)
    ref_acc = cols(d, "ref_a", XYW)
    err = cols(d, "err_", ("x", "y", "th"))
    est_th = sm.wrap(ref_pos[:, 2] - err[:, 2])
    est_xy = ref_pos[:, :2] - err[:, :2]
    est_w = d["est_w"]
    vtrk = cols(d, "vtrk_", XYW)
    vu = cols(d, "vu_", XYW)
    au = cols(d, "au_", XYW)
    ffa = cols(d, "ffacc_", XYW)
    fff = cols(d, "fffric_", XYW)
    wkin = cols(d, "wkin", range(4))
    wset = cols(d, "wset", range(4))
    itgt = cols(d, "itgt", range(4))
    iff = cols(d, "iff", range(4))
    wmeas = cols(d, "wmeas", range(4))
    itot = cols(d, "itot", range(4))

    if args.mode == "track":
        # The XY errors are captured to +-327 mm; beyond that S4/S5 can't be checked.
        ok = np.all(np.abs(err[:, :2]) < 0.32, axis=1)
        tr = sm.tracking(ref_pos[ok], ref_vel[ok], ref_acc[ok], est_xy[ok], est_th[ok], est_w[ok],
                         tuple(args.fb_xy), tuple(args.fb_w), bp)
        # Feedback uses the estimate heading; the capture holds the reference heading at
        # 1 mrad and the error at 0.01 mrad, so heading-rotated values are good to ~1e-3.
        check("S4", "anti-jitter scale xy", d["scale_xy"][ok], tr["scale_xy"], 2e-3, "", vmask=valid[ok])
        check("S4", "anti-jitter scale w", d["scale_w"][ok], tr["scale_w"], 2e-3, "", vmask=valid[ok])
        check("S5", "XY position P (robot frame) [m/s]", np.column_stack([d["p_x"], d["p_y"]])[ok],
              tr["p_xy"], 3e-3, "m/s", vmask=valid[ok])
        check("S5", "theta position P [rad/s]", d["p_w"][ok], tr["p_w"], 2e-3, "rad/s", vmask=valid[ok])
        # rate_fb = VEL_K * (ref_vw - est_w), both captured at 1 mrad/s: up to 3 mrad/s.
        check("S5", "theta rate feedback [rad/s]", d["rate_fb_w"][ok], tr["rate_fb"], 3.5e-3, "rad/s", vmask=valid[ok])
        # Reference velocity is quantized at 1 mm/s and rotated by the 1 mrad heading.
        tol_v = 4e-3 + 1e-3 * np.abs(ref_vel[ok, :2]).max(initial=0)
        check("S6", "tracking velocity xy [m/s]", vtrk[ok, :2], tr["vel_track"][:, :2], tol_v, "m/s", vmask=valid[ok])
        # ref + P + rate feedback, each recomputed from 1 mrad/s-quantized captures.
        check("S6", "tracking velocity w [rad/s]", vtrk[ok, 2], tr["vel_track"][:, 2], 5e-3, "rad/s", vmask=valid[ok])
        acc_want = sm.rot_comp(tr["acc_track"], est_w[ok], bp)
        tol_a = 4e-3 + 2e-3 * np.abs(ref_acc[ok, :2]).max(initial=0)
        check("S6/S7", "tracking accel xy (after rot comp) [m/s^2]", au[ok, :2], acc_want[:, :2], tol_a, "m/s^2", vmask=valid[ok])
        # The anti-jitter scale is recomputed from the 0.01 mrad error (1e-3 relative).
        check("S6/S7", "tracking accel w [rad/s^2]", au[ok, 2], acc_want[:, 2],
              0.03 + 2e-3 * np.abs(ref_acc[ok, 2]), "rad/s^2", vmask=valid[ok])

    if args.mode in ("vel", "open"):
        # run_vel_track / run_traj_open_loop: the reference rotated into the robot frame
        # at the estimated heading; vel adds VEL_K * (w_ref - w_est), and its angular
        # acceleration is the clamped reference rate difference (checked loosely).
        kv = 0.0 if args.mode == "open" or bp & sm.BYPASS["W_FB"] else args.fb_w[3]
        want_v = np.column_stack([sm.rot_apply(-est_th, ref_vel[:, :2]),
                                  ref_vel[:, 2] + kv * (ref_vel[:, 2] - est_w)])
        tol_v = 4e-3 + 1e-3 * np.abs(ref_vel[:, :2]).max(initial=0)
        check("S6", "velocity output xy [m/s]", vtrk[:, :2], want_v[:, :2], tol_v, "m/s")
        check("S6", "velocity output w [rad/s]", vtrk[:, 2], want_v[:, 2], 4e-3 + 2e-3 * kv, "rad/s")
        if kv:
            check("S5", "rate feedback [rad/s]", d["rate_fb_w"], kv * (ref_vel[:, 2] - est_w), 3e-3, "rad/s")
        acc_want = sm.rot_comp(np.column_stack([sm.rot_apply(-est_th, ref_acc[:, :2]), ref_acc[:, 2]]), est_w, bp)
        tol_a = 4e-3 + 2e-3 * np.abs(ref_acc[:, :2]).max(initial=0)
        check("S6/S7", "accel output xy (after rot comp) [m/s^2]", au[:, :2], acc_want[:, :2], tol_a, "m/s^2")

    # S7: rotation compensation (stop-state speed limit not modeled: flag if active).
    vu_want = sm.clamp_vel(sm.rot_comp(vtrk, est_w, bp))
    check("S7", "vel_u = rot(-w dt/2) vel_track [m/s, rad/s]", vu, vu_want, 3e-3, "m/s")

    # S8: feed-forward split.
    want_ffa = np.zeros_like(au) if bp & sm.BYPASS["ACCEL_FF"] else model.ff_accel_part(au)
    # Friction direction comes from the tracking velocity without the angular rate
    # feedback (ManeuverSetpoints::body_vel_ref), rotation-compensated and clamped like
    # vel_u (controller/tracking.rs wheel_setpoints).
    vfric = vtrk.copy()
    vfric[:, 2] -= d["rate_fb_w"]
    vref = sm.clamp_vel(sm.rot_comp(vfric, est_w, bp))
    want_fff = np.zeros_like(vu) if bp & sm.BYPASS["FRICTION_FF"] else model.ff_friction_part(vref)
    check("S8", "accel FF xy = accel_u / eff [m/s^2]", ffa[:, :2], want_ffa[:, :2], 4e-3, "m/s^2")
    check("S8", "accel FF w [rad/s^2]", ffa[:, 2], want_ffa[:, 2], 0.03, "rad/s^2")
    # Friction FF switches sign at the 1 cm/s deadband; skip ticks right at it.
    # The reference velocity is captured at 1 mm/s: allow for the direction
    # quantization at low speed.
    speed = np.hypot(vref[:, 0], vref[:, 1])
    edge = np.abs(speed - sm.FRICTION_XY_MIN_SPEED) < 2e-3
    tol_f = 4e-3 + np.hypot(want_fff[:, 0], want_fff[:, 1]) * 1.5e-3 / np.maximum(speed, 1e-3)
    check("S8", "friction FF xy [m/s^2]", fff[~edge, :2], want_fff[~edge, :2], tol_f[~edge], "m/s^2",
          vmask=valid[~edge])
    # The friction angular velocity is recomputed from two 1 mrad/s-quantized captures
    # (vtrk_w - rate_fb_w), so its side of the friction deadband is unknown within ~2 mrad/s of it.
    edge_w = np.abs(np.abs(vref[:, 2]) - sm.FRICTION_W_MIN_SPEED) < 2e-3
    check("S8", "friction FF w [rad/s^2]", fff[~edge_w, 2], want_fff[~edge_w, 2], 0.03, "rad/s^2",
          vmask=valid[~edge_w])

    # S9: kinematics.
    # vel_u at 1 mm/s through 1/r: ~0.06 rad/s worst case.
    check("S9", "kinematic wheel speed [rad/s]", wkin, vu @ model.vel2wheel.T, 0.07, "rad/s")
    check("S9", "wheel FF current target [A]", itgt, model.wheel_current(ffa + fff), 0.01, "A")

    # S10: slope limit (initialized from the first captured output) + per-wheel clamp.
    max_step = np.inf if bp & sm.BYPASS["SLOPE_LIMIT"] else sm.SLOPE_LIMIT_A_PER_TICK
    # Replay the limiter (its state is the pre-clamp value, so it keeps rising under the
    # clamp), restarting from the captured output after each run of lost rows.
    iff_want = np.full_like(itgt[1:], np.nan)
    starts = [0] + [k for k in range(1, len(valid)) if valid[k] and not valid[k - 1]]
    ends = starts[1:] + [len(valid)]
    for s0, s1 in zip(starts, ends):
        if s1 - s0 > 1:
            iff_want[s0:s1 - 1] = sm.slope_limit(itgt[s0 + 1:s1], iff[s0], max_step)
    iff_want = np.clip(iff_want, -sm.WHEEL_FF_CURRENT_LIMIT_A, sm.WHEEL_FF_CURRENT_LIMIT_A)
    check("S10", "wheel FF current sent [A]", iff[1:], iff_want, 0.01, "A")
    step = np.abs(np.diff(iff, axis=0))[row_mask(len(iff) - 1)].max(initial=0)
    results.append(("S10", "max FF current step per tick [A]", step,
                    max_step + 2e-3 if np.isfinite(max_step) else np.inf, "A"))

    # S11: encoder model. The compensated local command is recovered from the sent
    # wheel speeds (wheel2vel is exact on the kinematic range), then the model is
    # replayed from a state inferred at the first observable tick.
    vcomp = wset @ model.wheel2vel.T
    check("S11", "sent wheel speeds are kinematically consistent [rad/s]", wset,
          vcomp @ model.vel2wheel.T, 0.05, "rad/s")
    check("S11", "angular command passes through [rad/s]", vcomp[:, 2], vu[:, 2], 4e-3, "rad/s")
    if bp & sm.BYPASS["ENC_MODEL"]:
        check("S11", "bypassed: compensated xy == vel_u xy [m/s]", vcomp[:, :2], vu[:, :2], 3e-3, "m/s")
    else:
        replay = sm.run_encoder_model(vu[:, :2], vcomp[:, :2])
        # The inversion amplifies the 1 mm/s quantization of vel_u by its lead gain.
        lead = np.array([[sm._enc_coeffs(sm.ENC_MODEL_K[i], sm.ENC_MODEL_T[i] * abs(v[i]) + sm.ENC_T_MIN)[0]
                          for i in range(2)] for v in vu[:, :2]])
        check("S11", "encoder model replay xy [m/s]", vcomp[:, :2], replay, 3e-3 + 2.5e-3 * lead, "m/s")
        gain = np.abs(np.diff(vcomp[:, :2], axis=0)).std() / max(np.abs(np.diff(vu[:, :2], axis=0)).std(), 1e-9)
        print(f"   S11 tick-to-tick noise gain (compensated / vel_u): {gain:.1f}x")

    # S12/S13: wheel speed loop on the motor board (not exactly modeled: report).
    lim = sm.WHEEL_TOTAL_CURRENT_LIMIT_A
    results.append(("S13", "max |motor total current| [A]", float(np.abs(itot).max()), lim + 0.05, "A"))
    loop = itot - iff
    e = wset - wmeas
    m = np.abs(e) > 2.0  # outside the speed-loop anti-jitter band (1.57 rad/s)
    kp = float(np.sum(loop[m] * e[m]) / np.sum(e[m] ** 2)) if m.sum() > 20 else float("nan")
    print(f"   S12 wheel speed error rms {np.sqrt(np.mean(e ** 2)):.2f} rad/s, max {np.abs(e).max():.2f} rad/s")
    print(f"   S13 speed-loop current vs speed error fit (|err| > 2 rad/s, n={int(m.sum())}): "
          f"{kp:.3f} A/(rad/s) (expect ~0.30 if the loop is closed, ~0 if disabled)")

    print(f"\n{'stage':6s} {'check':58s} {'max resid':>10s} {'tol':>8s}  result")
    fails = skipped_n = 0
    for stage, desc, mx, tol, unit in results:
        tol_v = float(tol)
        if not np.isfinite(mx) and not np.isfinite(tol_v):
            # nothing to compare in this window (e.g. the encoder model replay warm-up)
            skipped_n += 1
            print(f"{stage:6s} {desc:58s} {'-':>10s} {'-':>8s}  n/a")
            continue
        ok = np.isfinite(mx) and mx <= tol_v
        fails += not ok
        print(f"{stage:6s} {desc:58s} {mx:10.4g} {tol_v:8.3g}  {'PASS' if ok else 'FAIL'}")
    n = len(results) - skipped_n
    print(f"\n{n - fails}/{n} checks pass" + (f" ({skipped_n} n/a)" if skipped_n else ""))

    if args.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        keys = list(series)
        fig, ax = plt.subplots(len(keys), 1, sharex=True, figsize=(12, 1.6 * len(keys)))
        for x, k in zip(np.atleast_1d(ax), keys):
            r = np.atleast_2d(series[k].T).T if series[k].ndim > 1 else series[k][:, None]
            x.plot(r, lw=0.7)
            x.set_ylabel(k, fontsize=6, rotation=0, ha="right")
        np.atleast_1d(ax)[-1].set_xlabel("sample (ms)")
        fig.suptitle("stage residuals (capture - Python mirror)")
        fig.tight_layout()
        fig.savefig(args.plot, dpi=100)
        print(f"wrote {args.plot}")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
