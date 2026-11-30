"""Python mirror of the body controller stages (control-board/src/motion), used by the
offline stage checkers (hf_stage_check.py, telem_stage_check.py).

Stage numbers follow the controls test plan (analysis/test_plan/README.md):
S4 error + anti-jitter scale, S5 feedback, S6 tracking output, S7 rotation
compensation, S8 feed-forward, S9 kinematics, S10 slope limit, S11 encoder model.

Keep the constants in sync with ateam-controls/src/defaults.rs and
control-board/src/motion/params/controller_params.rs.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

DT = 1e-3

# controller_params.rs
REF_PEAK_A, PEAK_A = 9.5, 7.0
WHEEL_FF_CURRENT_LIMIT_A = 9.0 / REF_PEAK_A * PEAK_A
SLOPE_LIMIT_A_PER_TICK = 500.0 * PEAK_A / REF_PEAK_A * DT
WHEEL_TOTAL_CURRENT_LIMIT_A = 0.95 * PEAK_A
ENC_MODEL_K = (1.0, 0.95)
ENC_MODEL_T = (0.05, 0.095)
ENC_T_MIN = 1e-3
ENC_INVERSION_STEPS = 10
POS_FB_XY = (8.0, 2.0, 0.01)  # K, MAX, ANTI_JITTER
POS_FB_W = (8.0, 8.0, 0.01, 2.0)  # K, MAX, ANTI_JITTER, VEL_K
BODY_VEL_CLAMP = (10.0, 5.0 * 2 * np.pi)
FRICTION_XY_MIN_SPEED = 0.01
FRICTION_W_MIN_SPEED = 1e-3

# Stage bypass mask bits (control_context.rs stage_bypass, `stage-test` firmware,
# radio parameter id 10).
BYPASS = {"ENC_MODEL": 1, "ACCEL_FF": 2, "FRICTION_FF": 4, "ROT_COMP": 8,
          "XY_FB": 16, "W_FB": 32, "ANTI_JITTER": 64, "SLOPE_LIMIT": 128}


@dataclass
class Phys:
    """RobotPhysicalParams defaults (ateam-controls/src/defaults.rs)."""
    alpha: float = np.pi / 6
    beta: float = np.pi / 4
    l: float = 0.0814
    r: float = 0.030
    mass: float = 2.7
    iz: float = 0.008
    kt: float = 0.0335
    coulomb_xy: float = 2.65 * 2.7 / 2.78
    viscous_xy: float = 0.0
    coulomb_w: float = 0.097 * (2.7 / 2.78) * (0.0814 / 0.079)
    viscous_w: float = 0.0
    eff_xy: float = 0.72
    eff_w: float = 0.72


@dataclass
class Model:
    p: Phys = field(default_factory=Phys)

    def __post_init__(self):
        p = self.p
        ca, sa, cb, sb = np.cos(p.alpha), np.sin(p.alpha), np.cos(p.beta), np.sin(p.beta)
        # Columns: wheel drive direction (local) and lever arm, order FL, BL, BR, FR.
        self.wheel_mat = np.array([[-ca, -cb, cb, ca], [sa, -sb, -sb, sa], [p.l] * 4])
        lin_w2v = np.linalg.pinv(self.wheel_mat.T)
        inertia = np.diag([p.mass, p.mass, p.iz])
        self.inertia_inv = np.linalg.inv(inertia)
        self.vel2wheel = self.wheel_mat.T / p.r
        self.wheel2vel = lin_w2v * p.r
        self.accel2wheel = lin_w2v.T @ inertia * p.r
        self.wheel2accel = self.inertia_inv @ self.wheel_mat / p.r
        dirs = self.wheel_mat[:2]
        self._roller_ref = self._roller(dirs, np.array([0.0, 1.0]))

    @staticmethod
    def _roller(dirs, d):
        return np.abs(d[0] * dirs[1] - d[1] * dirs[0]).sum()

    def friction_force(self, v: np.ndarray) -> np.ndarray:
        """friction_comp_force for (N, 3) local velocities."""
        p = self.p
        out = np.zeros_like(v)
        speed = np.hypot(v[:, 0], v[:, 1])
        for i in np.flatnonzero(speed > FRICTION_XY_MIN_SPEED):
            d = v[i, :2] / speed[i]
            k = self._roller(self.wheel_mat[:2], d) / self._roller_ref
            out[i, 0] = d[0] * k * (p.coulomb_xy + p.viscous_xy * abs(v[i, 0]))
            out[i, 1] = d[1] * k * (p.coulomb_xy + p.viscous_xy * abs(v[i, 1]))
        w = v[:, 2]
        m = np.abs(w) > FRICTION_W_MIN_SPEED
        out[m, 2] = np.sign(w[m]) * (p.coulomb_w + p.viscous_w * np.abs(w[m]))
        return out

    def eff(self) -> np.ndarray:
        return np.array([self.p.eff_xy, self.p.eff_xy, self.p.eff_w])

    def ff_accel_part(self, accel_u):
        return accel_u / self.eff()

    def ff_friction_part(self, vel_u):
        return (self.friction_force(vel_u) @ self.inertia_inv.T) / self.eff()

    def wheel_current(self, ff_accel):
        return ff_accel @ self.accel2wheel.T / self.p.kt


def rot(theta):
    """(N,) angles -> (N, 2, 2) counter-clockwise rotations."""
    c, s = np.cos(theta), np.sin(theta)
    return np.stack([np.stack([c, -s], -1), np.stack([s, c], -1)], -2)


def rot_apply(theta, xy):
    return np.einsum("nij,nj->ni", rot(np.asarray(theta, float)), xy)


def wrap(a):
    return np.remainder(a + np.pi, 2 * np.pi) - np.pi


def anti_jitter(err_abs, thresh):
    return np.ones_like(err_abs) if thresh <= 0 else np.clip(err_abs / thresh, 0.0, 1.0)


def tracking(ref_pos, ref_vel, ref_acc, est_xy, est_th, est_w, fb_xy=POS_FB_XY, fb_w=POS_FB_W, bypass=0):
    """calc_tracking_setpoints for arrays: returns dict of S4-S6 outputs (robot frame)."""
    k_xy, max_xy, aj_xy = fb_xy
    k_w, max_w, aj_w, kv_w = fb_w
    if bypass & BYPASS["XY_FB"]:
        k_xy = 0.0
    if bypass & BYPASS["W_FB"]:
        k_w = kv_w = 0.0
    if bypass & BYPASS["ANTI_JITTER"]:
        aj_xy = aj_w = 0.0
    th_ref = ref_pos[:, 2]
    err_th_rot = th_ref - est_th
    v_xy = rot_apply(err_th_rot, rot_apply(-th_ref, ref_vel[:, :2]))
    a_xy = rot_apply(err_th_rot, rot_apply(-th_ref, ref_acc[:, :2]))
    err = ref_pos[:, :2] - est_xy
    ctrl = err * k_xy
    n = np.linalg.norm(ctrl, axis=1)
    big = n > max_xy
    ctrl[big] *= (max_xy / n[big])[:, None]
    s_xy = anti_jitter(np.hypot(err[:, 0], err[:, 1]), aj_xy)
    p_xy = rot_apply(-est_th, ctrl * s_xy[:, None])
    e_w = wrap(th_ref - est_th)
    p_w_raw = np.clip(e_w * k_w, -max_w, max_w)
    s_w = anti_jitter(np.abs(e_w), aj_w)
    rate = (ref_vel[:, 2] - est_w) * kv_w * s_w
    vel = np.column_stack([v_xy + p_xy, ref_vel[:, 2] + p_w_raw * s_w + rate])
    acc = np.column_stack([a_xy * s_xy[:, None], ref_acc[:, 2] * s_w])
    return dict(scale_xy=s_xy, scale_w=s_w, p_xy=p_xy, p_w=p_w_raw * s_w, rate_fb=rate,
                vel_track=vel, acc_track=acc)


def rot_comp(v, est_w, bypass=0):
    """S7 rotation compensation + body velocity clamp (stop-state limit not modeled)."""
    out = v.copy()
    if not bypass & BYPASS["ROT_COMP"]:
        out[:, :2] = rot_apply(-est_w * DT * 0.5, v[:, :2])
    return out


def clamp_vel(v):
    out = v.copy()
    out[:, :2] = np.clip(out[:, :2], -BODY_VEL_CLAMP[0], BODY_VEL_CLAMP[0])
    out[:, 2] = np.clip(out[:, 2], -BODY_VEL_CLAMP[1], BODY_VEL_CLAMP[1])
    return out


def slope_limit(target, out0, max_step=SLOPE_LIMIT_A_PER_TICK):
    """S10: per-wheel rate limit, (N, 4) target currents, starting from out0."""
    out = np.empty_like(target)
    prev = np.asarray(out0, float).copy()
    for k in range(len(target)):
        prev = prev + np.clip(target[k] - prev, -max_step, max_step)
        out[k] = prev
    return out


def _enc_coeffs(k, t_eff):
    """invert() is linear in (desired, state): opt = cd * desired + cs * state."""
    a = k * DT / t_eff
    b = 1.0 - DT / t_eff
    cd, cs = 1.0, 0.0
    for _ in range(ENC_INVERSION_STEPS):
        cd, cs = cd * (1.0 - a) + 1.0, cs * (1.0 - a) - b
    return cd, cs


class EncoderModel:
    """encoder_model.rs, per local axis x, y."""

    def __init__(self, k=ENC_MODEL_K, t=ENC_MODEL_T, state=(0.0, 0.0)):
        self.k, self.t, self.state = k, t, np.array(state, float)

    def invert(self, desired):
        out = np.empty(2)
        for i in range(2):
            t_eff = self.t[i] * abs(desired[i]) + ENC_T_MIN
            cd, cs = _enc_coeffs(self.k[i], t_eff)
            out[i] = cd * desired[i] + cs * self.state[i]
        return out

    def step(self, u):
        for i in range(2):
            t_eff = self.t[i] * abs(u[i]) + ENC_T_MIN
            self.state[i] += (self.k[i] / t_eff * u[i] - self.state[i] / t_eff) * DT

    def infer_state(self, desired, opt):
        """Model state that makes invert(desired) == opt (nan if unobservable)."""
        s = np.full(2, np.nan)
        for i in range(2):
            t_eff = self.t[i] * abs(desired[i]) + ENC_T_MIN
            cd, cs = _enc_coeffs(self.k[i], t_eff)
            if abs(cs) > 0.05:
                s[i] = (opt[i] - cd * desired[i]) / cs
        return s


def run_encoder_model(desired_xy, opt_xy, warmup=50):
    """Replay S11 over a capture: initialize the model state from the first
    observable tick, then step it with the replayed output. Returns the replayed
    compensated command (nan before initialization)."""
    em = EncoderModel()
    out = np.full_like(desired_xy, np.nan)
    started = False
    for k in range(len(desired_xy)):
        if not started:
            s = em.infer_state(desired_xy[k], opt_xy[k])
            if np.all(np.isfinite(s)):
                em.state = s
                started = True
            else:
                continue
        out[k] = em.invert(desired_xy[k])
        em.step(out[k])
    if warmup:
        first = np.flatnonzero(np.isfinite(out[:, 0]))
        if len(first):
            out[first[0]:first[0] + warmup] = np.nan
    return out
