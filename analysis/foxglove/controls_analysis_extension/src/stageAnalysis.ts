// Copyright 2026 A Team
//
// ExtendedTelemetry -> StageAnalysis: the controller stage signals the extended
// telemetry can show, for the controller stage test plan (controls test plan,
// CONTROLS_TEST_PLAN.md in the firmware repo). Stage numbers follow the plan:
//
//   S4   tracking error (reference - estimate) and the anti-jitter scales at the
//        default thresholds (10 mm, 0.01 rad)
//   S7   vel_u in the robot frame (telemetry reports it in the global frame)
//   S9   kinematic wheel speeds from vel_u; wheel FF current from accel_u
//   S11  compensated XY command recovered from the sent wheel speeds, and its
//        ratio to vel_u (steady state 1/K: x 1.0, y 1.053)
//   S12  speed error (setpoint - encoder)
//   S13  speed-loop share of the current (setpoint - FF), measured current,
//        motor voltage command vs the motor board's voltage cap model
//
// Stateless: one telemetry message in, one out. Constants mirror
// ateam-controls/src/defaults.rs, control-board controller_params.rs and
// motor-controller/bin/wheel-torque/motor_config.h.

import { MessageSchemaDescription } from "@foxglove/extension";

import { RobotClockAnchor, syncedHeaderStamp } from "./controlsAnalysis";

const NAN = Number.NaN;
const ALPHA = Math.PI / 6;
const BETA = Math.PI / 4;
const L = 0.0814;
const R = 0.03;
const MASS = 2.7;
const IZ = 0.008;
const KT = 0.0335;
const AJ_XY = 0.01;
const AJ_W = 0.01;
const R_LOOP = 0.864;
const KE = 0.0335;
const CAP_HEADROOM = 0.25;
const CAP_MARGIN_A = 0.5;
const CAP_KE_TOL = 0.1;

const WHEELS = ["front_left", "back_left", "back_right", "front_right"] as const;
const MOTOR_ATTR = ["front_left_motor", "back_left_motor", "back_right_motor", "front_right_motor"];

// Wheel matrix: columns = wheel drive direction (local) and lever arm.
const WM: number[][] = [
  [-Math.cos(ALPHA), -Math.cos(BETA), Math.cos(BETA), Math.cos(ALPHA)],
  [Math.sin(ALPHA), -Math.sin(BETA), -Math.sin(BETA), Math.sin(ALPHA)],
  [L, L, L, L],
];

function inv3(m: number[][]): number[][] {
  const [a, b, c] = m[0]!;
  const [d, e, f] = m[1]!;
  const [g, h, i] = m[2]!;
  const A = e * i - f * h;
  const B = -(d * i - f * g);
  const C = d * h - e * g;
  const det = a! * A + b! * B + c! * C;
  return [
    [A / det, -(b! * i! - c! * h!) / det, (b! * f! - c! * e!) / det],
    [B / det, (a! * i! - c! * g!) / det, -(a! * f! - c! * d!) / det],
    [C / det, -(a! * h! - b! * g!) / det, (a! * e! - b! * d!) / det],
  ];
}

// pinv(WM^T) = (WM WM^T)^-1 WM  (3x4): wheel speeds -> local velocity (times R).
const WWT = [0, 1, 2].map((r) => [0, 1, 2].map((c) => WM[r]!.reduce((s, v, k) => s + v * WM[c]![k]!, 0)));
const WWT_INV = inv3(WWT);
const PINV = [0, 1, 2].map((r) => [0, 1, 2, 3].map((k) => [0, 1, 2].reduce((s, j) => s + WWT_INV[r]![j]! * WM[j]![k]!, 0)));
const INERTIA = [MASS, MASS, IZ];

function vel2wheel(v: number[]): number[] {
  return [0, 1, 2, 3].map((k) => (WM[0]![k]! * v[0]! + WM[1]![k]! * v[1]! + WM[2]![k]! * v[2]!) / R);
}
function wheel2vel(w: number[]): number[] {
  return [0, 1, 2].map((r) => R * [0, 1, 2, 3].reduce((s, k) => s + PINV[r]![k]! * w[k]!, 0));
}
// accel2wheel = PINV^T * diag(inertia) * R  -> wheel torques; / KT -> currents
function accel2current(a: number[]): number[] {
  return [0, 1, 2, 3].map((k) => (R / KT) * [0, 1, 2].reduce((s, j) => s + PINV[j]![k]! * INERTIA[j]! * a[j]!, 0));
}

function at(a: any, i: number): number {
  return a != undefined && a.length > i ? Number(a[i]) : NAN;
}
function wrap(a: number): number {
  return a - 2 * Math.PI * Math.round(a / (2 * Math.PI));
}

export function voltageCap(iCmd: number, hallRads: number): number {
  const iAllow = Math.abs(iCmd) * (1 + CAP_HEADROOM) + CAP_MARGIN_A;
  const bemf = KE * Math.abs(hallRads);
  const against = Math.sign(hallRads) * Math.sign(iCmd) < 0;
  const cap = R_LOOP * iAllow + (against ? -bemf * (1 + CAP_KE_TOL) : bemf * (1 - CAP_KE_TOL));
  return Math.max(cap, 0);
}

const WHEEL_FIELDS = [
  "vel_kinematic", "vel_setpoint", "vel_encoder", "vel_hall", "speed_error",
  "current_ff", "current_setpoint", "current_loop", "current_measured",
  "voltage_cmd", "voltage_cap", "voltage_cap_margin", "torque_limited",
] as const;
const BODY_FIELDS = [
  "err_x_mm", "err_y_mm", "err_theta_mrad", "scale_xy", "scale_w",
  "vel_u_local_x", "vel_u_local_y", "vel_u_w",
  "accel_u_local_x", "accel_u_local_y", "accel_u_w",
  "vel_comp_x", "vel_comp_y", "vel_comp_w", "enc_gain_x", "enc_gain_y",
  "body_control_mode",
] as const;

export function stageAnalysisSchemaDescription(): MessageSchemaDescription {
  const wheel: MessageSchemaDescription = {};
  for (const f of WHEEL_FIELDS) {
    wheel[f] = "number";
  }
  const desc: MessageSchemaDescription = {
    header: { stamp: { sec: "number", nanosec: "number", nsec: "number" } },
  };
  for (const f of BODY_FIELDS) {
    desc[f] = "number";
  }
  for (const w of WHEELS) {
    desc[w] = wheel;
  }
  return desc;
}

export function buildStageAnalysis(
  msg: any,
  receiveTime: { sec: number; nsec: number },
  clock: RobotClockAnchor,
): Record<string, unknown> {
  const b = msg?.body_control_telemetry ?? {};
  const th = at(b.pos_est, 2);
  const c = Math.cos(th);
  const s = Math.sin(th);
  const errX = at(b.traj_pos, 0) - at(b.pos_est, 0);
  const errY = at(b.traj_pos, 1) - at(b.pos_est, 1);
  const errTh = wrap(at(b.traj_pos, 2) - th);
  const vgx = at(b.vel_u, 0);
  const vgy = at(b.vel_u, 1);
  const vu = [c * vgx + s * vgy, -s * vgx + c * vgy, at(b.vel_u, 2)];
  const au = [at(b.accel_u, 0), at(b.accel_u, 1), at(b.accel_u, 2)];
  const motors = MOTOR_ATTR.map((m) => msg?.[m] ?? {});
  const sp = motors.map((m) => Number(m?.velocity_telemetry?.vel_setpoint_rads ?? NAN));
  const vcomp = wheel2vel(sp);
  const wkin = vel2wheel(vu);
  const iff = accel2current(au);
  const out: Record<string, unknown> = {
    header: { stamp: syncedHeaderStamp(msg, receiveTime, clock) },
    err_x_mm: errX * 1e3,
    err_y_mm: errY * 1e3,
    err_theta_mrad: errTh * 1e3,
    scale_xy: Math.min(Math.hypot(errX, errY) / AJ_XY, 1),
    scale_w: Math.min(Math.abs(errTh) / AJ_W, 1),
    vel_u_local_x: vu[0],
    vel_u_local_y: vu[1],
    vel_u_w: vu[2],
    accel_u_local_x: au[0],
    accel_u_local_y: au[1],
    accel_u_w: au[2],
    vel_comp_x: vcomp[0],
    vel_comp_y: vcomp[1],
    vel_comp_w: vcomp[2],
    enc_gain_x: Math.abs(vu[0]!) > 0.05 ? vcomp[0]! / vu[0]! : NAN,
    enc_gain_y: Math.abs(vu[1]!) > 0.05 ? vcomp[1]! / vu[1]! : NAN,
    body_control_mode: Number(b.body_control_mode ?? NAN),
  };
  WHEELS.forEach((w, k) => {
    const m = motors[k];
    const ct = m?.current_telemetry ?? {};
    const enc = Number(m?.velocity_telemetry?.wheel_vel_rads ?? NAN);
    const hall = Number(ct.hall_vel_est_drads ?? NAN) / 10;
    const isp = Number(ct.current_setpoint_ma ?? NAN) / 1e3;
    const samples: number[] = Array.from(ct.current_samples_ma ?? [], Number);
    const imeas = samples.length > 0 ? samples.reduce((x, y) => x + y, 0) / samples.length / 1e3 : NAN;
    const vcmd = Number(ct.motor_voltage_cmd_mv ?? NAN) / 1e3;
    const cap = voltageCap(isp, hall);
    out[w] = {
      vel_kinematic: wkin[k],
      vel_setpoint: sp[k],
      vel_encoder: enc,
      vel_hall: hall,
      speed_error: sp[k]! - enc,
      current_ff: iff[k],
      current_setpoint: isp,
      current_loop: isp - iff[k]!,
      current_measured: imeas,
      voltage_cmd: vcmd,
      voltage_cap: cap,
      voltage_cap_margin: cap - Math.abs(vcmd),
      torque_limited: Number(m?.torque_limited ?? NAN),
    };
  });
  return out;
}
