"""Generate controls_stages.json: Foxglove layout for the controller stage tests
(binds to /analysis_stages from the controls analysis extension).

    python analysis/foxglove/gen_stage_layout.py
"""

import json
from pathlib import Path

T = "/analysis_stages"
WHEELS = ("front_left", "back_left", "back_right", "front_right")
COLORS = ["#1f77b4", "#ff7f0e", "#2ca02c", "#d62728", "#9467bd", "#8c564b"]


def plot(title, series):
    return {
        "title": title,
        "paths": [{"value": f"{T}.{p}", "enabled": True, "timestampMethod": "headerStamp",
                   "color": COLORS[i % len(COLORS)], "showLine": True, "label": label}
                  for i, (p, label) in enumerate(series)],
        "showXAxisLabels": True, "showYAxisLabels": True, "showLegend": True,
        "legendDisplay": "floating", "showPlotValuesInLegend": False, "isSynced": True,
        "xAxisVal": "timestamp", "sidebarDimension": 240,
    }


def split(direction, items):
    """Even split of a list of layout nodes."""
    if len(items) == 1:
        return items[0]
    return {"direction": direction, "first": items[0], "second": split(direction, items[1:]),
            "splitPercentage": 100.0 / len(items)}


configs = {}


def add(pid, title, series):
    configs[f"Plot!{pid}"] = plot(title, series)
    return f"Plot!{pid}"


body = [
    add("s4_err", "S4 tracking error (ref - est) [mm, mrad]",
        [("err_x_mm", "x"), ("err_y_mm", "y"), ("err_theta_mrad", "theta")]),
    add("s4_scale", "S4 anti-jitter scale (default thresholds)", [("scale_xy", "xy"), ("scale_w", "w")]),
    add("s7_vel", "S7 vel_u (robot frame) and S11 compensated command",
        [("vel_u_local_x", "vel_u x"), ("vel_u_local_y", "vel_u y"), ("vel_comp_x", "comp x"),
         ("vel_comp_y", "comp y")]),
    add("s7_w", "S7 vel_u w and S11 w passthrough [rad/s]", [("vel_u_w", "vel_u w"), ("vel_comp_w", "comp w")]),
    add("s11_gain", "S11 comp / vel_u (steady: x 1.0, y 1.053)", [("enc_gain_x", "x"), ("enc_gain_y", "y")]),
    add("s7_acc", "accel_u (robot frame, motor side)",
        [("accel_u_local_x", "x"), ("accel_u_local_y", "y"), ("accel_u_w", "w")]),
]
cols = [split("column", body)]
for w in WHEELS:
    cols.append(split("column", [
        add(f"{w}_vel", f"{w} S9/S11/S12 wheel speed [rad/s]",
            [(f"{w}.vel_kinematic", "kinematic"), (f"{w}.vel_setpoint", "setpoint"),
             (f"{w}.vel_encoder", "encoder"), (f"{w}.vel_hall", "hall")]),
        add(f"{w}_err", f"{w} S12 speed error [rad/s]", [(f"{w}.speed_error", "sp - enc")]),
        add(f"{w}_cur", f"{w} S9/S13 current [A]",
            [(f"{w}.current_ff", "FF (accel_u)"), (f"{w}.current_setpoint", "setpoint"),
             (f"{w}.current_loop", "speed loop"), (f"{w}.current_measured", "measured |I|")]),
        add(f"{w}_volt", f"{w} S13 voltage [V]",
            [(f"{w}.voltage_cmd", "command"), (f"{w}.voltage_cap", "cap model"),
             (f"{w}.voltage_cap_margin", "margin")]),
    ]))

layout = {"configById": configs, "globalVariables": {"robot": 0, "team": "blue"}, "userNodes": {},
          "playbackConfig": {"speed": 1.0}, "layout": split("row", cols)}
out = Path(__file__).with_name("controls_stages.json")
out.write_text(json.dumps(layout, indent=2) + "\n")
print(f"wrote {out} ({len(configs)} plots)")
