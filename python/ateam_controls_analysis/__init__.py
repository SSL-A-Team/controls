"""A-Team controls analysis: models and measurement analysis with no ROS dependency.

  current_loop   wheel motor current loop gains, fixed point and loop model
  step_analysis  step, fall and hold metrics from bench current telemetry

ROS nodes and tools use these through software's ateam_controls package, which
installs this package; offline analysis uses it from this repo (`uv sync`).
"""
