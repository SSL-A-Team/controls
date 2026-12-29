//! Robot body controller: the control context (state estimation, trajectory tracking),
//! the output stages to wheel setpoints, and the wheel-level active brake.

// Sensor inputs and commands are passed as plain values.
#![allow(clippy::too_many_arguments)]

pub mod active_brake;
pub mod body_controller;
pub mod context;
pub mod encoder_model;
pub mod params;
