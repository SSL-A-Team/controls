//! Body motion controller: maneuvers, trajectory tracking, feed-forward output
//! stage and supervision, independent of the robot hardware.

pub mod active_brake;
pub mod output_stage;
pub mod params;
pub mod pid;
pub mod thermal;
