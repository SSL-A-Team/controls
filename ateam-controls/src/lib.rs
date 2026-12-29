#![cfg_attr(not(feature = "std"), no_std)]

// Log macros: defmt with the `defmt` feature, otherwise discarded.
#[allow(unused_macros)]
macro_rules! log_trace {
    ($($t:tt)*) => {{
        #[cfg(feature = "defmt")]
        defmt::trace!($($t)*);
    }};
}
#[allow(unused_macros)]
macro_rules! log_info {
    ($($t:tt)*) => {{
        #[cfg(feature = "defmt")]
        defmt::info!($($t)*);
    }};
}
macro_rules! log_warn {
    ($($t:tt)*) => {{
        #[cfg(feature = "defmt")]
        defmt::warn!($($t)*);
    }};
}
#[allow(unused_macros)]
macro_rules! log_error {
    ($($t:tt)*) => {{
        #[cfg(feature = "defmt")]
        defmt::error!($($t)*);
    }};
}

pub mod controller;
pub mod ctypes;
pub mod defaults;
pub mod maneuvers;
pub mod robot_model;
pub mod state_estimation;
pub mod trajectory;

pub type Vector1f = nalgebra::Vector1<f32>;
pub type Vector2f = nalgebra::Vector2<f32>;
pub type Vector3f = nalgebra::Vector3<f32>;
pub type Vector4f = nalgebra::Vector4<f32>;
pub type Vector5f = nalgebra::Vector5<f32>;
pub type Vector6f = nalgebra::Vector6<f32>;
pub type Vector7f = nalgebra::SVector<f32, 7>;
pub type Vector8f = nalgebra::SVector<f32, 8>;
pub type Matrix1f = nalgebra::Matrix1<f32>;
pub type Matrix2f = nalgebra::Matrix2<f32>;
pub type Matrix3f = nalgebra::Matrix3<f32>;
pub type Matrix4f = nalgebra::Matrix4<f32>;
pub type Matrix5f = nalgebra::Matrix5<f32>;
pub type Matrix6f = nalgebra::Matrix6<f32>;
pub type Matrix7f = nalgebra::SMatrix<f32, 7, 7>;
pub type Matrix8f = nalgebra::SMatrix<f32, 8, 8>;
pub type Matrix3x4f = nalgebra::Matrix3x4<f32>;
pub type Matrix4x3f = nalgebra::Matrix4x3<f32>;
pub type Matrix6x3f = nalgebra::Matrix6x3<f32>;
pub type Matrix8x6f = nalgebra::SMatrix<f32, 8, 6>;
pub type Rotation3f = nalgebra::Rotation3<f32>;

use core::f32::consts::{PI, TAU};
use libm::{cosf, roundf, sinf};

/// Rotation matrix around z axis by theta radians
pub fn z_rotation_mat(theta: f32) -> Matrix3f {
    let c = cosf(theta);
    let s = sinf(theta);
    Matrix3f::new(c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0)
}

/// Wrap an angle to the range [-pi, pi]
pub fn wrap_angle(angle: f32) -> f32 {
    if (-PI..=PI).contains(&angle) {
        return angle;
    }
    // Rounding in the subtraction can land one ulp past +/-pi.
    (angle - TAU * roundf(angle / TAU)).clamp(-PI, PI)
}

/// Square root. Uses the FPU's correctly rounded `vsqrt.f32` on ARM targets with
/// VFP (libm's `sqrtf` is a software routine there); identical results elsewhere.
#[inline]
pub fn sqrtf(x: f32) -> f32 {
    #[cfg(all(target_arch = "arm", target_feature = "vfp2"))]
    {
        let r: f32;
        // SAFETY: a single FPU instruction on registers only.
        unsafe {
            core::arch::asm!("vsqrt.f32 {0}, {1}", out(sreg) r, in(sreg) x,
                options(pure, nomem, nostack));
        }
        r
    }
    #[cfg(not(all(target_arch = "arm", target_feature = "vfp2")))]
    {
        libm::sqrtf(x)
    }
}

/// Error type for ateam-controls operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(i32)]
pub enum ControlsError {
    /// Input values had invalid signs or magnitudes
    InvalidInput = -1,
    /// A required matrix inversion failed (singular matrix)
    SingularMatrix = -2,
    /// Trajectory solver found no valid solution
    NoSolution = -3,
    /// Requested evaluation at an invalid time
    InvalidTime = -4,
    /// Target exceeds configured limits
    ExceedsLimits = -5,
}

impl ControlsError {
    pub fn as_str(&self) -> &'static str {
        match self {
            ControlsError::InvalidInput => "ControlsError::InvalidInput",
            ControlsError::SingularMatrix => "ControlsError::SingularMatrix",
            ControlsError::NoSolution => "ControlsError::NoSolution",
            ControlsError::InvalidTime => "ControlsError::InvalidTime",
            ControlsError::ExceedsLimits => "ControlsError::ExceedsLimits",
        }
    }
}

impl core::fmt::Display for ControlsError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            ControlsError::InvalidInput => write!(f, "Invalid input parameters"),
            ControlsError::SingularMatrix => write!(f, "Singular matrix inversion failed"),
            ControlsError::NoSolution => write!(f, "No solution found"),
            ControlsError::InvalidTime => write!(f, "Invalid time for trajectory evaluation"),
            ControlsError::ExceedsLimits => write!(f, "Value exceeds configured limits"),
        }
    }
}

#[cfg(feature = "std")]
impl std::error::Error for ControlsError {}

#[cfg(feature = "defmt")]
impl defmt::Format for ControlsError {
    fn format(&self, fmt: defmt::Formatter) {
        match self {
            ControlsError::InvalidInput => defmt::write!(fmt, "InvalidInput"),
            ControlsError::SingularMatrix => defmt::write!(fmt, "SingularMatrix"),
            ControlsError::NoSolution => defmt::write!(fmt, "NoSolution"),
            ControlsError::InvalidTime => defmt::write!(fmt, "InvalidTime"),
            ControlsError::ExceedsLimits => defmt::write!(fmt, "ExceedsLimits"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wrap_angle_matches_atan2_form() {
        // In-range angles pass through exactly.
        for a in [0.0f32, 1.0, -2.5, PI, -PI] {
            assert_eq!(wrap_angle(a), a);
        }
        // Out-of-range angles agree with atan2(sin, cos) and stay within [-pi, pi].
        let mut a = -60.0f32;
        while a <= 60.0 {
            let w = wrap_angle(a);
            let reference = libm::atan2f(sinf(a), cosf(a));
            assert!((-PI..=PI).contains(&w), "{a}: {w} out of range");
            assert!(
                wrap_angle(w - reference).abs() < 1e-5,
                "{a}: {w} vs {reference}"
            );
            a += 0.001;
        }
        assert!(wrap_angle(f32::NAN).is_nan());
    }
}
