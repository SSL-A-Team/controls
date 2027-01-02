#ifndef ATEAM_CONTROLS_C__ATEAM_CONTROLS_H__
#define ATEAM_CONTROLS_C__ATEAM_CONTROLS_H__

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// Error codes
// ============================================================================

#define ATEAM_CONTROLS_OK              0
#define ATEAM_CONTROLS_INVALID_INPUT  -1
#define ATEAM_CONTROLS_SINGULAR       -2
#define ATEAM_CONTROLS_NO_SOLUTION    -3
#define ATEAM_CONTROLS_INVALID_TIME   -4
#define ATEAM_CONTROLS_EXCEEDS_LIMIT  -5

// ============================================================================
// Types
// ============================================================================

typedef struct Vector2C {
    float x;
    float y;
} Vector2C_t;

typedef struct Vector3C {
    float x;
    float y;
    float z;
} Vector3C_t;

typedef struct Vector4C {
    float x;
    float y;
    float z;
    float w;
} Vector4C_t;

typedef struct Vector6C {
    float data[6];
} Vector6C_t;

typedef struct Vector8C {
    float data[8];
} Vector8C_t;

typedef struct Matrix3C {
    float data[9];
} Matrix3C_t;

typedef struct Matrix3x4C {
    float data[12];
} Matrix3x4C_t;

typedef struct Matrix4x3C {
    float data[12];
} Matrix4x3C_t;

typedef struct RobotPhysicalParams {
    float alpha_rad;
    float beta_rad;
    float l_m;
    float r_m;
    float mass_kg;
    float iz_kgm2;
    float motor_torque_constant_nmpa;
    float coulomb_xy_n;
    float viscous_xy_nspm;
    float coulomb_w_nm;
    float viscous_w_nmsprad;
    float efficiency_xy;
    float efficiency_w;
} RobotPhysicalParams_t;

// Opaque handle to the full RobotModel (physical matrices, kinematic transforms, etc.)
typedef struct RobotModel RobotModel_t;

typedef struct TrajectoryParams {
    float max_vel_linear;
    float max_vel_angular;
    float max_accel_linear;
    float max_accel_angular;
    // Max error (rad) of the X/Y acceleration split angle found by the time-sync bisection
    float xy_sync_angle_precision;
} TrajectoryParams_t;

typedef struct BangBangTraj1D {
    float sdd1;
    float sdd2;
    float sdd3;
    float t1;
    float t2;
    float t3;
    float t4;
    // Exact intended velocity at and after t4; used when coasting past the end so
    // a float-error velocity residual does not integrate into position drift.
    float sd_final;
} BangBangTraj1D_t;

typedef struct BangBangTraj3D {
    BangBangTraj1D_t x;
    BangBangTraj1D_t y;
    BangBangTraj1D_t z;
    Vector6C_t state;
} BangBangTraj3D_t;

// ============================================================================
// Default parameter constructors
// ============================================================================

RobotPhysicalParams_t ateam_controls_default_phys_params(void);
TrajectoryParams_t ateam_controls_default_traj_params(void);

// ============================================================================
// RobotModel
// ============================================================================

int32_t ateam_controls_robot_model_new(
    RobotPhysicalParams_t phys_params,
    RobotModel_t** out);
void ateam_controls_robot_model_free(RobotModel_t* model);

int32_t ateam_controls_robot_model_update_params(
    RobotModel_t* model,
    RobotPhysicalParams_t phys_params);

// Wheel order is FL, BL, BR, FR (rad/s for velocities, N*m for torques).
// local = robot frame, global = field frame rotated by robot heading theta.
Vector3C_t ateam_controls_robot_model_wheel_to_local_vel(
    const RobotModel_t* model, Vector4C_t encoder);
Vector3C_t ateam_controls_robot_model_wheel_to_global_vel(
    const RobotModel_t* model, Vector4C_t encoder, float theta);
Vector3C_t ateam_controls_robot_model_wheel_to_local_accel(
    const RobotModel_t* model, Vector4C_t torque);
Vector3C_t ateam_controls_robot_model_wheel_to_global_accel(
    const RobotModel_t* model, Vector4C_t torque, float theta);
Matrix3x4C_t ateam_controls_robot_model_transform_wheel2vel_local(
    const RobotModel_t* model);
Matrix3x4C_t ateam_controls_robot_model_transform_wheel2vel_global(
    const RobotModel_t* model, float theta);
Matrix4x3C_t ateam_controls_robot_model_transform_vel2wheel_local(
    const RobotModel_t* model);
Matrix4x3C_t ateam_controls_robot_model_transform_vel2wheel_global(
    const RobotModel_t* model, float theta);
Matrix3x4C_t ateam_controls_robot_model_transform_wheel2accel_local(
    const RobotModel_t* model);
Matrix3x4C_t ateam_controls_robot_model_transform_wheel2accel_global(
    const RobotModel_t* model, float theta);
Matrix4x3C_t ateam_controls_robot_model_transform_accel2wheel_local(
    const RobotModel_t* model);
Matrix4x3C_t ateam_controls_robot_model_transform_accel2wheel_global(
    const RobotModel_t* model, float theta);

Vector4C_t ateam_controls_robot_model_torques_to_currents(
    const RobotModel_t* model, Vector4C_t torques);

// ============================================================================
// BangBang Trajectory
// ============================================================================

int32_t ateam_controls_traj_from_target_pos(
    Vector6C_t init_state,
    Vector3C_t target_pos,
    TrajectoryParams_t params,
    BangBangTraj3D_t* out);
int32_t ateam_controls_traj_from_target_vel(
    Vector6C_t init_state,
    Vector3C_t target_vel,
    TrajectoryParams_t params,
    BangBangTraj3D_t* out);

void ateam_controls_traj_1d_time_shift(BangBangTraj1D_t* traj, float dt);
void ateam_controls_traj_3d_time_shift(BangBangTraj3D_t* traj, float dt);
float ateam_controls_traj_end_time(BangBangTraj3D_t traj);

int32_t ateam_controls_traj_state_at(
    BangBangTraj3D_t traj,
    float t,
    Vector6C_t* out);
int32_t ateam_controls_traj_accel_at(BangBangTraj3D_t traj, float t, Vector3C_t* out);

void ateam_controls_traj_tick(BangBangTraj3D_t* traj, float dt);
void ateam_controls_traj_sample(BangBangTraj3D_t traj, Vector6C_t* state_out, Vector3C_t* accel_out);

// ============================================================================
// Pivot Trajectory
// ============================================================================

typedef enum PivotDirection {
    // Velocity is acute with the heading (robot drives forward).
    PIVOT_DIRECTION_FORWARD = 0,
    // Velocity is obtuse with the heading (robot drives backward).
    PIVOT_DIRECTION_BACKWARD = 1,
} PivotDirection_t;

typedef struct PivotParams {
    float max_vel_angular;
    float max_accel_angular;
    float orbit_radius;
    // Angle (rad) between the orbit tangent vector and the heading, measured
    // toward the orbit center; absolute-valued on use.
    float inset_angle;
    // Whether the robot drives forward or backward around the orbit.
    PivotDirection_t direction;
} PivotParams_t;

typedef struct PivotTrajectory {
    BangBangTraj1D_t orbit;
    float center_x;
    float center_y;
    float orbit_radius;
    float orbit_start;
    float orbit_start_dot;
    float orbit_target;
    float heading_offset;
    Vector6C_t state;
} PivotTrajectory_t;

PivotParams_t ateam_controls_default_pivot_params(void);

// Construct a pivot that drives the robot to a target heading. The least-distance
// of the two candidate orbit circles is chosen (180 deg ties go to CCW).
int32_t ateam_controls_pivot_traj_from_target_heading(
    Vector6C_t init_state,
    float target_heading,
    PivotParams_t params,
    PivotTrajectory_t* out);

// Construct a pivot that leaves the robot facing (target_x, target_y) after the
// orbit, accounting for the translation during the pivot. Returns
// ATEAM_CONTROLS_INVALID_INPUT if the point lies inside either candidate orbit.
int32_t ateam_controls_pivot_traj_from_target_point(
    Vector6C_t init_state,
    float target_x,
    float target_y,
    PivotParams_t params,
    PivotTrajectory_t* out);

void ateam_controls_pivot_traj_time_shift(PivotTrajectory_t* traj, float dt);
float ateam_controls_pivot_traj_end_time(PivotTrajectory_t traj);

int32_t ateam_controls_pivot_traj_state_at(
    PivotTrajectory_t traj,
    float t,
    Vector6C_t* out);

int32_t ateam_controls_pivot_traj_accel_at(
    PivotTrajectory_t traj,
    float t,
    Vector3C_t* out);

void ateam_controls_pivot_traj_tick(PivotTrajectory_t* traj, float dt);
void ateam_controls_pivot_traj_sample(PivotTrajectory_t traj, Vector6C_t* state_out, Vector3C_t* accel_out);

// ============================================================================
// Linear (line-following) Trajectory
// ============================================================================

typedef enum LinearHeadingMode {
    // Heading follows a fixed bang-bang to a constant target heading (from_line).
    LINEAR_HEADING_MODE_FIXED = 0,
    // Heading continuously faces a fixed global point via a bounded-rate angular
    // servo that acquires then tracks the line-of-sight lag-free (from_point).
    LINEAR_HEADING_MODE_FACE_POINT = 1,
} LinearHeadingMode_t;

typedef struct LinearParams {
    float max_vel_colinear;
    float max_vel_perp;
    float max_vel_angular;
    float max_accel_perp;
    float max_accel_colinear;
    float max_accel_angular;
    // Perpendicular distance from the line (m) below which the robot begins
    // accelerating along the line toward the target colinear velocity.
    float colinear_start_thresh_linear;
} LinearParams_t;

typedef struct LinearTrajectory {
    BangBangTraj1D_t traj_perp;
    BangBangTraj1D_t traj_colinear;
    BangBangTraj1D_t traj_colinear_accel;
    BangBangTraj1D_t traj_theta;
    float colinear_accel_start_time;
    LinearHeadingMode_t heading_mode;
    Vector2C_t target_point;
    float heading_max_vel;
    float heading_max_accel;
    float heading_end_time;
    Vector2C_t start_point;
    Vector2C_t line_dir;
    Vector6C_t state;
} LinearTrajectory_t;

LinearParams_t ateam_controls_default_linear_params(void);

// Construct a trajectory that drives the robot onto the line (start_point plus
// unit line_dir), holds target_theta, and accelerates along the line to line_vel
// once within the perpendicular threshold. Returns ATEAM_CONTROLS_INVALID_INPUT
// for non-positive limits or a degenerate line direction.
int32_t ateam_controls_linear_traj_from_line(
    Vector6C_t init_state,
    float target_theta,
    Vector2C_t start_point,
    Vector2C_t line_dir,
    float line_vel,
    LinearParams_t params,
    LinearTrajectory_t* out);

// Like from_line, but the robot continuously faces the global point
// (target_x, target_y): a bounded-rate angular servo acquires the line-of-sight
// then tracks it lag-free as the robot moves. Returns
// ATEAM_CONTROLS_INVALID_INPUT for bad limits/direction or if the robot starts
// exactly on the point.
int32_t ateam_controls_linear_traj_from_point(
    Vector6C_t init_state,
    float target_x,
    float target_y,
    Vector2C_t start_point,
    Vector2C_t line_dir,
    float line_vel,
    LinearParams_t params,
    LinearTrajectory_t* out);

void ateam_controls_linear_traj_time_shift(LinearTrajectory_t* traj, float dt);
float ateam_controls_linear_traj_end_time(LinearTrajectory_t traj);

int32_t ateam_controls_linear_traj_state_at(
    LinearTrajectory_t traj,
    float t,
    Vector6C_t* out);

int32_t ateam_controls_linear_traj_accel_at(
    LinearTrajectory_t traj,
    float t,
    Vector3C_t* out);

void ateam_controls_linear_traj_tick(LinearTrajectory_t* traj, float dt);
void ateam_controls_linear_traj_sample(LinearTrajectory_t traj, Vector6C_t* state_out, Vector3C_t* accel_out);

// ============================================================================
// Velocity ramp trajectory
// ============================================================================

typedef enum VelocityFrame {
    VELOCITY_FRAME_GLOBAL = 0,
    // Robot frame at the heading given with ateam_controls_velocity_ramp_set_body_heading.
    VELOCITY_FRAME_LOCAL = 1,
} VelocityFrame_t;

typedef struct VelocityRamp {
    VelocityFrame_t frame;
    // Global position.
    Vector3C_t pos;
    // Current and target velocity in `frame`.
    Vector3C_t vel;
    Vector3C_t target;
    float max_accel_linear;
    float max_accel_angular;
    float body_heading;
    float dt;
} VelocityRamp_t;

// Ramps from init_state's velocity to `target` (in `frame`), one step of `dt` seconds
// per tick.
VelocityRamp_t ateam_controls_velocity_ramp_new(
    Vector6C_t init_state,
    float body_heading,
    VelocityFrame_t frame,
    Vector3C_t target,
    float max_accel_linear,
    float max_accel_angular,
    float dt);
void ateam_controls_velocity_ramp_set_body_heading(VelocityRamp_t* traj, float theta);
void ateam_controls_velocity_ramp_tick(VelocityRamp_t* traj, float dt);
void ateam_controls_velocity_ramp_sample(VelocityRamp_t traj, Vector6C_t* state_out, Vector3C_t* accel_out);

// ============================================================================
// Acceleration trajectory
// ============================================================================

typedef enum AccelFrame {
    ACCEL_FRAME_GLOBAL = 0,
    // Robot frame at the trajectory's own heading.
    ACCEL_FRAME_LOCAL = 1,
    // Robot frame at the heading given with ateam_controls_accel_traj_set_body_heading
    // (the trajectory's own heading until set).
    ACCEL_FRAME_BODY = 2,
} AccelFrame_t;

typedef struct AccelTrajectory {
    Vector6C_t state;
    Vector3C_t accel;
    AccelFrame_t frame;
    float body_heading;
    bool body_heading_set;
} AccelTrajectory_t;

// Integrates a constant acceleration (in `frame`) from init_state.
AccelTrajectory_t ateam_controls_accel_traj_new(
    Vector6C_t init_state,
    Vector3C_t accel,
    AccelFrame_t frame);
void ateam_controls_accel_traj_set_body_heading(AccelTrajectory_t* traj, float theta);
void ateam_controls_accel_traj_tick(AccelTrajectory_t* traj, float dt);
void ateam_controls_accel_traj_sample(AccelTrajectory_t traj, Vector6C_t* state_out, Vector3C_t* accel_out);

// ============================================================================
// Body controller
//
// Units are m, rad, s and A. Poses are [x, y, theta], velocities [x, y, w]; wheel order
// is FL, BL, BR, FR.
// ============================================================================

// Opaque handle to the state estimator, controller state and active maneuver.
typedef struct BodyController BodyController_t;

typedef struct VisionSample {
    // Global pose.
    Vector3C_t pose;
    // Capture time on the vision host's clock, which must be ahead of the robot clock (e.g.
    // Unix epoch time against time since boot). Samples are rejected otherwise.
    uint64_t t_capture_host_us;
} VisionSample_t;

// Robot frame.
typedef struct ImuSample {
    Vector2C_t accel;
    float gyro_w;
} ImuSample_t;

typedef enum MotorMode {
    MOTOR_MODE_OFF = 0,
    // Wheel velocity loop only.
    MOTOR_MODE_VELOCITY = 1,
    // Current only.
    MOTOR_MODE_CURRENT = 2,
    // Wheel velocity loop plus feed-forward current.
    MOTOR_MODE_VELOCITY_CURRENT = 3,
} MotorMode_t;

typedef struct WheelSetpoints {
    MotorMode_t mode;
    Vector4C_t vel;
    Vector4C_t current;
} WheelSetpoints_t;

typedef struct StateEstimate {
    // Global pose and velocity.
    Vector6C_t state;
    Vector3C_t vel_local;
    // [accel_x, accel_y, gyro_w], accelerometer bias removed.
    Vector3C_t imu_input;
    // EKF state at its delay horizon: global pose, robot-frame velocity.
    Vector6C_t buffered;
    // Measured wheel velocities.
    Vector4C_t wheel_vel;
    bool vision_active;
} StateEstimate_t;

// Robot-frame body outputs of the last tick; zero for maneuvers that drive the wheels
// directly (off, brake).
typedef struct ControlOutput {
    Vector3C_t body_vel;
    Vector3C_t body_accel;
    // Body acceleration produced by the slope-limited wheel torques.
    Vector3C_t accel_u_local;
    bool vel_clamped;
    bool ff_clamped;
    WheelSetpoints_t setpoints;
} ControlOutput_t;

typedef enum ManeuverState {
    MANEUVER_STATE_OFF = 0,
    // Braking while requested.
    MANEUVER_STATE_HOLD_BRAKE = 1,
    // Braking until the wheels are at rest, then off.
    MANEUVER_STATE_BRAKE_TO_REST = 2,
    MANEUVER_STATE_COMMANDED = 3,
} ManeuverState_t;

typedef enum HeadingTargetKind {
    HEADING_TARGET_HEADING = 0,
    HEADING_TARGET_FACE_POINT = 1,
} HeadingTargetKind_t;

typedef struct HeadingTarget {
    HeadingTargetKind_t kind;
    // Used by HEADING_TARGET_HEADING.
    float heading;
    // Global point, used by HEADING_TARGET_FACE_POINT.
    Vector2C_t point;
} HeadingTarget_t;

// Move to a global pose.
typedef struct PositionCommand {
    Vector3C_t target;
    TrajectoryParams_t limits;
} PositionCommand_t;

// Ramp to a velocity.
typedef struct VelocityCommand {
    VelocityFrame_t frame;
    Vector3C_t velocity;
    float max_accel_linear;
    float max_accel_angular;
} VelocityCommand_t;

// Integrate an acceleration, tracked closed loop or driven open loop.
typedef struct AccelerationCommand {
    AccelFrame_t frame;
    bool closed_loop;
    Vector3C_t accel;
} AccelerationCommand_t;

// Move along the line through `start` in direction `dir`.
typedef struct LineCommand {
    Vector2C_t start;
    Vector2C_t dir;
    float line_velocity;
    HeadingTarget_t heading;
    LinearParams_t limits;
} LineCommand_t;

// Pivot around a point in front of the robot.
typedef struct PivotCommand {
    HeadingTarget_t heading;
    PivotParams_t params;
} PivotCommand_t;

typedef enum ControlRequestKind {
    // Motors off; overrides a brake in progress.
    CONTROL_REQUEST_OFF = 0,
    // Brake while requested.
    CONTROL_REQUEST_BRAKE = 1,
    // Run the matching `command` member. Position and line need active vision.
    CONTROL_REQUEST_POSITION = 2,
    CONTROL_REQUEST_VELOCITY = 3,
    CONTROL_REQUEST_ACCELERATION = 4,
    CONTROL_REQUEST_LINE = 5,
    CONTROL_REQUEST_PIVOT = 6,
} ControlRequestKind_t;

typedef struct ControlRequest {
    ControlRequestKind_t kind;
    union {
        PositionCommand_t position;
        VelocityCommand_t velocity;
        AccelerationCommand_t acceleration;
        LineCommand_t line;
        PivotCommand_t pivot;
    } command;
} ControlRequest_t;

typedef struct ControlCommand {
    ControlRequest_t request;
    // Reset the controller every tick until the next command, even after a timeout.
    bool reset;
    // Apply the SSL stop state linear speed limit.
    bool stop_state;
    // Close the wheel velocity loop. Without it the wheels are driven by current only.
    bool wheel_vel_enabled;
} ControlCommand_t;

// Control period in seconds; tick the controller at this rate.
float ateam_controls_control_dt(void);

BodyController_t* ateam_controls_body_controller_new(void);
void ateam_controls_body_controller_free(BodyController_t* controller);

// Reset the estimator, trajectory, outputs and maneuver. Parameters and the last command
// are kept.
void ateam_controls_body_controller_reset(BodyController_t* controller);

// Store a command that arrived this tick. It stays in effect until the next one, or until
// it times out (CONTROL_PARAM_COMMAND_TIMEOUT) and the robot brakes to rest, then turns its
// motors off. An invalid command returns ATEAM_CONTROLS_INVALID_INPUT and clears the last
// one, which also brakes to rest.
int32_t ateam_controls_body_controller_receive(
    BodyController_t* controller,
    const ControlCommand_t* command);

// Run one control tick. `external_stop` turns the motors off regardless of the command.
// `t_us` is the robot clock; `vision` is NULL without a new measurement. `out` is always
// written: on an error (nonzero return) the robot brakes to rest and `out` holds the
// braking setpoints.
int32_t ateam_controls_body_controller_tick(
    BodyController_t* controller,
    bool external_stop,
    uint64_t t_us,
    const VisionSample_t* vision,
    Vector4C_t wheel_vel,
    ImuSample_t imu,
    WheelSetpoints_t* out);

ManeuverState_t ateam_controls_body_controller_maneuver_state(const BodyController_t* controller);
StateEstimate_t ateam_controls_body_controller_estimate(const BodyController_t* controller);
ControlOutput_t ateam_controls_body_controller_output(const BodyController_t* controller);

// Controller parameters and their values.
typedef enum ControlParam {
    // [alpha (rad), beta (rad), wheel distance (m), wheel radius (m)]
    CONTROL_PARAM_PHYS_WHEEL = 0,
    // [mass (kg), moment of inertia about z (kg m^2)]
    CONTROL_PARAM_PHYS_INERTIA = 1,
    // [N m / A]
    CONTROL_PARAM_PHYS_MOTOR_TORQUE_CONSTANT = 2,
    // [Coulomb xy (N), Coulomb w (N m), viscous xy (N s/m), viscous w (N m s/rad)]
    CONTROL_PARAM_FRICTION_MODEL = 3,
    // [xy, w]
    CONTROL_PARAM_EFFICIENCY = 4,
    // Std [position linear, position angular, velocity linear]
    CONTROL_PARAM_EKF_PROCESS_STD = 5,
    // Std [vision linear, vision angular, zero-velocity update]
    CONTROL_PARAM_EKF_MEASUREMENT_STD = 6,
    // [delay (s, whole control periods), correction coefficient]
    CONTROL_PARAM_EKF_DELAY = 7,
    // [low-pass cutoff (Hz), bias learning max gyro rate (rad/s), bias time constant (s)]
    CONTROL_PARAM_IMU_ACCEL = 8,
    // [min latency (s), max age (s)]
    CONTROL_PARAM_VISION_TIMING = 9,
    // [seed samples, accept std (m), accept radius slack (m), accept radius rate (m/s),
    //  inactive threshold (s)]
    CONTROL_PARAM_VISION_GATE = 10,
    // [linear (m/s), angular (rad/s)]
    CONTROL_PARAM_ENC_STANDSTILL = 11,
    // [K x, K y, T x, T y]
    CONTROL_PARAM_ENC_MODEL = 12,
    // [K xy, K w, MAX xy, MAX w, ANTI_JITTER xy, ANTI_JITTER w, VEL_K w]
    CONTROL_PARAM_FB_POS = 13,
    // [A/s]
    CONTROL_PARAM_FF_WHEEL_CURRENT_SLOPE_LIMIT = 14,
    // [m/s^2]
    CONTROL_PARAM_MAX_CENTRIPETAL_ACC = 15,
    // [rad]
    CONTROL_PARAM_TRAJ_XY_SYNC = 16,
    // [time constant (s), bypass jump (rad)]
    CONTROL_PARAM_HEADING_TARGET_FILTER = 17,
    // [linear clamp (m/s), angular clamp (rad/s), stop state linear speed (m/s)]
    CONTROL_PARAM_BODY_VEL_LIMIT = 18,
    // [Kp (A/(rad/s)), anti-jitter (rad/s), max current (A)]
    CONTROL_PARAM_ACTIVE_BRAKE = 19,
    // [position linear (m), position angular (rad), velocity linear (m/s),
    //  velocity angular (rad/s)]
    CONTROL_PARAM_TRACKING_DIVERGENCE_THRESHOLD = 20,
    // [wheel speed at rest (rad/s), ticks at rest]
    CONTROL_PARAM_BRAKE_REST = 21,
    // [s]
    CONTROL_PARAM_COMMAND_TIMEOUT = 22,
} ControlParam_t;

// Number of values of a parameter, 0 for an unknown one.
size_t ateam_controls_control_param_len(ControlParam_t param);

// `len` must be the parameter's length. Writes apply from the next tick without
// resetting the controller; invalid values return ATEAM_CONTROLS_INVALID_INPUT and
// change nothing.
int32_t ateam_controls_body_controller_get_param(
    const BodyController_t* controller,
    ControlParam_t param,
    float* out,
    size_t len);
int32_t ateam_controls_body_controller_set_param(
    BodyController_t* controller,
    ControlParam_t param,
    const float* values,
    size_t len);

#ifdef __cplusplus
}
#endif

#endif  // ATEAM_CONTROLS_C__ATEAM_CONTROLS_H__
