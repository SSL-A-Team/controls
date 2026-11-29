#ifndef ATEAM_CONTROLS_C__ATEAM_CONTROLS_H__
#define ATEAM_CONTROLS_C__ATEAM_CONTROLS_H__

#include <stdint.h>
#include <stdbool.h>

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
    // toward the orbit center; absolute-valued on use. Ignored when
    // compute_inset_angle is true.
    float inset_angle;
    // When true, inset_angle is ignored and the inset is derived from a linear
    // model of max_vel_angular (clamped to [0, pi/2]).
    bool compute_inset_angle;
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
// Body Controller
//
// The full robot body controller as run on the control board: state
// estimation, maneuvers, trajectory tracking, the feed-forward output stage,
// thermal derating and supervision. Call ateam_controls_body_controller_tick()
// every control period with the sensor readings and apply the wheel output.
// For command limits, zero selects the default.
// ============================================================================

typedef struct LinearPositionFeedback {
    float k;            // 1/s
    float max;          // m/s
    float anti_jitter;  // m
} LinearPositionFeedback_t;

typedef struct AngularPositionFeedback {
    float k;            // 1/s
    float max;          // rad/s
    float anti_jitter;  // rad
    float k_vel;
} AngularPositionFeedback_t;

typedef struct WheelVelocityLoop {
    float kp;           // mA/(rad/s)
    float ki;           // mA/rad
    float anti_jitter;  // rad/s
    float max_current;  // A
} WheelVelocityLoop_t;

typedef struct DivergenceThresholds {
    float pos_linear;   // m
    float pos_angular;  // rad
    float vel_linear;   // m/s
    float vel_angular;  // rad/s
} DivergenceThresholds_t;

typedef struct ControllerParams {
    LinearPositionFeedback_t pos_fb_linear;
    AngularPositionFeedback_t pos_fb_angular;
    WheelVelocityLoop_t wheel_vel_loop;
    float wheel_ff_current_limit;  // A
    float wheel_slip_comp;         // (rad/s)/A
    DivergenceThresholds_t divergence;
} ControllerParams_t;

typedef struct PositionCommandC {
    float x;
    float y;
    float theta;
    float max_vel_linear;
    float max_vel_angular;
    float max_accel_linear;
    float max_accel_angular;
} PositionCommandC_t;

typedef struct VelocityCommandC {
    float x;
    float y;
    float w;
    float max_accel_linear;
    float max_accel_angular;
} VelocityCommandC_t;

typedef struct AccelerationCommandC {
    float x;
    float y;
    float w;
} AccelerationCommandC_t;

typedef struct PivotLimitsC {
    float max_vel_angular;
    float max_accel_angular;
    float orbit_radius;
    float inset_angle;
    PivotDirection_t direction;
    bool compute_inset_angle;
} PivotLimitsC_t;

typedef struct HeadingPivotCommandC {
    float theta;
    PivotLimitsC_t limits;
} HeadingPivotCommandC_t;

typedef struct PointPivotCommandC {
    float target_x;
    float target_y;
    PivotLimitsC_t limits;
} PointPivotCommandC_t;

typedef struct LineSpecC {
    float start_x;
    float start_y;
    float dir_x;
    float dir_y;
    float line_velocity;
    float max_vel_colinear;
    float max_vel_perp;
    float max_vel_angular;
    float max_accel_colinear;
    float max_accel_perp;
    float max_accel_angular;
    float colinear_start_thresh;
} LineSpecC_t;

typedef struct HeadingLineCommandC {
    LineSpecC_t line;
    float theta;
} HeadingLineCommandC_t;

typedef struct PointLineCommandC {
    LineSpecC_t line;
    float target_x;
    float target_y;
} PointLineCommandC_t;

#define ATEAM_CONTROLS_MANEUVER_OFF                     0
#define ATEAM_CONTROLS_MANEUVER_ESTOP_BRAKE             1
#define ATEAM_CONTROLS_MANEUVER_GLOBAL_POSITION         2   // position
#define ATEAM_CONTROLS_MANEUVER_GLOBAL_VELOCITY         3   // velocity
#define ATEAM_CONTROLS_MANEUVER_LOCAL_VELOCITY          4   // velocity
#define ATEAM_CONTROLS_MANEUVER_GLOBAL_ACCEL            5   // accel
#define ATEAM_CONTROLS_MANEUVER_LOCAL_ACCEL             6   // accel
#define ATEAM_CONTROLS_MANEUVER_GLOBAL_ACCEL_OPEN_LOOP  7   // accel
#define ATEAM_CONTROLS_MANEUVER_LOCAL_ACCEL_OPEN_LOOP   8   // accel
#define ATEAM_CONTROLS_MANEUVER_HEADING_PIVOT           9   // heading_pivot
#define ATEAM_CONTROLS_MANEUVER_POINT_PIVOT            10   // point_pivot
#define ATEAM_CONTROLS_MANEUVER_HEADING_LINE           11   // heading_line
#define ATEAM_CONTROLS_MANEUVER_POINT_LINE             12   // point_line

typedef struct BodyCommandC {
    int32_t maneuver_type;  // ATEAM_CONTROLS_MANEUVER_*, selects the union member
    union {
        PositionCommandC_t position;
        VelocityCommandC_t velocity;
        AccelerationCommandC_t accel;
        HeadingPivotCommandC_t heading_pivot;
        PointPivotCommandC_t point_pivot;
        HeadingLineCommandC_t heading_line;
        PointLineCommandC_t point_line;
    } maneuver;
    bool halt;            // SSL HALT: hold the maneuver, active brake
    bool stop;            // SSL STOP: limit linear speed
    bool emergency_stop;  // active brake
} BodyCommandC_t;

typedef struct SensorInputC {
    uint64_t t_us;                      // robot clock, advances by dt every tick
    bool vision_valid;                  // a new vision measurement arrived this tick
    Vector3C_t vision_pos;              // x, y (m), theta (rad)
    uint64_t vision_t_capture_host_us;  // capture time on the vision host clock
    Vector4C_t wheel_vel;               // rad/s, FL, BL, BR, FR
    Vector4C_t wheel_current_applied;   // A, for the thermal budget
    float imu_gyro_w;                   // rad/s
    float imu_accel_x;                  // m/s^2, robot frame
    float imu_accel_y;
} SensorInputC_t;

#define ATEAM_CONTROLS_WHEEL_MODE_OFF    0  // coast, setpoints are zero
#define ATEAM_CONTROLS_WHEEL_MODE_BRAKE  1  // current only, velocity loop off
#define ATEAM_CONTROLS_WHEEL_MODE_DRIVE  2  // velocity setpoint + current feed-forward

typedef struct WheelOutputC {
    int32_t mode;          // ATEAM_CONTROLS_WHEEL_MODE_*
    Vector4C_t vel;        // wheel velocity setpoint (rad/s)
    Vector4C_t current;    // wheel current feed-forward (A)
    bool vel_clamped;
    bool accel_clamped;
    int32_t error;         // ATEAM_CONTROLS_OK or the error of this tick
} WheelOutputC_t;

typedef struct ControllerTelemetryC {
    bool vision_update;
    bool vision_old;
    uint32_t vision_insert_age_us;
    Vector3C_t vision_pos;
    Vector3C_t imu_input;         // accel x, accel y, gyro w (bias removed)
    Vector3C_t pos_ekf;           // EKF buffer horizon, global
    Vector3C_t vel_ekf_local;
    Vector3C_t pos_est;           // present-time estimate, global
    Vector3C_t vel_est_local;
    Vector3C_t traj_pos;
    Vector3C_t traj_vel;
    Vector3C_t traj_accel_local;
    Vector3C_t vel_u;             // commanded global body velocity
    Vector3C_t accel_u_local;     // body accel produced by the current output
    bool maneuver_active;
} ControllerTelemetryC_t;

typedef struct BodyController BodyController_t;

ControllerParams_t ateam_controls_default_controller_params(void);

// dt is the control period (s); the state estimator runs at 1 ms.
int32_t ateam_controls_body_controller_new(float dt, BodyController_t** out);
void ateam_controls_body_controller_free(BodyController_t* controller);
void ateam_controls_body_controller_reset(BodyController_t* controller);

WheelOutputC_t ateam_controls_body_controller_tick(
    BodyController_t* controller,
    const BodyCommandC_t* cmd,
    const SensorInputC_t* sensors);

ControllerTelemetryC_t ateam_controls_body_controller_telemetry(const BodyController_t* controller);
// Present-time estimate: global x, y, theta, vx, vy, w.
Vector6C_t ateam_controls_body_controller_state_estimate(const BodyController_t* controller);
bool ateam_controls_body_controller_vision_active(const BodyController_t* controller);

// Setters validate and leave the controller unchanged on error.
ControllerParams_t ateam_controls_body_controller_params(const BodyController_t* controller);
int32_t ateam_controls_body_controller_set_params(
    BodyController_t* controller, ControllerParams_t params);
RobotPhysicalParams_t ateam_controls_body_controller_physical_params(
    const BodyController_t* controller);
int32_t ateam_controls_body_controller_set_physical_params(
    BodyController_t* controller, RobotPhysicalParams_t params);
// Both restart the state estimator.
int32_t ateam_controls_body_controller_set_ekf_process_std(
    BodyController_t* controller, float pos_linear, float pos_angular, float vel_linear);
int32_t ateam_controls_body_controller_set_ekf_measurement_std(
    BodyController_t* controller, float linear, float angular);

#ifdef __cplusplus
}
#endif

#endif  // ATEAM_CONTROLS_C__ATEAM_CONTROLS_H__
