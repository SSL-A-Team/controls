#include <gtest/gtest.h>
#include <ateam_controls/ateam_controls.h>
#include <cmath>
#include <vector>

class ControllerBindings : public ::testing::Test {
protected:
  BodyController_t* controller = ateam_controls_body_controller_new();
  static constexpr uint64_t kHostClockOffsetUs = 1'000'000'000;
  uint64_t t_us = 0;
  WheelSetpoints_t out = {};

  ~ControllerBindings() override { ateam_controls_body_controller_free(controller); }

  int32_t receive(const ControlRequest_t& request, bool stop_state = false) {
    ControlCommand_t command = {};
    command.request = request;
    command.stop_state = stop_state;
    command.wheel_vel_enabled = true;
    return ateam_controls_body_controller_receive(controller, &command);
  }

  int32_t tick(const VisionSample_t* vision = nullptr, Vector4C_t wheel_vel = {},
               bool external_stop = false) {
    t_us += static_cast<uint64_t>(std::lround(ateam_controls_control_dt() * 1e6f));
    return ateam_controls_body_controller_tick(
      controller, external_stop, t_us, vision, wheel_vel, ImuSample_t{}, &out);
  }

  int32_t run(const ControlRequest_t& request, const VisionSample_t* vision = nullptr) {
    int32_t err = receive(request);
    return err != ATEAM_CONTROLS_OK ? err : tick(vision);
  }

  ManeuverState_t state() { return ateam_controls_body_controller_maneuver_state(controller); }

  void lock_vision(Vector3C_t pose) {
    for (int i = 0; i < 2000; ++i) {
      VisionSample_t vision = {pose, kHostClockOffsetUs + t_us};
      ASSERT_EQ(run(simple(CONTROL_REQUEST_OFF), i % 16 == 0 ? &vision : nullptr),
        ATEAM_CONTROLS_OK);
    }
    ASSERT_TRUE(ateam_controls_body_controller_estimate(controller).vision_active);
  }

  static ControlRequest_t simple(ControlRequestKind_t kind) {
    ControlRequest_t r = {};
    r.kind = kind;
    return r;
  }

  static ControlRequest_t velocity(float x) {
    ControlRequest_t r = simple(CONTROL_REQUEST_VELOCITY);
    r.command.velocity = {VELOCITY_FRAME_LOCAL, {x, 0.0f, 0.0f}, 2.0f, 10.0f};
    return r;
  }
};

TEST_F(ControllerBindings, VelocityRampsAndHonorsTheStopStateLimit) {
  float limits[3];
  ASSERT_EQ(ateam_controls_body_controller_get_param(
      controller, CONTROL_PARAM_BODY_VEL_LIMIT, limits, 3), ATEAM_CONTROLS_OK);
  limits[2] = 0.5f;
  ASSERT_EQ(ateam_controls_body_controller_set_param(
      controller, CONTROL_PARAM_BODY_VEL_LIMIT, limits, 3), ATEAM_CONTROLS_OK);
  for (int i = 0; i < 1000; ++i) {
    ASSERT_EQ(receive(velocity(1.0f), true), ATEAM_CONTROLS_OK);
    ASSERT_EQ(tick(), ATEAM_CONTROLS_OK);
  }
  EXPECT_EQ(state(), MANEUVER_STATE_COMMANDED);
  EXPECT_EQ(out.mode, MOTOR_MODE_VELOCITY_CURRENT);
  ControlOutput_t output = ateam_controls_body_controller_output(controller);
  EXPECT_NEAR(output.body_vel.x, 0.5f, 1e-3f);
  EXPECT_FLOAT_EQ(output.setpoints.vel.x, out.vel.x);

  for (int i = 0; i < 1000; ++i) {
    ASSERT_EQ(run(velocity(1.1f)), ATEAM_CONTROLS_OK);
  }
  EXPECT_NEAR(ateam_controls_body_controller_output(controller).body_vel.x, 1.1f, 1e-3f);
}

TEST_F(ControllerBindings, EachCommandReachesItsManeuver) {
  lock_vision({1.0f, 2.0f, 0.0f});
  Vector6C_t est = ateam_controls_body_controller_estimate(controller).state;
  EXPECT_NEAR(est.data[0], 1.0f, 1e-2f);
  EXPECT_NEAR(est.data[1], 2.0f, 1e-2f);

  ControlRequest_t position = simple(CONTROL_REQUEST_POSITION);
  position.command.position = {{2.0f, 2.0f, 0.0f}, ateam_controls_default_traj_params()};
  ControlRequest_t accel = simple(CONTROL_REQUEST_ACCELERATION);
  accel.command.acceleration = {ACCEL_FRAME_BODY, false, {1.0f, 0.0f, 0.0f}};
  ControlRequest_t line = simple(CONTROL_REQUEST_LINE);
  line.command.line = {{1.0f, 2.0f}, {1.0f, 0.0f}, 0.5f,
    {HEADING_TARGET_FACE_POINT, 0.0f, {5.0f, 2.0f}}, ateam_controls_default_linear_params()};
  ControlRequest_t pivot = simple(CONTROL_REQUEST_PIVOT);
  pivot.command.pivot = {{HEADING_TARGET_HEADING, 1.0f, {}}, ateam_controls_default_pivot_params()};

  for (const ControlRequest_t& r : {position, accel, line}) {
    ASSERT_EQ(run(simple(CONTROL_REQUEST_OFF)), ATEAM_CONTROLS_OK);
    for (int i = 0; i < 20; ++i) {
      ASSERT_EQ(run(r), ATEAM_CONTROLS_OK) << r.kind;
    }
    EXPECT_EQ(state(), MANEUVER_STATE_COMMANDED) << r.kind;
    ControlOutput_t output = ateam_controls_body_controller_output(controller);
    EXPECT_GT(output.body_vel.x, 0.01f) << r.kind;
    EXPECT_NEAR(output.body_vel.y, 0.0f, 5e-3f) << r.kind;
  }

  ASSERT_EQ(run(simple(CONTROL_REQUEST_OFF)), ATEAM_CONTROLS_OK);
  for (int i = 0; i < 20; ++i) {
    ASSERT_EQ(run(pivot), ATEAM_CONTROLS_OK);
  }
  EXPECT_GT(ateam_controls_body_controller_output(controller).body_vel.z, 0.01f);
}

TEST_F(ControllerBindings, TimedOutCommandBrakesToRestThenOff) {
  float timeout = 0.05f;
  ASSERT_EQ(ateam_controls_body_controller_set_param(
      controller, CONTROL_PARAM_COMMAND_TIMEOUT, &timeout, 1), ATEAM_CONTROLS_OK);
  ASSERT_EQ(receive(velocity(0.5f)), ATEAM_CONTROLS_OK);
  for (int i = 0; i < 45; ++i) {
    ASSERT_EQ(tick(), ATEAM_CONTROLS_OK);
  }
  EXPECT_EQ(state(), MANEUVER_STATE_COMMANDED);
  for (int i = 0; i < 10; ++i) {
    ASSERT_EQ(tick(nullptr, {200, 200, 200, 200}), ATEAM_CONTROLS_OK);
  }
  EXPECT_EQ(state(), MANEUVER_STATE_BRAKE_TO_REST);
  EXPECT_FLOAT_EQ(out.vel.x, 0.0f);
  EXPECT_LT(out.current.w, 0.0f);
  float rest[2];
  ASSERT_EQ(ateam_controls_body_controller_get_param(
      controller, CONTROL_PARAM_BRAKE_REST, rest, 2), ATEAM_CONTROLS_OK);
  for (int i = 0; i < static_cast<int>(rest[1]); ++i) {
    ASSERT_EQ(tick(), ATEAM_CONTROLS_OK);
    EXPECT_EQ(state(), MANEUVER_STATE_BRAKE_TO_REST);
  }
  tick();
  EXPECT_EQ(state(), MANEUVER_STATE_OFF);
  EXPECT_EQ(out.mode, MOTOR_MODE_OFF);
}

TEST_F(ControllerBindings, ExternalStopTurnsTheMotorsOff) {
  ASSERT_EQ(run(velocity(0.5f)), ATEAM_CONTROLS_OK);
  EXPECT_EQ(out.mode, MOTOR_MODE_VELOCITY_CURRENT);
  ASSERT_EQ(tick(nullptr, {200, 200, 200, 200}, true), ATEAM_CONTROLS_OK);
  EXPECT_EQ(state(), MANEUVER_STATE_OFF);
  EXPECT_EQ(out.mode, MOTOR_MODE_OFF);
}

TEST_F(ControllerBindings, InvalidCommandReturnsErrorAndBrakes) {
  ASSERT_EQ(run(velocity(0.5f)), ATEAM_CONTROLS_OK);
  ControlRequest_t bad_frame = velocity(0.5f);
  bad_frame.command.velocity.frame = static_cast<VelocityFrame_t>(9);
  EXPECT_EQ(receive(bad_frame), ATEAM_CONTROLS_INVALID_INPUT);
  EXPECT_EQ(tick(nullptr, {200, 200, 200, 200}), ATEAM_CONTROLS_OK);
  EXPECT_EQ(state(), MANEUVER_STATE_BRAKE_TO_REST);
  EXPECT_LT(out.current.x, 0.0f);

  ateam_controls_body_controller_reset(controller);
  EXPECT_EQ(state(), MANEUVER_STATE_OFF);
}

TEST_F(ControllerBindings, ParamsRoundTripAndRejectInvalid) {
  for (int id = CONTROL_PARAM_PHYS_WHEEL; id <= CONTROL_PARAM_COMMAND_TIMEOUT; ++id) {
    auto param = static_cast<ControlParam_t>(id);
    size_t len = ateam_controls_control_param_len(param);
    ASSERT_GT(len, 0u) << id;
    std::vector<float> v(len), read(len);
    ASSERT_EQ(ateam_controls_body_controller_get_param(controller, param, v.data(), len),
      ATEAM_CONTROLS_OK) << id;
    EXPECT_EQ(ateam_controls_body_controller_set_param(controller, param, v.data(), len),
      ATEAM_CONTROLS_OK) << id;
    ateam_controls_body_controller_get_param(controller, param, read.data(), len);
    for (size_t i = 0; i < len; ++i) {
      EXPECT_NEAR(read[i], v[i], 1e-5f) << id;
    }
    EXPECT_EQ(ateam_controls_body_controller_get_param(controller, param, v.data(), len + 1),
      ATEAM_CONTROLS_INVALID_INPUT) << id;
  }
  EXPECT_EQ(ateam_controls_control_param_len(
      static_cast<ControlParam_t>(CONTROL_PARAM_COMMAND_TIMEOUT + 1)), 0u);

  // One distinctive value near each end of the table pins the ID order.
  float mass_inertia[2] = {3.1f, 0.009f};
  EXPECT_EQ(ateam_controls_body_controller_set_param(
      controller, CONTROL_PARAM_PHYS_INERTIA, mass_inertia, 2), ATEAM_CONTROLS_OK);
  float timeout = 0.0f;
  ateam_controls_body_controller_get_param(controller, CONTROL_PARAM_COMMAND_TIMEOUT, &timeout, 1);
  EXPECT_FLOAT_EQ(timeout, 0.5f);

  timeout = 10.0f;
  EXPECT_EQ(ateam_controls_body_controller_set_param(
      controller, CONTROL_PARAM_COMMAND_TIMEOUT, &timeout, 1), ATEAM_CONTROLS_INVALID_INPUT);
  ateam_controls_body_controller_get_param(controller, CONTROL_PARAM_COMMAND_TIMEOUT, &timeout, 1);
  EXPECT_FLOAT_EQ(timeout, 0.5f);
}

TEST(VelocityRampBindings, RampsInTheRobotFrame) {
  VelocityRamp_t traj = ateam_controls_velocity_ramp_new(
    Vector6C_t{}, 0.0f, VELOCITY_FRAME_LOCAL, {1.0f, 0.0f, 0.0f}, 2.0f, 10.0f, 0.001f);
  for (int i = 0; i < 250; ++i) {
    ateam_controls_velocity_ramp_tick(&traj, 0.001f);
  }
  EXPECT_NEAR(traj.vel.x, 0.5f, 1e-3f);
  ateam_controls_velocity_ramp_set_body_heading(&traj, static_cast<float>(M_PI_2));
  Vector6C_t state = {};
  Vector3C_t accel = {};
  ateam_controls_velocity_ramp_sample(traj, &state, &accel);
  EXPECT_NEAR(state.data[4], 0.5f, 1e-3f);
  EXPECT_NEAR(accel.y, 2.0f, 1e-3f);
}

TEST(AccelTrajBindings, IntegratesInTheBodyFrame) {
  AccelTrajectory_t traj =
    ateam_controls_accel_traj_new(Vector6C_t{}, {1.0f, 0.0f, 0.0f}, ACCEL_FRAME_BODY);
  EXPECT_FALSE(traj.body_heading_set);
  ateam_controls_accel_traj_set_body_heading(&traj, static_cast<float>(M_PI_2));
  ateam_controls_accel_traj_tick(&traj, 0.5f);
  Vector6C_t state = {};
  Vector3C_t accel = {};
  ateam_controls_accel_traj_sample(traj, &state, &accel);
  EXPECT_NEAR(state.data[1], 0.125f, 1e-4f);
  EXPECT_NEAR(state.data[4], 0.5f, 1e-4f);
  EXPECT_NEAR(accel.y, 1.0f, 1e-4f);
}
