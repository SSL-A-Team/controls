#include <gtest/gtest.h>
#include <ateam_controls/ateam_controls.h>
#include <cmath>
#include <vector>

// ============================================================================
// Binding tests: the body controller driven through the C API in a closed
// loop against an ideal kinematic plant (wheels follow their setpoints).
// ============================================================================

namespace
{

constexpr float kDt = 1e-3f;
constexpr uint64_t kT0Us = 1'000'000;
constexpr uint64_t kHostEpochUs = 1'700'000'000'000'000;
constexpr size_t kVisionLagTicks = 60;

struct Pose { float x, y, theta; };

class BodyControllerSim
{
public:
  BodyControllerSim()
  {
    EXPECT_EQ(ateam_controls_body_controller_new(kDt, &controller), ATEAM_CONTROLS_OK);
    EXPECT_EQ(
      ateam_controls_robot_model_new(ateam_controls_default_phys_params(), &model),
      ATEAM_CONTROLS_OK);
    vel2wheel = ateam_controls_robot_model_transform_vel2wheel_local(model);
  }

  ~BodyControllerSim()
  {
    ateam_controls_body_controller_free(controller);
    ateam_controls_robot_model_free(model);
  }

  WheelOutputC_t step(const BodyCommandC_t & cmd)
  {
    SensorInputC_t s = {};
    s.t_us = kT0Us + tick * 1000;
    if (tick % 16 == 0 && history.size() > kVisionLagTicks) {
      const Pose & p = history[history.size() - 1 - kVisionLagTicks];
      s.vision_valid = true;
      s.vision_pos = {p.x, p.y, p.theta};
      s.vision_t_capture_host_us = kHostEpochUs + (tick - kVisionLagTicks) * 1000;
    }
    // Matrix4x3C is column-major.
    float w[4];
    for (int i = 0; i < 4; ++i) {
      w[i] = vel2wheel.data[i] * vel.x + vel2wheel.data[4 + i] * vel.y +
        vel2wheel.data[8 + i] * vel.z;
    }
    s.wheel_vel = {w[0], w[1], w[2], w[3]};
    s.imu_gyro_w = vel.z;
    s.imu_accel_x = accel.x;
    s.imu_accel_y = accel.y;

    const auto out = ateam_controls_body_controller_tick(controller, &cmd, &s);
    Vector3C_t new_vel = {0.0f, 0.0f, 0.0f};
    if (out.mode == ATEAM_CONTROLS_WHEEL_MODE_DRIVE) {
      new_vel = ateam_controls_robot_model_wheel_to_local_vel(model, out.vel);
    }
    accel = {(new_vel.x - vel.x) / kDt, (new_vel.y - vel.y) / kDt, (new_vel.z - vel.z) / kDt};
    vel = new_vel;
    const float c = std::cos(pose.theta), sn = std::sin(pose.theta);
    pose.x += (c * vel.x - sn * vel.y) * kDt;
    pose.y += (sn * vel.x + c * vel.y) * kDt;
    pose.theta += vel.z * kDt;
    history.push_back(pose);
    ++tick;
    return out;
  }

  WheelOutputC_t run(const BodyCommandC_t & cmd, int ticks)
  {
    WheelOutputC_t out = {};
    for (int i = 0; i < ticks; ++i) {
      out = step(cmd);
      EXPECT_EQ(out.error, ATEAM_CONTROLS_OK);
    }
    return out;
  }

  BodyController_t * controller = nullptr;
  RobotModel_t * model = nullptr;
  Matrix4x3C_t vel2wheel = {};
  Pose pose = {0.1f, -0.05f, 0.3f};
  Vector3C_t vel = {0.0f, 0.0f, 0.0f};
  Vector3C_t accel = {0.0f, 0.0f, 0.0f};
  std::vector<Pose> history;
  uint64_t tick = 0;
};

BodyCommandC_t position_command(float x, float y, float theta)
{
  BodyCommandC_t cmd = {};
  cmd.maneuver_type = ATEAM_CONTROLS_MANEUVER_GLOBAL_POSITION;
  cmd.maneuver.position.x = x;
  cmd.maneuver.position.y = y;
  cmd.maneuver.position.theta = theta;
  return cmd;
}

}  // namespace

TEST(BodyControllerBindings, PositionMoveSettlesOnTarget) {
  BodyControllerSim sim;
  BodyCommandC_t off = {};
  EXPECT_EQ(sim.run(off, 600).mode, ATEAM_CONTROLS_WHEEL_MODE_OFF);
  ASSERT_TRUE(ateam_controls_body_controller_vision_active(sim.controller));

  sim.run(position_command(0.4f, 0.2f, 1.2f), 3000);
  EXPECT_NEAR(sim.pose.x, 0.4f, 0.01f);
  EXPECT_NEAR(sim.pose.y, 0.2f, 0.01f);
  EXPECT_NEAR(sim.pose.theta, 1.2f, 0.02f);

  const auto est = ateam_controls_body_controller_state_estimate(sim.controller);
  EXPECT_NEAR(est.data[0], sim.pose.x, 0.01f);
  EXPECT_NEAR(est.data[1], sim.pose.y, 0.01f);
  const auto telem = ateam_controls_body_controller_telemetry(sim.controller);
  EXPECT_TRUE(telem.maneuver_active);
  EXPECT_NEAR(telem.traj_pos.x, 0.4f, 1e-3f);
  EXPECT_NEAR(telem.traj_pos.z, 1.2f, 1e-3f);
}

TEST(BodyControllerBindings, HaltBrakes) {
  BodyControllerSim sim;
  BodyCommandC_t off = {};
  sim.run(off, 600);
  auto cmd = position_command(0.4f, 0.0f, 0.3f);
  EXPECT_EQ(sim.run(cmd, 100).mode, ATEAM_CONTROLS_WHEEL_MODE_DRIVE);
  cmd.halt = true;
  EXPECT_EQ(sim.run(cmd, 10).mode, ATEAM_CONTROLS_WHEEL_MODE_BRAKE);
}

TEST(BodyControllerBindings, InvalidManeuverTypeIsAnError) {
  BodyControllerSim sim;
  BodyCommandC_t cmd = {};
  cmd.maneuver_type = 99;
  const auto out = sim.step(cmd);
  EXPECT_EQ(out.error, ATEAM_CONTROLS_INVALID_INPUT);
  EXPECT_EQ(out.mode, ATEAM_CONTROLS_WHEEL_MODE_OFF);
}

TEST(BodyControllerBindings, ParamsRoundTripAndValidate) {
  BodyControllerSim sim;
  auto params = ateam_controls_body_controller_params(sim.controller);
  const auto defaults = ateam_controls_default_controller_params();
  EXPECT_EQ(params.pos_fb_linear.k, defaults.pos_fb_linear.k);
  EXPECT_EQ(params.divergence.vel_angular, defaults.divergence.vel_angular);

  params.wheel_slip_comp = 0.5f;
  ASSERT_EQ(ateam_controls_body_controller_set_params(sim.controller, params), ATEAM_CONTROLS_OK);
  EXPECT_EQ(ateam_controls_body_controller_params(sim.controller).wheel_slip_comp, 0.5f);

  params.pos_fb_angular.k = NAN;
  EXPECT_EQ(
    ateam_controls_body_controller_set_params(sim.controller, params),
    ATEAM_CONTROLS_INVALID_INPUT);
  EXPECT_EQ(ateam_controls_body_controller_params(sim.controller).pos_fb_angular.k,
    defaults.pos_fb_angular.k);

  auto phys = ateam_controls_body_controller_physical_params(sim.controller);
  phys.l_m = NAN;
  EXPECT_EQ(
    ateam_controls_body_controller_set_physical_params(sim.controller, phys),
    ATEAM_CONTROLS_INVALID_INPUT);
  EXPECT_EQ(
    ateam_controls_body_controller_set_ekf_measurement_std(sim.controller, 0.02f, 0.02f),
    ATEAM_CONTROLS_OK);
}
