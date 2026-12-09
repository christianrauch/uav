#include <gtest/gtest.h>
#include "position_controller.hpp"

using uav::controllers::position::CascadedPositionController;
using uav::controllers::position::gravity;
namespace pc = uav::controllers::position;

namespace
{

constexpr double NaN = pc::nan;

class PositionControllerTest : public ::testing::Test
{
protected:
  using Controller = CascadedPositionController;

  PositionControllerTest()
  {
    config.position_p = Eigen::Vector3d::Constant(1);
    config.velocity_p = Eigen::Vector3d::Constant(2);
    config.velocity_i = Eigen::Vector3d::Constant(0.5);
    config.velocity_d = Eigen::Vector3d::Zero();
    config.max_speed_horizontal = 2;
    config.max_speed_up = 1;
    config.max_speed_down = 0.5;
    config.max_tilt = 0.5;
    config.hover_thrust = 0.4;
    config.min_thrust = 0.1;
    config.max_thrust = 0.9;
    config.horizontal_thrust_reserve = 0.2;
    controller.configure(config);

    // at rest at the origin, heading along x
    estimate.position.setZero();
    estimate.velocity.setZero();
    estimate.acceleration.setZero();
    estimate.yaw = 0;
  }

  std::optional<Controller::Output> step(const double dt = 0.01)
  {
    return controller.compute(reference, estimate, dt);
  }

  static double tilt(const Controller::Output & out)
  {
    return std::acos(out.thrust.normalized().z());
  }

  Controller::Config config;
  Controller controller;
  Controller::Reference reference;
  Controller::Estimate estimate;
};

}  // namespace

TEST_F(PositionControllerTest, HoverAtReference)
{
  reference.position.setZero();
  reference.yaw = 0;

  const auto out = step();
  ASSERT_TRUE(out);
  EXPECT_TRUE(out->thrust.isApprox(Eigen::Vector3d{0, 0, config.hover_thrust}));
  EXPECT_TRUE(out->attitude.isApprox(Eigen::Quaterniond::Identity()));
}

TEST_F(PositionControllerTest, IncompleteReferenceIsRejected)
{
  // nothing set
  EXPECT_FALSE(step());

  // no vertical reference
  reference.position = {1, 1, NaN};
  EXPECT_FALSE(step());

  // horizontal reference without pair
  reference.position = {1, NaN, 1};
  EXPECT_FALSE(step());

  // complete
  reference.position = {1, 1, 1};
  EXPECT_TRUE(step());

  // position without position estimate
  estimate.position.x() = NaN;
  EXPECT_FALSE(step());
}

TEST_F(PositionControllerTest, ThrustTowardsTarget)
{
  for (const Eigen::Vector3d & target :
       {Eigen::Vector3d{1, 0, 0}, Eigen::Vector3d{0, -1, 0}, Eigen::Vector3d{-1, 1, 0}})
  {
    reference.position = target;
    const auto out = step();
    ASSERT_TRUE(out);
    // tilted towards the target
    EXPECT_GT(out->thrust.head<2>().dot(target.head<2>()), 0);
    EXPECT_GT(out->thrust.z(), 0);
  }

  // up
  reference.position = {0, 0, 1};
  const auto out = step();
  ASSERT_TRUE(out);
  EXPECT_GT(out->thrust.z(), config.hover_thrust);
}

TEST_F(PositionControllerTest, VelocityTargetLimits)
{
  reference.position = {100, 100, 100};
  auto out = step();
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->velocity_target.head<2>().norm(), config.max_speed_horizontal, 1e-9);
  EXPECT_NEAR(out->velocity_target.z(), config.max_speed_up, 1e-9);

  reference.position = {0, 0, -100};
  out = step();
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->velocity_target.z(), -config.max_speed_down, 1e-9);
}

TEST_F(PositionControllerTest, PositionCorrectionHasPriorityOverFeedForward)
{
  // correction along x saturates the speed, the feed-forward along y is dropped
  reference.position = {10, 0, 0};
  reference.velocity = {0, 5, 0};
  const auto out = step();
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->velocity_target.x(), config.max_speed_horizontal, 1e-9);
  EXPECT_NEAR(out->velocity_target.y(), 0, 1e-9);

  // small correction, the feed-forward is scaled to the remaining speed
  reference.position = {1, 0, 0};
  const auto out2 = step();
  ASSERT_TRUE(out2);
  EXPECT_NEAR(out2->velocity_target.x(), 1, 1e-9);
  EXPECT_NEAR(out2->velocity_target.head<2>().norm(), config.max_speed_horizontal, 1e-9);
}

TEST_F(PositionControllerTest, FeedForwardWithoutError)
{
  // moving with the reference velocity at the reference position
  reference.position.setZero();
  reference.velocity = {1, 0, 0};
  reference.acceleration = {0.5, 0, 0};
  estimate.velocity = {1, 0, 0};

  const auto out = step();
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->velocity_target.x(), 1, 1e-9);
  EXPECT_NEAR(out->acceleration_target.x(), 0.5, 1e-9);
}

TEST_F(PositionControllerTest, TiltLimit)
{
  reference.acceleration = {100, 0, 0};
  reference.velocity.z() = 0;
  const auto out = step();
  ASSERT_TRUE(out);
  EXPECT_NEAR(tilt(*out), config.max_tilt, 1e-9);
  // the vertical thrust still compensates gravity
  EXPECT_NEAR(out->thrust.z(), config.hover_thrust, 1e-9);
}

TEST_F(PositionControllerTest, ThrustSaturation)
{
  // vertical saturation keeps the horizontal reserve
  reference.acceleration = {20, 0, 40};
  auto out = step();
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->thrust.norm(), config.max_thrust, 1e-9);
  EXPECT_NEAR(out->thrust.x(), config.horizontal_thrust_reserve, 1e-9);

  // minimum thrust
  reference.acceleration = {0, 0, -100};
  out = step();
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->thrust.norm(), config.min_thrust, 1e-9);
}

TEST_F(PositionControllerTest, AccelerationOnly)
{
  reference.acceleration = {0, 0, 0};
  const auto out = step();
  ASSERT_TRUE(out);
  EXPECT_FALSE(pc::is_set(out->velocity_target));
  EXPECT_TRUE(out->thrust.isApprox(Eigen::Vector3d{0, 0, config.hover_thrust}));
}

TEST_F(PositionControllerTest, IntegralCompensatesHoverThrustError)
{
  // the vehicle hovers at a higher thrust than configured: a vertical velocity error remains until
  // the integral compensates it
  reference.position.setZero();
  estimate.velocity.z() = -0.1;
  for (int i = 0; i < 100; i++)
  {
    step();
  }
  EXPECT_GT(controller.get_integral().z(), 0);
}

TEST_F(PositionControllerTest, IntegralNotWoundUpAtMinimumThrust)
{
  // descending faster than possible at minimum thrust
  reference.velocity = {0, 0, -0.5};
  estimate.velocity.z() = 0;
  config.min_thrust = 0.5;  // above hover thrust
  controller.configure(config);
  for (int i = 0; i < 100; i++)
  {
    const auto out = step();
    ASSERT_TRUE(out);
    EXPECT_NEAR(out->thrust.norm(), config.min_thrust, 1e-9);
  }
  EXPECT_NEAR(controller.get_integral().z(), 0, 1e-12);
}

TEST_F(PositionControllerTest, HoverThrustChangeWithoutStep)
{
  reference.velocity = {0, 0, 0};
  auto out = step();
  ASSERT_TRUE(out);
  const double thrust = out->thrust.z();

  config.hover_thrust = 0.6;
  controller.configure(config);
  out = step();
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->thrust.z(), thrust, 1e-9);
}

TEST_F(PositionControllerTest, AttitudeHeading)
{
  reference.position.setZero();
  for (const double yaw : {0.0, 1.0, -2.0, 3.0})
  {
    reference.yaw = yaw;
    const auto out = step();
    ASSERT_TRUE(out);
    EXPECT_NEAR(pc::wrap_angle(pc::heading(out->attitude) - yaw), 0, 1e-9);
  }

  // unset yaw keeps the current heading
  reference.yaw = NaN;
  estimate.yaw = 0.3;
  const auto out = step();
  ASSERT_TRUE(out);
  EXPECT_NEAR(pc::heading(out->attitude), 0.3, 1e-9);
}

TEST(PositionControllerGeometry, AttitudeFromThrustAndYaw)
{
  // tilting forward (+x) at zero heading is a pitch rotation
  const Eigen::Quaterniond q =
    pc::attitude_from_thrust_and_yaw(Eigen::Vector3d{std::sin(0.3), 0, std::cos(0.3)}, 0);
  EXPECT_TRUE(q.toRotationMatrix().isApprox(
    Eigen::AngleAxisd{0.3, Eigen::Vector3d::UnitY()}.toRotationMatrix()));

  // heading is exact for tilted thrust
  const Eigen::Quaterniond q2 =
    pc::attitude_from_thrust_and_yaw(Eigen::Vector3d{0.3, -0.4, 1}.normalized(), 2.0);
  EXPECT_NEAR(pc::heading(q2), 2.0, 1e-9);
  EXPECT_TRUE((q2 * Eigen::Vector3d::UnitZ()).isApprox(Eigen::Vector3d{0.3, -0.4, 1}.normalized()));
}

TEST(PositionControllerGeometry, LimitMagnitudePrioritised)
{
  const Eigen::Vector2d v =
    pc::limit_magnitude_prioritised(Eigen::Vector2d{1, 0}, Eigen::Vector2d{0, 5}, 2);
  EXPECT_NEAR(v.x(), 1, 1e-12);
  EXPECT_NEAR(v.norm(), 2, 1e-12);

  // within the limit
  const Eigen::Vector2d w =
    pc::limit_magnitude_prioritised(Eigen::Vector2d{0.5, 0}, Eigen::Vector2d{0, 0.5}, 2);
  EXPECT_TRUE(w.isApprox(Eigen::Vector2d{0.5, 0.5}));
}
