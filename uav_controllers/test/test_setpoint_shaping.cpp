#include <gtest/gtest.h>
#include "setpoint_shaping.hpp"

namespace shaping = uav::flight_mode::shaping;

TEST(SetpointShaping, StickDeadzone)
{
  EXPECT_DOUBLE_EQ(shaping::shape_stick(0, 0.1, 0.3), 0);
  EXPECT_DOUBLE_EQ(shaping::shape_stick(0.1, 0.1, 0.3), 0);
  EXPECT_DOUBLE_EQ(shaping::shape_stick(-0.05, 0.1, 0.3), 0);
  EXPECT_GT(shaping::shape_stick(0.11, 0.1, 0.3), 0);
  EXPECT_LT(shaping::shape_stick(-0.11, 0.1, 0.3), 0);
}

TEST(SetpointShaping, StickRange)
{
  for (const double expo : {0.0, 0.3, 1.0})
  {
    EXPECT_DOUBLE_EQ(shaping::shape_stick(1, 0.1, expo), 1);
    EXPECT_DOUBLE_EQ(shaping::shape_stick(-1, 0.1, expo), -1);
    // saturated input
    EXPECT_DOUBLE_EQ(shaping::shape_stick(1.5, 0.1, expo), 1);
  }

  // linear without expo
  EXPECT_DOUBLE_EQ(shaping::shape_stick(0.55, 0.1, 0), 0.5);
  // expo reduces the response around the centre
  EXPECT_LT(shaping::shape_stick(0.55, 0.1, 0.5), 0.5);
}

TEST(SetpointShaping, StickMonotonic)
{
  double previous = -1;
  for (double stick = -1; stick <= 1; stick += 0.01)
  {
    const double shaped = shaping::shape_stick(stick, 0.1, 0.5);
    EXPECT_GE(shaped, previous);
    previous = shaped;
  }
}

TEST(SetpointShaping, VelocityLimits)
{
  static constexpr double max_acceleration = 4;
  static constexpr double max_jerk = 12;
  static constexpr double dt = 0.004;

  shaping::VelocityShaper<2> shaper;
  shaper.reset(Eigen::Vector2d::Zero());

  const Eigen::Vector2d target{3, -4};

  Eigen::Vector2d acceleration_previous = Eigen::Vector2d::Zero();
  double max_speed = 0;
  for (int i = 0; i < 2000; i++)
  {
    shaper.update(target, max_acceleration, max_jerk, dt);

    EXPECT_LE(shaper.get_acceleration().norm(), max_acceleration + 1e-9);
    EXPECT_LE((shaper.get_acceleration() - acceleration_previous).norm(), max_jerk * dt + 1e-9);
    acceleration_previous = shaper.get_acceleration();
    max_speed = std::max(max_speed, shaper.get_velocity().norm());
  }

  // converges without overshoot
  EXPECT_NEAR((shaper.get_velocity() - target).norm(), 0, 1e-3);
  EXPECT_LE(max_speed, target.norm() + 1e-6);
}

TEST(SetpointShaping, VelocityStop)
{
  shaping::VelocityShaper<1> shaper;
  shaper.reset(Eigen::Matrix<double, 1, 1>{2});

  double min_velocity = 2;
  for (int i = 0; i < 1000; i++)
  {
    shaper.update(Eigen::Matrix<double, 1, 1>::Zero(), 3, 10, 0.004);
    min_velocity = std::min(min_velocity, shaper.get_velocity().x());
  }

  EXPECT_NEAR(shaper.get_velocity().x(), 0, 1e-3);
  // does not reverse
  EXPECT_GT(min_velocity, -1e-6);
}
