#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <random>

#include "drag_ekf.hpp"

using Eigen::Quaterniond;
using Eigen::Vector3d;
using uav::estimation::DragEKF;

namespace
{

constexpr double deg = std::numbers::pi / 180;
constexpr double g = DragEKF::gravity;
constexpr double dt = 0.002;  // 500 Hz

/// angle between the true and estimated gravity direction in the body frame [rad]
double tilt_error(const Quaterniond & q_true, const Quaterniond & q_est)
{
  const Vector3d up_true = q_true.conjugate() * Vector3d::UnitZ();
  const Vector3d up_est = q_est.conjugate() * Vector3d::UnitZ();
  return std::atan2(up_true.cross(up_est).norm(), up_true.dot(up_est));
}

Quaterniond rpy(double roll, double pitch, double yaw)
{
  return Quaterniond(
    Eigen::AngleAxisd(yaw, Vector3d::UnitZ()) * Eigen::AngleAxisd(pitch, Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll, Vector3d::UnitX()));
}

/**
 * Minimal multirotor: attitude driven by the commanded angular velocity, body-frame velocity with
 * linear rotor drag and collective thrust along body z. The IMU measures thrust and drag.
 */
struct Multirotor
{
  Quaterniond q = Quaterniond::Identity();
  Vector3d v = Vector3d::Zero();
  Vector3d drag = {0.49, 0.29, 0};
  Vector3d gyro_bias = Vector3d::Zero();
  bool on_ground = true;
  std::mt19937 rng{42};
  std::normal_distribution<double> gyro_noise{0, 0.0017};
  std::normal_distribution<double> accel_noise{0, 0.023};

  /// advance by dt with the angular velocity w and thrust acceleration c; returns (gyro, accel)
  std::pair<Vector3d, Vector3d> step(const Vector3d & w, double c)
  {
    Vector3d specific_force;
    if (on_ground)
    {
      specific_force = q.conjugate() * Vector3d(0, 0, g);
      v.setZero();
    }
    else
    {
      specific_force = Vector3d(-drag.x() * v.x(), -drag.y() * v.y(), c);
      const Vector3d g_b = q.conjugate() * Vector3d(0, 0, -g);
      v += (-w.cross(v) + g_b + specific_force) * dt;
      if (w.norm() > 0)
      {
        q = (q * Quaterniond(Eigen::AngleAxisd(w.norm() * dt, w.normalized()))).normalized();
      }
    }
    const Vector3d gyro =
      w + gyro_bias + Vector3d(gyro_noise(rng), gyro_noise(rng), gyro_noise(rng));
    const Vector3d accel =
      specific_force + Vector3d(accel_noise(rng), accel_noise(rng), accel_noise(rng));
    return {gyro, accel};
  }
};

/**
 * Rotate the vehicle with a constant angular velocity for the duration. The thrust compensates the
 * tilt and damps the vertical velocity, like an altitude-holding pilot or controller.
 */
void fly(
  Multirotor & mr, DragEKF & ekf, const Vector3d & w, double duration, double * max_error = nullptr)
{
  for (double t = 0; t < duration; t += dt)
  {
    const double cos_tilt = (mr.q * Vector3d::UnitZ()).z();
    const double vertical_velocity = (mr.q * mr.v).z();
    const auto [gyro, accel] = mr.step(w, (g - 2 * vertical_velocity) / std::max(cos_tilt, 0.5));
    ekf.update(gyro, accel, dt);
    if (max_error)
    {
      *max_error = std::max(*max_error, tilt_error(mr.q, ekf.orientation()));
    }
  }
}

void take_off(Multirotor & mr, DragEKF & ekf)
{
  mr.on_ground = false;
  for (double t = 0; t < 0.5; t += dt)
  {
    const auto [gyro, accel] = mr.step(Vector3d::Zero(), g + 1.5);
    ekf.update(gyro, accel, dt);
  }
  ASSERT_TRUE(ekf.in_air());
}

}  // namespace

TEST(DragEKF, AlignsOnSlopedGroundAndEstimatesGyroBias)
{
  Multirotor mr;
  mr.q = rpy(10 * deg, -5 * deg, 0);
  mr.gyro_bias = Vector3d(0.3, -0.3, 0.2) * deg;

  DragEKF ekf;
  fly(mr, ekf, Vector3d::Zero(), 20);

  EXPECT_TRUE(ekf.initialised());
  EXPECT_FALSE(ekf.in_air());
  EXPECT_LT(tilt_error(mr.q, ekf.orientation()), 0.1 * deg);
  EXPECT_LT((ekf.gyro_bias() - mr.gyro_bias).norm(), 0.01 * deg);
  EXPECT_LT(ekf.velocity().norm(), 0.01);
}

TEST(DragEKF, TracksSustainedTiltInFlight)
{
  // An estimator that uses the accelerometer as a gravity reference converges to 'level' under a
  // sustained tilt, since the specific force of thrust and drag is not aligned with gravity
  // until the drag balances the tilted thrust.
  Multirotor mr;
  // known drag coefficients (online estimation: EstimatesDragCoefficientsOnline)
  DragEKF::Parameters p;
  p.drag_x = mr.drag.x();
  p.drag_y = mr.drag.y();
  p.estimate_drag = false;
  DragEKF ekf(p);
  fly(mr, ekf, Vector3d::Zero(), 2);
  take_off(mr, ekf);

  double max_error = 0;
  // roll to 20° within 1 s, hold for 10 s, pitch to -20° within 1 s, hold for 10 s
  fly(mr, ekf, Vector3d(20 * deg, 0, 0), 1, &max_error);
  fly(mr, ekf, Vector3d::Zero(), 10, &max_error);
  fly(mr, ekf, Vector3d(-20 * deg, -20 * deg, 0), 1, &max_error);
  fly(mr, ekf, Vector3d::Zero(), 10, &max_error);

  EXPECT_LT(max_error, 0.5 * deg);
  // the velocity relative to the air is observable through the drag
  EXPECT_LT((ekf.velocity() - mr.v).head<2>().norm(), 0.1);
}

TEST(DragEKF, CorrectsTiltErrorAndGyroBiasChangeInFlight)
{
  Multirotor mr;
  DragEKF ekf;
  fly(mr, ekf, Vector3d::Zero(), 2);
  take_off(mr, ekf);

  // gyroscope bias changes after take-off (e.g. temperature), unknown to the filter
  mr.gyro_bias = Vector3d(0.5, -0.5, 0) * deg;

  // manoeuvre: alternating tilts and yaw rotation; the bias is only observable through the drag,
  // which makes the convergence slow (tens of seconds) but keeps the tilt error bounded
  double max_error = 0;
  for (int i = 0; i < 16; i++)
  {
    fly(mr, ekf, Vector3d((i % 2 ? -15 : 15) * deg, 10 * deg, 30 * deg), 1, &max_error);
    fly(mr, ekf, Vector3d::Zero(), 4, &max_error);
  }

  EXPECT_LT(max_error, 4 * deg);
  EXPECT_LT(tilt_error(mr.q, ekf.orientation()), 0.5 * deg);
  EXPECT_LT((ekf.gyro_bias() - mr.gyro_bias).head<2>().norm(), 0.15 * deg);
}

TEST(DragEKF, EstimatesDragCoefficientsOnline)
{
  // the vehicle's drag differs from the generic initial value
  Multirotor mr;
  DragEKF::Parameters p;
  p.drag_x = 0.15;
  p.drag_y = 0.15;
  p.estimate_drag = true;
  DragEKF ekf(p);
  fly(mr, ekf, Vector3d::Zero(), 2);
  take_off(mr, ekf);

  double max_error = 0;
  for (int i = 0; i < 12; i++)
  {
    fly(mr, ekf, Vector3d((i % 2 ? -15 : 15) * deg, (i % 3 - 1) * 10 * deg, 30 * deg), 1);
    fly(mr, ekf, Vector3d::Zero(), 4, i >= 6 ? &max_error : nullptr);
  }

  EXPECT_NEAR(ekf.drag().x(), mr.drag.x(), 0.25 * mr.drag.x());
  EXPECT_NEAR(ekf.drag().y(), mr.drag.y(), 0.25 * mr.drag.y());
  EXPECT_LT(max_error, 1 * deg);
}

TEST(DragEKF, WithoutDragFusionKeepsTheAttitudeFromTheGyroscope)
{
  Multirotor mr;
  DragEKF::Parameters p;
  p.drag_x = 0;
  p.drag_y = 0;
  p.estimate_drag = false;
  DragEKF ekf(p);
  fly(mr, ekf, Vector3d::Zero(), 2);
  take_off(mr, ekf);

  double max_error = 0;
  fly(mr, ekf, Vector3d(20 * deg, 0, 0), 1, &max_error);
  fly(mr, ekf, Vector3d::Zero(), 10, &max_error);

  EXPECT_LT(max_error, 0.2 * deg);
  EXPECT_EQ(ekf.drag(), Eigen::Vector2d::Zero());
}

TEST(DragEKF, StableInFreeFall)
{
  Multirotor mr;
  DragEKF ekf;
  fly(mr, ekf, Vector3d::Zero(), 2);
  take_off(mr, ekf);

  double max_error = 0;
  for (double t = 0; t < 3; t += dt)
  {
    const auto [gyro, accel] = mr.step(Vector3d::Zero(), 0);
    ekf.update(gyro, accel, dt);
    max_error = std::max(max_error, tilt_error(mr.q, ekf.orientation()));
  }

  EXPECT_TRUE(ekf.orientation().coeffs().allFinite());
  EXPECT_LT(max_error, 0.5 * deg);
}

TEST(DragEKF, DetectsTakeOff)
{
  Multirotor mr;
  DragEKF ekf;
  fly(mr, ekf, Vector3d::Zero(), 5);
  EXPECT_FALSE(ekf.in_air());
  take_off(mr, ekf);
  EXPECT_TRUE(ekf.in_air());
}

TEST(DragEKF, IgnoresInvalidSamples)
{
  DragEKF ekf;
  ekf.update(Vector3d::Constant(NAN), Vector3d(0, 0, g), dt);
  ekf.update(Vector3d::Zero(), Vector3d(0, 0, g), -dt);
  ekf.update(Vector3d::Zero(), Vector3d(0, 0, g), 0);
  EXPECT_FALSE(ekf.initialised());
  EXPECT_TRUE(ekf.orientation().coeffs().allFinite());
}
