// Helpers to convert pilot stick inputs into smooth setpoints.

#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>

namespace uav::flight_mode::shaping
{

// Map a stick deflection in [-1, 1] to [-1, 1] with a centred deadzone and a cubic expo curve.
// The output is continuous at the edge of the deadzone. 'expo' blends between a linear (0) and a
// cubic (1) response, which gives a finer resolution around the centre.
inline double shape_stick(const double stick, const double deadzone, const double expo)
{
  const double magnitude =
    std::max(std::abs(std::clamp(stick, -1., 1.)) - deadzone, 0.) / (1 - deadzone);
  return std::copysign((1 - expo) * magnitude + expo * magnitude * magnitude * magnitude, stick);
}

// Scale a vector to a maximum norm.
template <typename Derived>
void limit_norm(Eigen::MatrixBase<Derived> & vector, const double max)
{
  const double norm = vector.norm();
  if (norm > max)
  {
    vector *= max / norm;
  }
}

// Velocity setpoint that follows a (stepwise changing) desired velocity with limited acceleration
// and jerk. The acceleration is proportional to the velocity error near the desired velocity. Its
// gain is chosen such that the acceleration decays within the jerk limit and the velocity
// approaches the desired velocity without overshoot.
template <int N>
class VelocityShaper
{
public:
  using Vector = Eigen::Matrix<double, N, 1>;

  void reset(const Vector & initial_velocity)
  {
    velocity = initial_velocity;
    acceleration.setZero();
  }

  void update(
    const Vector & desired_velocity, const double max_acceleration, const double max_jerk,
    const double dt)
  {
    const double gain = 0.8 * max_jerk / max_acceleration;

    Vector desired_acceleration = gain * (desired_velocity - velocity);
    limit_norm(desired_acceleration, max_acceleration);

    Vector acceleration_change = desired_acceleration - acceleration;
    limit_norm(acceleration_change, max_jerk * dt);

    acceleration += acceleration_change;
    velocity += acceleration * dt;
  }

  const Vector & get_velocity() const { return velocity; }

  const Vector & get_acceleration() const { return acceleration; }

private:
  Vector velocity = Vector::Zero();
  Vector acceleration = Vector::Zero();
};

}  // namespace uav::flight_mode::shaping
