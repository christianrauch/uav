#pragma once

// Cascaded position controller for multirotors.
//
// Frames: world ENU (z up), body FLU (z along the rotor thrust).
//
// Structure:
//   position error --P--> velocity target --PID--> acceleration target --> thrust vector -->
//   attitude
//
// Every component of the reference (position, velocity, acceleration) may be NaN, which means that
// it is not controlled. Per axis:
//   - position set:      track the position, velocity and acceleration (if set) act as feed-forward
//   - velocity set:      track the velocity, acceleration (if set) acts as feed-forward
//   - acceleration only: open-loop acceleration
// The horizontal axes (x, y) have to be set or unset together.

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>

namespace uav::controllers::position
{

// standard gravity [m/s^2]
inline constexpr double gravity = 9.80665;

inline constexpr double nan = std::numeric_limits<double>::quiet_NaN();

inline Eigen::Vector3d unset() { return Eigen::Vector3d::Constant(nan); }

inline bool is_set(const double value) { return std::isfinite(value); }

template <typename Derived>
inline bool is_set(const Eigen::MatrixBase<Derived> & value)
{
  return value.array().isFinite().all();
}

// value if set, otherwise the fallback
inline double value_or(const double value, const double fallback)
{
  return is_set(value) ? value : fallback;
}

// wrap an angle to [-pi, pi]
inline double wrap_angle(const double angle) { return std::remainder(angle, 2 * std::numbers::pi); }

// heading of the body x-axis in the world XY plane
inline double heading(const Eigen::Quaterniond & q)
{
  const Eigen::Vector3d x = q * Eigen::Vector3d::UnitX();
  return std::atan2(x.y(), x.x());
}

// Orientation (body to world) with the body z-axis along 'thrust_direction' and the body x-axis
// pointing towards the 'yaw' heading, i.e. the projection of the body x-axis onto the world XY
// plane is parallel to the heading direction.
inline Eigen::Quaterniond attitude_from_thrust_and_yaw(
  const Eigen::Vector3d & thrust_direction, const double yaw)
{
  const Eigen::Vector3d z_body = (thrust_direction.squaredNorm() > 0)
                                   ? Eigen::Vector3d{thrust_direction.normalized()}
                                   : Eigen::Vector3d::UnitZ();

  // The body x-axis lies in the vertical plane through the heading direction, which is the plane
  // orthogonal to the horizontal axis 'lateral' (heading rotated by +90 deg).
  const Eigen::Vector3d lateral{-std::sin(yaw), std::cos(yaw), 0};
  Eigen::Vector3d x_body = lateral.cross(z_body);

  if (x_body.squaredNorm() < 1e-12)
  {
    // thrust along the lateral axis, the heading direction is orthogonal to it
    x_body = Eigen::Vector3d{std::cos(yaw), std::sin(yaw), 0};
  }
  x_body.normalize();

  Eigen::Matrix3d R;
  R.col(0) = x_body;
  R.col(1) = z_body.cross(x_body);
  R.col(2) = z_body;
  return Eigen::Quaterniond{R}.normalized();
}

// Limit the angle between 'direction' (unit vector) and the world z-axis to 'max_tilt' by rotating
// it towards the z-axis within the vertical plane through 'direction'.
inline Eigen::Vector3d limit_tilt(const Eigen::Vector3d & direction, const double max_tilt)
{
  const double tilt = std::acos(std::clamp(direction.z(), -1.0, 1.0));
  if (tilt <= max_tilt)
  {
    return direction;
  }

  const Eigen::Vector2d horizontal = direction.head<2>();
  const Eigen::Vector2d horizontal_unit = (horizontal.squaredNorm() > 0)
                                            ? Eigen::Vector2d{horizontal.normalized()}
                                            : Eigen::Vector2d::UnitX();

  Eigen::Vector3d limited;
  limited.head<2>() = std::sin(max_tilt) * horizontal_unit;
  limited.z() = std::cos(max_tilt);
  return limited;
}

// Sum of 'priority' and 'secondary' limited to the magnitude 'max'. The vector 'priority' is kept
// as far as possible and only the remaining magnitude is used for 'secondary'.
inline Eigen::Vector2d limit_magnitude_prioritised(
  const Eigen::Vector2d & priority, const Eigen::Vector2d & secondary, const double max)
{
  const Eigen::Vector2d sum = priority + secondary;
  if (sum.norm() <= max)
  {
    return sum;
  }

  if (priority.norm() >= max)
  {
    return priority.normalized() * max;
  }

  // find the scale s in [0, 1] of 'secondary' with |priority + s * secondary| = max:
  // s^2 |b|^2 + 2 s (a.b) + |a|^2 - max^2 = 0
  const double a = secondary.squaredNorm();
  const double b = priority.dot(secondary);
  const double c = priority.squaredNorm() - max * max;  // < 0
  const double s = (-b + std::sqrt(b * b - a * c)) / a;
  return priority + std::clamp(s, 0.0, 1.0) * secondary;
}

class CascadedPositionController
{
public:
  struct Config
  {
    // proportional gain of the position loop [1/s]
    Eigen::Vector3d position_p = Eigen::Vector3d::Zero();
    // velocity loop gains: P [1/s], I [1/s^2], D [1] (acceleration per velocity error)
    Eigen::Vector3d velocity_p = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity_i = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity_d = Eigen::Vector3d::Zero();

    // velocity target limits [m/s]
    double max_speed_horizontal = 0;
    double max_speed_up = 0;
    double max_speed_down = 0;

    // maximum angle between the thrust and the world z-axis [rad]
    double max_tilt = 0;

    // normalised collective thrust
    double hover_thrust = 0.5;
    double min_thrust = 0;
    double max_thrust = 1;
    // horizontal thrust that is reserved when the vertical thrust saturates
    double horizontal_thrust_reserve = 0;

    // use the vertical acceleration target for the tilt computation
    bool tilt_from_vertical_acceleration = false;
  };

  struct Reference
  {
    Eigen::Vector3d position = unset();      // [m]
    Eigen::Vector3d velocity = unset();      // [m/s]
    Eigen::Vector3d acceleration = unset();  // [m/s^2]
    double yaw = nan;                        // [rad], unset: keep the current heading
  };

  struct Estimate
  {
    Eigen::Vector3d position = unset();      // [m]
    Eigen::Vector3d velocity = unset();      // [m/s]
    Eigen::Vector3d acceleration = unset();  // [m/s^2], derivative of the velocity estimate
    double yaw = nan;                        // [rad]
  };

  struct Output
  {
    Eigen::Vector3d velocity_target;      // [m/s], unset for acceleration-only axes
    Eigen::Vector3d acceleration_target;  // [m/s^2]
    Eigen::Vector3d thrust;               // normalised thrust vector in the world frame
    Eigen::Quaterniond attitude;          // body to world
    double yaw;                           // [rad]
  };

  void configure(const Config & config)
  {
    const double hover_thrust_prev = this->config.hover_thrust;
    this->config = config;
    this->config.min_thrust = std::max(config.min_thrust, min_thrust_for_attitude);

    if (configured && config.hover_thrust != hover_thrust_prev)
    {
      // Keep the thrust unchanged at the moment of the change, the integrator then continues from
      // the adjusted value. The thrust along z is proportional to (a_z + g) * hover_thrust.
      const double a_z = acceleration_target_prev;
      integral.z() += (a_z + gravity) * hover_thrust_prev / config.hover_thrust - gravity - a_z;
    }

    configured = true;
  }

  const Config & get_config() const { return config; }

  void reset()
  {
    integral.setZero();
    acceleration_target_prev = 0;
  }

  void reset_horizontal_integral() { integral.head<2>().setZero(); }

  // integral term of the velocity loop [m/s^2]
  const Eigen::Vector3d & get_integral() const { return integral; }

  // Check that the reference is complete and that all states required to track it are known.
  static bool is_feasible(const Reference & ref, const Estimate & est)
  {
    for (Eigen::Index i = 0; i < 3; i++)
    {
      const bool p = is_set(ref.position[i]);
      const bool v = is_set(ref.velocity[i]);
      const bool a = is_set(ref.acceleration[i]);

      if (!p && !v && !a)
      {
        return false;
      }

      if (p && !is_set(est.position[i]))
      {
        return false;
      }

      if ((p || v) && !(is_set(est.velocity[i]) && is_set(est.acceleration[i])))
      {
        return false;
      }
    }

    // horizontal references are set in pairs
    for (const Eigen::Vector3d * v : {&ref.position, &ref.velocity, &ref.acceleration})
    {
      if (is_set((*v)[0]) != is_set((*v)[1]))
      {
        return false;
      }
    }

    return true;
  }

  // Compute the thrust and attitude. Returns nothing if the reference cannot be tracked.
  std::optional<Output> compute(const Reference & ref, const Estimate & est, const double dt)
  {
    if (!is_feasible(ref, est))
    {
      return std::nullopt;
    }

    Output out;
    out.velocity_target = velocity_target(ref, est);

    const Eigen::Vector3d velocity_error = out.velocity_target - est.velocity;
    out.acceleration_target = acceleration_target(ref, est, out.velocity_target);

    const ThrustAllocation thrust = allocate_thrust(out.acceleration_target);
    out.thrust = thrust.vector;

    update_integral(velocity_error, out.acceleration_target, thrust, dt);
    acceleration_target_prev = out.acceleration_target.z();

    out.yaw = value_or(ref.yaw, est.yaw);
    out.attitude = attitude_from_thrust_and_yaw(out.thrust, value_or(out.yaw, 0));

    if (!is_set(out.thrust) || !is_set(out.attitude.coeffs()))
    {
      return std::nullopt;
    }

    return out;
  }

private:
  struct ThrustAllocation
  {
    Eigen::Vector3d vector;
    bool vertical_saturated_low = false;
    bool vertical_saturated_high = false;
  };

  // outer loop: position error to velocity target, per axis
  Eigen::Vector3d velocity_target(const Reference & ref, const Estimate & est) const
  {
    // position correction, zero for axes without position reference
    Eigen::Vector3d correction = Eigen::Vector3d::Zero();
    // velocity feed-forward, zero for axes without velocity reference
    Eigen::Vector3d feed_forward = Eigen::Vector3d::Zero();
    Eigen::Vector3d target = unset();

    for (Eigen::Index i = 0; i < 3; i++)
    {
      if (is_set(ref.position[i]))
      {
        correction[i] = config.position_p[i] * (ref.position[i] - est.position[i]);
      }
      if (is_set(ref.velocity[i]))
      {
        feed_forward[i] = ref.velocity[i];
      }
      if (is_set(ref.position[i]) || is_set(ref.velocity[i]))
      {
        target[i] = correction[i] + feed_forward[i];
      }
    }

    // horizontal speed limit: the position correction has priority over the feed-forward
    if (is_set(target.head<2>()))
    {
      target.head<2>() = limit_magnitude_prioritised(
        correction.head<2>(), feed_forward.head<2>(), config.max_speed_horizontal);
    }

    if (is_set(target.z()))
    {
      target.z() = std::clamp(target.z(), -config.max_speed_down, config.max_speed_up);
    }

    return target;
  }

  // inner loop: velocity error to acceleration target, per axis
  Eigen::Vector3d acceleration_target(
    const Reference & ref, const Estimate & est, const Eigen::Vector3d & velocity_target) const
  {
    Eigen::Vector3d target;

    for (Eigen::Index i = 0; i < 3; i++)
    {
      if (is_set(velocity_target[i]))
      {
        // PID with the derivative on the measurement
        target[i] = value_or(ref.acceleration[i], 0) +
                    config.velocity_p[i] * (velocity_target[i] - est.velocity[i]) + integral[i] -
                    config.velocity_d[i] * est.acceleration[i];
      }
      else
      {
        // open-loop acceleration
        target[i] = ref.acceleration[i];
      }
    }

    return target;
  }

  // acceleration target to a normalised thrust vector
  ThrustAllocation allocate_thrust(const Eigen::Vector3d & acceleration) const
  {
    ThrustAllocation thrust;

    // The thrust has to compensate gravity and produce the horizontal acceleration. By default,
    // the tilt only depends on the horizontal acceleration so that vertical manoeuvres do not
    // change the horizontal response.
    const double vertical =
      gravity + (config.tilt_from_vertical_acceleration ? acceleration.z() : 0);
    const Eigen::Vector3d direction = limit_tilt(
      Eigen::Vector3d{acceleration.x(), acceleration.y(), vertical}.normalized(), config.max_tilt);

    // vertical thrust from the vertical acceleration, the hover thrust balances gravity
    const double thrust_z = config.hover_thrust * (1 + acceleration.z() / gravity);
    // collective thrust along the tilted direction that produces this vertical thrust
    double collective = thrust_z / direction.z();

    if (collective <= config.min_thrust)
    {
      collective = config.min_thrust;
      thrust.vertical_saturated_low = true;
    }

    thrust.vector = collective * direction;

    // Saturation: The vertical thrust has priority, but up to 'horizontal_thrust_reserve' of
    // horizontal thrust remain available. The rest of the horizontal thrust is reduced.
    const double max_squared = config.max_thrust * config.max_thrust;
    const double horizontal = thrust.vector.head<2>().norm();
    const double reserve = std::min(horizontal, config.horizontal_thrust_reserve);
    const double max_vertical = std::sqrt(std::max(max_squared - reserve * reserve, 0.0));

    if (thrust.vector.z() >= max_vertical)
    {
      thrust.vector.z() = max_vertical;
      thrust.vertical_saturated_high = true;
    }

    const double max_horizontal =
      std::sqrt(std::max(max_squared - thrust.vector.z() * thrust.vector.z(), 0.0));
    if (horizontal > max_horizontal)
    {
      thrust.vector.head<2>() *= max_horizontal / horizontal;
    }

    return thrust;
  }

  void update_integral(
    Eigen::Vector3d velocity_error, const Eigen::Vector3d & acceleration_target,
    const ThrustAllocation & thrust, const double dt)
  {
    const bool horizontal_tracked = is_set(velocity_error.head<2>());

    // integrate only axes that track a velocity
    for (Eigen::Index i = 0; i < 3; i++)
    {
      if (!is_set(velocity_error[i]))
      {
        velocity_error[i] = 0;
      }
    }

    // vertical: conditional integration, stop integrating towards a saturated thrust
    if (
      (thrust.vertical_saturated_low && velocity_error.z() < 0) ||
      (thrust.vertical_saturated_high && velocity_error.z() > 0))
    {
      velocity_error.z() = 0;
    }

    Eigen::Vector3d integral_rate = config.velocity_i.cwiseProduct(velocity_error);

    // Horizontal: back-calculation. When the thrust cannot produce the horizontal acceleration
    // target, the difference drives the integral towards the achievable acceleration. The tracking
    // time constant is half of the integral time (P / I).
    const Eigen::Vector2d achievable = thrust.vector.head<2>() * (gravity / config.hover_thrust);
    const Eigen::Vector2d excess = acceleration_target.head<2>() - achievable;
    if (
      horizontal_tracked && is_set(excess) &&
      acceleration_target.head<2>().norm() > achievable.norm() && config.velocity_i.x() > 0)
    {
      const double tracking_time_constant = config.velocity_p.x() / (2 * config.velocity_i.x());
      if (std::isfinite(tracking_time_constant) && tracking_time_constant > 0)
      {
        integral_rate.head<2>() -= excess / tracking_time_constant;
      }
    }

    integral += integral_rate * dt;

    // the vertical integral is limited to the range that the hover thrust can compensate
    integral.z() = std::clamp(integral.z(), -gravity, gravity);
  }

  // minimum thrust such that the thrust direction (and hence the attitude) is always defined
  static constexpr double min_thrust_for_attitude = 1e-3;

  Config config;
  bool configured = false;
  Eigen::Vector3d integral = Eigen::Vector3d::Zero();
  double acceleration_target_prev = 0;
};

// First-order low-pass filter: y += k * (u - y)
template <typename T>
class LowPassFilter
{
public:
  explicit LowPassFilter(const T & initial) : state{initial} {}

  // filter gain from the cutoff frequency [Hz], no filtering for a non-positive cutoff or above
  // the Nyquist frequency
  static double gain(const double dt, const double cutoff)
  {
    if (!(cutoff > 0) || !(dt > 0) || cutoff >= 0.5 / dt)
    {
      return 1;
    }
    const double time_constant = 1 / (2 * std::numbers::pi * cutoff);
    return dt / (dt + time_constant);
  }

  const T & update(const T & input, const double k)
  {
    state = state + k * (input - state);
    return state;
  }

  void reset(const T & value) { state = value; }

  const T & get() const { return state; }

private:
  T state;
};

}  // namespace uav::controllers::position
