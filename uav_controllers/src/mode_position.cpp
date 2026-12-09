// RC flight mode for the position controller ('uav/controllers/PositionPID').
//
// The sticks command velocities and a yaw rate:
//   pitch stick:    forward / backward (heading frame)
//   roll stick:     right / left (heading frame)
//   throttle stick: climb / descend (centred: hold altitude)
//   yaw stick:      yaw rate
//
// The horizontal and vertical velocity setpoints follow the sticks with limited acceleration and
// jerk. When a stick is centred, the velocity setpoint decays to zero, the vehicle is braked and
// the position is locked once the vehicle has stopped. On activation, the vehicle is braked and
// its position locked.
//
// Command interfaces (reference interfaces of the position controller):
//   <position_controller_name>/{position,velocity,acceleration}.{x,y,z}, yaw, yaw_rate
//
// State interfaces:
//   rc/channel/<id> (roll, pitch, yaw, throttle)
//   <position_sensor_name>/position.{x,y,z}
//   <orientation_sensor_name>/orientation.{x,y,z,w}
//   <position_controller_name>/velocity_estimate.{x,y,z}

#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <controller_interface/controller_interface.hpp>
#include <limits>
#include <numbers>
#include <pluginlib/class_list_macros.hpp>
#include <uav_controllers/mode_position_parameters.hpp>
#include "setpoint_shaping.hpp"

namespace uav::flight_mode::position
{

static constexpr double nan = std::numeric_limits<double>::quiet_NaN();

// Velocity setpoint and position lock of a group of axes (horizontal or vertical).
template <int N>
class AxisGroup
{
public:
  using Vector = Eigen::Matrix<double, N, 1>;

  struct Limits
  {
    double max_acceleration = 0;
    double max_jerk = 0;
    // the position is locked after the speed was below 'lock_speed' for 'lock_delay'
    double lock_speed = 0;
    double lock_delay = 0;
  };

  struct Setpoint
  {
    Vector position = Vector::Constant(nan);
    Vector velocity = Vector::Constant(nan);
    Vector acceleration = Vector::Constant(nan);
  };

  // brake and lock the position
  void brake()
  {
    phase = Phase::braking;
    time_stopped = 0;
  }

  Setpoint update(
    const Vector & desired_velocity, const bool stick_active, const Vector & position,
    const Vector & velocity, const Limits & limits, const double dt)
  {
    if (stick_active && phase != Phase::moving)
    {
      // continue from the current velocity
      phase = Phase::moving;
      shaper.reset(velocity.allFinite() ? velocity : Vector::Zero());
    }

    Setpoint setpoint;

    if (phase == Phase::moving)
    {
      shaper.update(desired_velocity, limits.max_acceleration, limits.max_jerk, dt);

      if (!stick_active && shaper.get_velocity().norm() < stopped_speed)
      {
        brake();
      }
      else
      {
        setpoint.velocity = shaper.get_velocity();
        setpoint.acceleration = shaper.get_acceleration();
        return setpoint;
      }
    }

    if (phase == Phase::braking)
    {
      // a NaN velocity never counts as stopped
      time_stopped = (velocity.norm() < limits.lock_speed) ? time_stopped + dt : 0;

      if (time_stopped >= limits.lock_delay && position.allFinite())
      {
        phase = Phase::locked;
        locked_position = position;
      }
      else
      {
        setpoint.velocity.setZero();
        return setpoint;
      }
    }

    setpoint.position = locked_position;
    setpoint.velocity.setZero();
    return setpoint;
  }

private:
  enum class Phase
  {
    moving,
    braking,
    locked,
  };

  // velocity setpoint below which the shaped setpoint is considered to have stopped
  static constexpr double stopped_speed = 0.01;

  Phase phase = Phase::braking;
  double time_stopped = 0;
  Vector locked_position = Vector::Constant(nan);
  shaping::VelocityShaper<N> shaper;
};

class PositionFlightMode : public controller_interface::ControllerInterface
{
public:
  controller_interface::InterfaceConfiguration command_interface_configuration() const override
  {
    std::vector<std::string> interface_names;
    for (const std::string_view & name : reference_names)
    {
      interface_names.push_back(position_controller_name + "/" + std::string{name});
    }
    return {controller_interface::interface_configuration_type::INDIVIDUAL, interface_names};
  }

  controller_interface::InterfaceConfiguration state_interface_configuration() const override
  {
    std::vector<std::string> interface_names;
    for (const int64_t channel_id : rpyt_channels)
    {
      interface_names.push_back("rc/channel/" + std::to_string(channel_id));
    }
    for (const std::string_view name : {"position.x", "position.y", "position.z"})
    {
      interface_names.push_back(position_sensor_name + "/" + std::string{name});
    }
    for (const std::string_view name :
         {"orientation.x", "orientation.y", "orientation.z", "orientation.w"})
    {
      interface_names.push_back(orientation_sensor_name + "/" + std::string{name});
    }
    for (const std::string_view name :
         {"velocity_estimate.x", "velocity_estimate.y", "velocity_estimate.z"})
    {
      interface_names.push_back(position_controller_name + "/" + std::string{name});
    }
    return {controller_interface::interface_configuration_type::INDIVIDUAL, interface_names};
  }

  controller_interface::CallbackReturn on_init() override
  {
    param_listener = std::make_shared<ParamListener>(get_node());
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    params = param_listener->get_params();

    position_controller_name = params.position_controller_name;
    position_sensor_name = params.position_sensor_name;
    orientation_sensor_name = params.orientation_sensor_name;
    rpyt_channels = params.rpyt_channels;

    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    // stop and hold the position
    horizontal.brake();
    vertical.brake();
    yaw_rate = 0;

    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::return_type update(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & period) override
  {
    if (param_listener->is_old(params))
    {
      params = param_listener->get_params();
    }

    double dt = period.seconds();
    if (!(dt > 0))
    {
      dt = 1. / get_update_rate();
    }

    // sticks in [-1, 1], centred if not available
    const auto stick = [this](const std::size_t i)
    {
      const double value = state_interfaces_[i].get_optional().value_or(nan);
      const double centred =
        std::isfinite(value) ? (value - rc_min) / (rc_max - rc_min) * 2 - 1 : 0;
      return shaping::shape_stick(centred, params.stick.deadzone, params.stick.expo);
    };
    const double roll = stick(0);
    const double pitch = stick(1);
    const double yaw = stick(2);
    const double throttle = stick(3);

    const std::size_t i_sensor = rpyt_channels.size();
    const auto state = [this](const std::size_t i)
    { return state_interfaces_[i].get_optional().value_or(nan); };
    const Eigen::Vector3d position{state(i_sensor + 0), state(i_sensor + 1), state(i_sensor + 2)};
    const Eigen::Quaterniond orientation{
      state(i_sensor + 6), state(i_sensor + 3), state(i_sensor + 4), state(i_sensor + 5)};
    const Eigen::Vector3d velocity{state(i_sensor + 7), state(i_sensor + 8), state(i_sensor + 9)};

    // horizontal: stick deflection in the heading frame (forward, left), rotated into the world
    // frame; without a valid heading, the vehicle is held in place
    const double heading = std::atan2(
      2 * (orientation.w() * orientation.z() + orientation.x() * orientation.y()),
      1 - 2 * (orientation.y() * orientation.y() + orientation.z() * orientation.z()));
    Eigen::Vector2d stick_horizontal{pitch, -roll};
    shaping::limit_norm(stick_horizontal, 1);
    const bool horizontal_active = !stick_horizontal.isZero() && std::isfinite(heading);
    Eigen::Vector2d velocity_horizontal = Eigen::Vector2d::Zero();
    if (horizontal_active)
    {
      velocity_horizontal =
        Eigen::Rotation2Dd{heading} * stick_horizontal * params.horizontal.max_speed;
    }

    const AxisGroup<2>::Setpoint setpoint_horizontal = horizontal.update(
      velocity_horizontal, horizontal_active, position.head<2>(), velocity.head<2>(),
      {params.horizontal.max_acceleration, params.horizontal.max_jerk, params.lock.speed,
       params.lock.delay},
      dt);

    // vertical: centred throttle holds the altitude
    const Eigen::Matrix<double, 1, 1> velocity_vertical{
      throttle * (throttle > 0 ? params.vertical.max_speed_up : params.vertical.max_speed_down)};

    const AxisGroup<1>::Setpoint setpoint_vertical = vertical.update(
      velocity_vertical, throttle != 0, position.tail<1>(), velocity.tail<1>(),
      {params.vertical.max_acceleration, params.vertical.max_jerk, params.lock.speed,
       params.lock.delay},
      dt);

    // yaw: the yaw stick commands a smoothed yaw rate, which the position controller integrates
    const double yaw_rate_desired = -yaw * params.yaw.max_rate * std::numbers::pi / 180;
    yaw_rate += (yaw_rate_desired - yaw_rate) * dt / (params.yaw.time_constant + dt);

    const std::array<double, reference_names.size()> reference = {
      setpoint_horizontal.position.x(),
      setpoint_horizontal.position.y(),
      setpoint_vertical.position.x(),
      setpoint_horizontal.velocity.x(),
      setpoint_horizontal.velocity.y(),
      setpoint_vertical.velocity.x(),
      setpoint_horizontal.acceleration.x(),
      setpoint_horizontal.acceleration.y(),
      setpoint_vertical.acceleration.x(),
      nan,  // yaw
      yaw_rate,
    };

    bool status_ok = true;
    for (std::size_t i = 0; i < reference.size(); i++)
    {
      status_ok &= command_interfaces_[i].set_value(reference[i]);
    }

    return controller_interface::return_type(!status_ok);
  }

private:
  static constexpr std::array<std::string_view, 11> reference_names = {
    "position.x",     "position.y",     "position.z",     "velocity.x", "velocity.y", "velocity.z",
    "acceleration.x", "acceleration.y", "acceleration.z", "yaw",        "yaw_rate",
  };

  static constexpr double rc_min = 0;
  static constexpr double rc_max = 1;

  std::shared_ptr<ParamListener> param_listener;
  Params params;

  std::string position_controller_name;
  std::string position_sensor_name;
  std::string orientation_sensor_name;
  std::vector<int64_t> rpyt_channels;

  AxisGroup<2> horizontal;
  AxisGroup<1> vertical;
  double yaw_rate = 0;
};

}  // namespace uav::flight_mode::position

PLUGINLIB_EXPORT_CLASS(
  uav::flight_mode::position::PositionFlightMode, controller_interface::ControllerInterface)
