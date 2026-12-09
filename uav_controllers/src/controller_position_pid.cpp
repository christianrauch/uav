// Position controller for multirotors (see 'position_controller.hpp').
//
// Reference interfaces (world frame, ENU), each component may be NaN (= not controlled):
//   position.{x,y,z}      [m]
//   velocity.{x,y,z}      [m/s]    (feed-forward if the position is set)
//   acceleration.{x,y,z}  [m/s^2]  (feed-forward if the velocity or position is set)
//   yaw                   [rad]
//   yaw_rate              [rad/s]  (integrated into the yaw target if 'yaw' is NaN)
//
// Exported state interfaces (e.g. for flight modes):
//   velocity_estimate.{x,y,z}  [m/s]  estimated velocity
//   velocity_target.{x,y,z}    [m/s]  velocity target of the position loop
//
// State interfaces:
//   <position_sensor_name>/position.{x,y,z}           [m]  (world frame)
//   <orientation_sensor_name>/orientation.{x,y,z,w}       (heading for the yaw target)
//
// Command interfaces:
//   <attitude_controller_name>/orientation.{x,y,z,w}
//   <mixer>/thrust

#include <Eigen/Geometry>
#include <controller_interface/chainable_controller_interface.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <realtime_tools/realtime_thread_safe_box.hpp>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory_point.hpp>
#include <uav_controllers/controller_position_pid_parameters.hpp>
#include "position_controller.hpp"

namespace uav::controllers::position
{

using Controller = CascadedPositionController;

// Estimates the velocity and acceleration by differentiating the position and low-pass filtering.
class VelocityEstimator
{
public:
  struct Config
  {
    double velocity_cutoff = 0;      // [Hz]
    double acceleration_cutoff = 0;  // [Hz]
    double stationary_timeout = 0;   // [s]
  };

  void configure(const Config & config) { this->config = config; }

  void reset()
  {
    position_prev = unset();
    time_since_change = 0;
    velocity.reset(Eigen::Vector3d::Zero());
    acceleration.reset(Eigen::Vector3d::Zero());
  }

  // update with the current position, which may be NaN if unknown
  void update(const Eigen::Vector3d & position, const double dt, Controller::Estimate & estimate)
  {
    time_since_change += dt;

    if (!is_set(position))
    {
      reset();
      estimate.position = estimate.velocity = estimate.acceleration = unset();
      return;
    }

    if (!is_set(position_prev))
    {
      // (re-)start at rest
      reset();
      position_prev = position;
    }
    else if (position != position_prev || time_since_change > config.stationary_timeout)
    {
      // The position source may run at a lower rate than the controller. Differentiate over the
      // time since the last change. An unchanged position after the timeout is treated as a
      // stationary vehicle.
      const double dt_sample = time_since_change;
      const Eigen::Vector3d velocity_prev = velocity.get();

      velocity.update(
        (position - position_prev) / dt_sample,
        LowPassFilter<Eigen::Vector3d>::gain(dt_sample, config.velocity_cutoff));
      acceleration.update(
        (velocity.get() - velocity_prev) / dt_sample,
        LowPassFilter<Eigen::Vector3d>::gain(dt_sample, config.acceleration_cutoff));

      position_prev = position;
      time_since_change = 0;
    }

    estimate.position = position;
    estimate.velocity = velocity.get();
    estimate.acceleration = acceleration.get();
  }

private:
  Config config;
  Eigen::Vector3d position_prev = unset();
  double time_since_change = 0;
  LowPassFilter<Eigen::Vector3d> velocity{Eigen::Vector3d::Zero()};
  LowPassFilter<Eigen::Vector3d> acceleration{Eigen::Vector3d::Zero()};
};

class PositionPID : public controller_interface::ChainableControllerInterface
{
public:
  controller_interface::InterfaceConfiguration command_interface_configuration() const override
  {
    return {
      controller_interface::interface_configuration_type::INDIVIDUAL,
      {
        attitude_controller_name + "/orientation.x",
        attitude_controller_name + "/orientation.y",
        attitude_controller_name + "/orientation.z",
        attitude_controller_name + "/orientation.w",
        mixer_name + "/thrust",
      }};
  }

  controller_interface::InterfaceConfiguration state_interface_configuration() const override
  {
    return {
      controller_interface::interface_configuration_type::INDIVIDUAL,
      {
        position_sensor_name + "/position.x",
        position_sensor_name + "/position.y",
        position_sensor_name + "/position.z",
        orientation_sensor_name + "/orientation.x",
        orientation_sensor_name + "/orientation.y",
        orientation_sensor_name + "/orientation.z",
        orientation_sensor_name + "/orientation.w",
      }};
  }

  std::vector<hardware_interface::CommandInterface::SharedPtr> on_export_reference_interfaces_list()
    override
  {
    std::vector<hardware_interface::CommandInterface::SharedPtr> interfaces;
    for (const std::string_view & name : reference_names)
    {
      // initialised to NaN (not controlled)
      interfaces.push_back(
        std::make_shared<hardware_interface::CommandInterface>(
          get_node()->get_name(), std::string{name}));
    }
    return interfaces;
  }

  std::vector<hardware_interface::StateInterface::SharedPtr> on_export_state_interfaces_list()
    override
  {
    std::vector<hardware_interface::StateInterface::SharedPtr> interfaces;
    for (const std::string_view & name : exported_state_names)
    {
      interfaces.push_back(
        std::make_shared<hardware_interface::StateInterface>(
          get_node()->get_name(), std::string{name}));
    }
    return interfaces;
  }

  controller_interface::CallbackReturn on_init() override
  {
    param_listener = std::make_shared<ParamListener>(get_node());

    param_listener->setUserCallback(
      [this](const Params & params)
      {
        const Settings settings = to_settings(params);
        settings_box.set(
          [&settings](StampedSettings & stamped)
          {
            stamped.settings = settings;
            stamped.sequence++;
          });
      });

    sub_reference =
      get_node()->create_subscription<trajectory_msgs::msg::MultiDOFJointTrajectoryPoint>(
        "~/reference", 1,
        [this](const trajectory_msgs::msg::MultiDOFJointTrajectoryPoint::SharedPtr msg) -> void
        {
          const Reference reference = to_reference(*msg);
          reference_box.set(
            [&reference](StampedReference & stamped)
            {
              stamped.reference = reference;
              stamped.sequence++;
            });
        });

    return controller_interface::CallbackReturn::SUCCESS;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    const Params params = param_listener->get_params();

    position_sensor_name = params.position_sensor_name;
    orientation_sensor_name = params.orientation_sensor_name;
    attitude_controller_name = params.attitude_controller_name;
    mixer_name = params.mixer;

    for (auto & [name, publisher, rt_publisher, msg] :
         {std::tie(target_topic, pub_target, rt_pub_target, msg_target),
          std::tie(estimate_topic, pub_estimate, rt_pub_estimate, msg_estimate)})
    {
      publisher = get_node()->create_publisher<trajectory_msgs::msg::MultiDOFJointTrajectoryPoint>(
        name, rclcpp::SystemDefaultsQoS());
      rt_publisher = std::make_unique<
        realtime_tools::RealtimePublisher<trajectory_msgs::msg::MultiDOFJointTrajectoryPoint>>(
        publisher);
      // preallocate
      msg.transforms.resize(1);
      msg.velocities.resize(1);
      msg.accelerations.resize(1);
    }

    settings = to_settings(params);
    apply(settings);
    // ignore parameter updates from before the configuration
    settings_sequence = settings_box.get().sequence;

    return controller_interface::CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    // hold the current position and heading

    const Eigen::Vector3d position = read_position();
    const double yaw = read_yaw();

    if (!is_set(position) || !is_set(yaw))
    {
      RCLCPP_ERROR_STREAM(
        get_node()->get_logger(), "Cannot activate without a valid position from '"
                                    << position_sensor_name << "' and orientation from '"
                                    << orientation_sensor_name << "'");
      return controller_interface::CallbackReturn::ERROR;
    }

    estimator.reset();
    controller.reset();

    Reference hold;
    hold.target.position = position;
    hold.target.yaw = yaw;

    // ignore references that have been received before the activation
    reference_sequence = reference_box.get().sequence;

    yaw_target = yaw;
    last_trackable = hold.target;
    time_since_trackable = 0;

    bool ok = write_reference(hold);
    for (const std::size_t i : {0, 1, 2, 3, 4, 5})
    {
      ok &= ordered_exported_state_interfaces_[i]->set_value(0.);
    }

    return ok ? controller_interface::CallbackReturn::SUCCESS
              : controller_interface::CallbackReturn::ERROR;
  }

  controller_interface::return_type update_reference_from_subscribers(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) override
  {
    if (const std::optional<StampedReference> stamped = reference_box.try_get())
    {
      if (stamped->sequence != reference_sequence)
      {
        reference_sequence = stamped->sequence;
        return controller_interface::return_type(!write_reference(stamped->reference));
      }
    }

    return controller_interface::return_type::OK;
  }

  controller_interface::return_type update_and_write_commands(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & period) override
  {
    double dt = period.seconds();
    if (!(dt > 0))
    {
      dt = 1. / get_update_rate();
    }

    // apply parameter updates
    if (const std::optional<StampedSettings> stamped = settings_box.try_get())
    {
      if (stamped->sequence != settings_sequence)
      {
        settings_sequence = stamped->sequence;
        settings = stamped->settings;
        apply(settings);
      }
    }

    Controller::Estimate estimate;
    estimator.update(read_position(), dt, estimate);
    estimate.yaw = read_yaw();

    Reference reference = read_reference();

    // The attitude controller does not take a yaw rate. If only the yaw rate is set, it is
    // integrated into the yaw target.
    if (is_set(reference.target.yaw))
    {
      yaw_target = wrap_angle(reference.target.yaw);
    }
    else if (is_set(reference.yaw_rate))
    {
      yaw_target = wrap_angle(value_or(yaw_target, estimate.yaw) + reference.yaw_rate * dt);
    }
    reference.target.yaw = yaw_target;

    const Controller::Reference & target = reference.target;
    if (!is_set(target.position.head<2>()) && !is_set(target.velocity.head<2>()))
    {
      // the horizontal velocity is not tracked, restart the integral when it is tracked again
      controller.reset_horizontal_integral();
    }

    std::optional<Controller::Output> output = controller.compute(target, estimate, dt);

    if (output)
    {
      last_trackable = target;
      time_since_trackable = 0;
    }
    else
    {
      time_since_trackable += dt;

      // keep the last trackable reference for a short time, e.g. to bridge single invalid samples
      if (time_since_trackable < settings.hold_time)
      {
        output = controller.compute(last_trackable, estimate, dt);
      }

      if (!output)
      {
        const Controller::Reference failsafe = failsafe_reference(estimate);
        RCLCPP_WARN_STREAM_THROTTLE(
          get_node()->get_logger(), *get_node()->get_clock(), 2000,
          "Reference cannot be tracked, failsafe: "
            << (is_set(failsafe.velocity) ? "stop and hold" : "descend"));
        output = controller.compute(failsafe, estimate, dt);
      }
    }

    if (!output)
    {
      RCLCPP_ERROR_STREAM_THROTTLE(
        get_node()->get_logger(), *get_node()->get_clock(), 1000,
        "No valid attitude and thrust command");
      return controller_interface::return_type::ERROR;
    }

    const Eigen::Quaterniond & q = output->attitude;
    const double thrust = output->thrust.norm();

    bool ok = true;
    ok &= command_interfaces_[0].set_value(q.x());
    ok &= command_interfaces_[1].set_value(q.y());
    ok &= command_interfaces_[2].set_value(q.z());
    ok &= command_interfaces_[3].set_value(q.w());
    ok &= command_interfaces_[4].set_value(thrust);

    for (std::size_t i = 0; i < 3; i++)
    {
      ok &= ordered_exported_state_interfaces_[i]->set_value(estimate.velocity[i]);
      ok &= ordered_exported_state_interfaces_[i + 3]->set_value(output->velocity_target[i]);
    }

    publish(target, estimate, *output);

    RCLCPP_DEBUG_STREAM(
      get_node()->get_logger(),
      std::fixed << std::setprecision(3) << "position: " << estimate.position.transpose()
                 << ", velocity: " << estimate.velocity.transpose()
                 << " | velocity target: " << output->velocity_target.transpose()
                 << ", acceleration target: " << output->acceleration_target.transpose()
                 << " -> thrust: " << output->thrust.transpose());

    return controller_interface::return_type(!ok);
  }

private:
  struct Settings
  {
    Controller::Config controller;
    VelocityEstimator::Config estimator;
    double hold_time = 0;
    double descent_speed = 0;
  };

  struct StampedSettings
  {
    Settings settings;
    uint64_t sequence = 0;
  };

  struct Reference
  {
    Controller::Reference target;
    double yaw_rate = nan;
  };

  struct StampedReference
  {
    Reference reference;
    uint64_t sequence = 0;
  };

  static Settings to_settings(const Params & p)
  {
    Settings s;
    Controller::Config & c = s.controller;
    c.position_p = {p.gains.position.xy, p.gains.position.xy, p.gains.position.z};
    c.velocity_p = {p.gains.velocity.xy.p, p.gains.velocity.xy.p, p.gains.velocity.z.p};
    c.velocity_i = {p.gains.velocity.xy.i, p.gains.velocity.xy.i, p.gains.velocity.z.i};
    c.velocity_d = {p.gains.velocity.xy.d, p.gains.velocity.xy.d, p.gains.velocity.z.d};
    c.max_speed_horizontal = p.limits.speed.horizontal;
    c.max_speed_up = p.limits.speed.up;
    c.max_speed_down = p.limits.speed.down;
    c.max_tilt = p.limits.max_tilt * std::numbers::pi / 180;
    c.hover_thrust = p.thrust.hover;
    c.min_thrust = p.thrust.min;
    c.max_thrust = p.thrust.max;
    c.horizontal_thrust_reserve = p.thrust.horizontal_reserve;
    c.tilt_from_vertical_acceleration = p.thrust.tilt_from_vertical_acceleration;
    s.estimator.velocity_cutoff = p.estimator.velocity_cutoff;
    s.estimator.acceleration_cutoff = p.estimator.acceleration_cutoff;
    s.estimator.stationary_timeout = p.estimator.stationary_timeout;
    s.hold_time = p.failsafe.hold_time;
    s.descent_speed = p.failsafe.descent_speed;
    return s;
  }

  void apply(const Settings & s)
  {
    controller.configure(s.controller);
    estimator.configure(s.estimator);
  }

  static Reference to_reference(const trajectory_msgs::msg::MultiDOFJointTrajectoryPoint & msg)
  {
    Reference reference;

    if (!msg.transforms.empty())
    {
      const geometry_msgs::msg::Transform & tf = msg.transforms.front();
      reference.target.position = {tf.translation.x, tf.translation.y, tf.translation.z};

      const Eigen::Quaterniond q{tf.rotation.w, tf.rotation.x, tf.rotation.y, tf.rotation.z};
      if (is_set(q.coeffs()) && q.norm() > 1e-6)
      {
        reference.target.yaw = heading(q.normalized());
      }
    }

    if (!msg.velocities.empty())
    {
      const geometry_msgs::msg::Twist & twist = msg.velocities.front();
      reference.target.velocity = {twist.linear.x, twist.linear.y, twist.linear.z};
      reference.yaw_rate = twist.angular.z;
    }

    if (!msg.accelerations.empty())
    {
      const geometry_msgs::msg::Twist & twist = msg.accelerations.front();
      reference.target.acceleration = {twist.linear.x, twist.linear.y, twist.linear.z};
    }

    return reference;
  }

  // Reference that stops the vehicle with the known states. If the horizontal velocity is unknown,
  // the vehicle cannot be stopped and descends instead.
  Controller::Reference failsafe_reference(const Controller::Estimate & estimate) const
  {
    Controller::Reference failsafe;
    failsafe.yaw = yaw_target;

    const bool horizontal_known = is_set(estimate.velocity.head<2>());
    const bool vertical_known = is_set(estimate.velocity.z());

    if (horizontal_known)
    {
      failsafe.velocity.head<2>().setZero();
    }
    else
    {
      failsafe.acceleration.head<2>().setZero();
    }

    if (vertical_known)
    {
      failsafe.velocity.z() = horizontal_known ? 0 : -settings.descent_speed;
    }
    else
    {
      // slightly less thrust than required for hovering
      failsafe.acceleration.z() = -0.05 * gravity;
    }

    return failsafe;
  }

  bool write_reference(const Reference & reference)
  {
    const Controller::Reference & t = reference.target;
    const std::array<double, n_references> values = {
      t.position.x(),     t.position.y(), t.position.z(),     t.velocity.x(),
      t.velocity.y(),     t.velocity.z(), t.acceleration.x(), t.acceleration.y(),
      t.acceleration.z(), t.yaw,          reference.yaw_rate,
    };

    bool ok = true;
    for (std::size_t i = 0; i < n_references; i++)
    {
      ok &= ordered_exported_reference_interfaces_[i]->set_value(values[i]);
    }
    return ok;
  }

  Reference read_reference() const
  {
    std::array<double, n_references> v;
    for (std::size_t i = 0; i < n_references; i++)
    {
      v[i] = ordered_exported_reference_interfaces_[i]->get_optional().value_or(nan);
    }

    Reference reference;
    reference.target.position = {v[0], v[1], v[2]};
    reference.target.velocity = {v[3], v[4], v[5]};
    reference.target.acceleration = {v[6], v[7], v[8]};
    reference.target.yaw = v[9];
    reference.yaw_rate = v[10];
    return reference;
  }

  Eigen::Vector3d read_position() const
  {
    return {
      state_interfaces_[0].get_optional().value_or(nan),
      state_interfaces_[1].get_optional().value_or(nan),
      state_interfaces_[2].get_optional().value_or(nan),
    };
  }

  double read_yaw() const
  {
    const Eigen::Quaterniond q{
      state_interfaces_[6].get_optional().value_or(nan),  // w
      state_interfaces_[3].get_optional().value_or(nan),  // x
      state_interfaces_[4].get_optional().value_or(nan),  // y
      state_interfaces_[5].get_optional().value_or(nan),  // z
    };

    if (!is_set(q.coeffs()) || q.norm() < 1e-6)
    {
      return nan;
    }

    return heading(q.normalized());
  }

  static void fill(
    trajectory_msgs::msg::MultiDOFJointTrajectoryPoint & msg, const Eigen::Vector3d & position,
    const Eigen::Quaterniond & orientation, const Eigen::Vector3d & velocity,
    const Eigen::Vector3d & acceleration)
  {
    msg.transforms[0].translation.x = position.x();
    msg.transforms[0].translation.y = position.y();
    msg.transforms[0].translation.z = position.z();
    msg.transforms[0].rotation.x = orientation.x();
    msg.transforms[0].rotation.y = orientation.y();
    msg.transforms[0].rotation.z = orientation.z();
    msg.transforms[0].rotation.w = orientation.w();
    msg.velocities[0].linear.x = velocity.x();
    msg.velocities[0].linear.y = velocity.y();
    msg.velocities[0].linear.z = velocity.z();
    msg.accelerations[0].linear.x = acceleration.x();
    msg.accelerations[0].linear.y = acceleration.y();
    msg.accelerations[0].linear.z = acceleration.z();
  }

  void publish(
    const Controller::Reference & reference, const Controller::Estimate & estimate,
    const Controller::Output & output)
  {
    // targets: position reference, commanded attitude, velocity and acceleration targets
    fill(
      msg_target, reference.position, output.attitude, output.velocity_target,
      output.acceleration_target);
    rt_pub_target->try_publish(msg_target);

    // estimate: position, heading, velocity and acceleration
    fill(
      msg_estimate, estimate.position,
      Eigen::Quaterniond{Eigen::AngleAxisd{value_or(estimate.yaw, 0), Eigen::Vector3d::UnitZ()}},
      estimate.velocity, estimate.acceleration);
    rt_pub_estimate->try_publish(msg_estimate);
  }

  static constexpr std::size_t n_references = 11;

  static constexpr std::array<std::string_view, n_references> reference_names = {
    "position.x",     "position.y",     "position.z",     "velocity.x", "velocity.y", "velocity.z",
    "acceleration.x", "acceleration.y", "acceleration.z", "yaw",        "yaw_rate",
  };

  static constexpr std::array<std::string_view, 6> exported_state_names = {
    "velocity_estimate.x", "velocity_estimate.y", "velocity_estimate.z",
    "velocity_target.x",   "velocity_target.y",   "velocity_target.z",
  };

  std::string position_sensor_name;
  std::string orientation_sensor_name;
  std::string attitude_controller_name;
  std::string mixer_name;

  std::shared_ptr<ParamListener> param_listener;
  realtime_tools::RealtimeThreadSafeBox<StampedSettings> settings_box;
  uint64_t settings_sequence = 0;
  Settings settings;

  Controller controller;
  VelocityEstimator estimator;

  double yaw_target = nan;
  Controller::Reference last_trackable;
  double time_since_trackable = 0;

  rclcpp::Subscription<trajectory_msgs::msg::MultiDOFJointTrajectoryPoint>::SharedPtr sub_reference;
  realtime_tools::RealtimeThreadSafeBox<StampedReference> reference_box;
  uint64_t reference_sequence = 0;

  using Msg = trajectory_msgs::msg::MultiDOFJointTrajectoryPoint;
  const std::string target_topic = "~/target";
  const std::string estimate_topic = "~/estimate";
  rclcpp::Publisher<Msg>::SharedPtr pub_target;
  rclcpp::Publisher<Msg>::SharedPtr pub_estimate;
  realtime_tools::RealtimePublisher<Msg>::UniquePtr rt_pub_target;
  realtime_tools::RealtimePublisher<Msg>::UniquePtr rt_pub_estimate;
  Msg msg_target;
  Msg msg_estimate;
};

}  // namespace uav::controllers::position

PLUGINLIB_EXPORT_CLASS(
  uav::controllers::position::PositionPID, controller_interface::ChainableControllerInterface)
