#include <hardware_interface/actuator_interface.hpp>
#include <mavros_msgs/msg/actuator_control.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <realtime_tools/realtime_publisher.hpp>

namespace uav::proxy
{

class ProxyActuator : public hardware_interface::ActuatorInterface
{
public:
  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override
  {
    const CallbackReturn bcr = hardware_interface::ActuatorInterface::on_init(params);

    if (bcr != CallbackReturn::SUCCESS)
    {
      return bcr;
    }

    parse_command_interface_descriptions(params.hardware_info.joints, joint_command_interfaces_);

    pub_actuator =
      get_node()->create_publisher<mavros_msgs::msg::ActuatorControl>("~/actuators", 1);

    pub_rt_actuator =
      std::make_unique<realtime_tools::RealtimePublisher<mavros_msgs::msg::ActuatorControl>>(
        pub_actuator);

    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    const std::regex position_pattern{
      std::format(R"({}/(\d+)/{})", actuator_prefix, hardware_interface::HW_IF_POSITION)};

    const std::regex velocity_pattern{
      std::format(R"({}/(\d+)/{})", actuator_prefix, hardware_interface::HW_IF_VELOCITY)};

    rotor_cmd_ifaces.fill(nullptr);
    rotor_state_pos_ifaces.fill(nullptr);
    rotor_state_vel_ifaces.fill(nullptr);

    // map rotor ID (>1) -> command and state interfaces

    for (const hardware_interface::CommandInterface::SharedPtr & iface : joint_commands_)
    {
      const std::string & name = iface->get_name();

      std::smatch match;

      if (std::regex_match(name, match, velocity_pattern))
      {
        const std::size_t rotor_id = std::stoul(match[1].str());

        if (rotor_id >= nrotors_max)
        {
          RCLCPP_FATAL_STREAM(
            get_logger(), "ProxyActuator only supports up to '" << nrotors_max << "' rotors");
          return CallbackReturn::ERROR;
        }

        rotor_cmd_ifaces[rotor_id - 1] = iface;
      }
    }

    for (const hardware_interface::StateInterface::SharedPtr & iface : joint_states_)
    {
      const std::string & name = iface->get_name();

      std::smatch match;

      if (std::regex_match(name, match, position_pattern))
      {
        const std::size_t rotor_id = std::stoul(match[1].str());

        if (rotor_id < nrotors_max)
        {
          rotor_state_pos_ifaces[rotor_id - 1] = iface;
        }
      }
      else if (std::regex_match(name, match, velocity_pattern))
      {
        const std::size_t rotor_id = std::stoul(match[1].str());

        if (rotor_id < nrotors_max)
        {
          rotor_state_vel_ifaces[rotor_id - 1] = iface;
        }
      }
    }

    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    static_assert(msg_ac.controls.size() == rotor_cmd_ifaces.size());
    static_assert(msg_ac.controls.size() == rotor_state_pos_ifaces.size());
    static_assert(msg_ac.controls.size() == rotor_state_vel_ifaces.size());

    msg_ac.controls.fill(0);

    return CallbackReturn::SUCCESS;
  }

  hardware_interface::return_type read(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) override
  {
    bool status_ok = true;

    for (uint8_t i = 0; i < nrotors_max; i++)
    {
      if (!rotor_state_vel_ifaces[i] || !rotor_state_pos_ifaces[i])
      {
        continue;
      }

      status_ok &= rotor_state_vel_ifaces[i]->set_value<double>(msg_ac.controls[i]);
      status_ok &= rotor_state_pos_ifaces[i]->set_value<double>(0);
    }

    return hardware_interface::return_type(!status_ok);
  }

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & /*period*/) override
  {
    msg_ac.header.stamp = time;

    for (uint8_t i = 0; i < nrotors_max; i++)
    {
      if (rotor_cmd_ifaces[i])
      {
        msg_ac.controls[i] = rotor_cmd_ifaces[i]->get_optional().value_or(0);
      }
    }

    while (!pub_rt_actuator->try_publish(msg_ac));

    return hardware_interface::return_type::OK;
  }

private:
  static constexpr std::string_view actuator_prefix = "rotor";
  static constexpr std::size_t nrotors_max =
    std::tuple_size<mavros_msgs::msg::ActuatorControl::_controls_type>::value;
  rclcpp::Publisher<mavros_msgs::msg::ActuatorControl>::SharedPtr pub_actuator;
  realtime_tools::RealtimePublisher<mavros_msgs::msg::ActuatorControl>::UniquePtr pub_rt_actuator;
  mavros_msgs::msg::ActuatorControl msg_ac;  // velocity
  std::array<hardware_interface::CommandInterface::SharedPtr, nrotors_max> rotor_cmd_ifaces;
  std::array<hardware_interface::StateInterface::SharedPtr, nrotors_max> rotor_state_pos_ifaces;
  std::array<hardware_interface::StateInterface::SharedPtr, nrotors_max> rotor_state_vel_ifaces;
};

}  // namespace uav::proxy

PLUGINLIB_EXPORT_CLASS(uav::proxy::ProxyActuator, hardware_interface::ActuatorInterface)
