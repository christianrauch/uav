#include <pwm.h>
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <format>
#include <hardware_interface/actuator_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <optional>
#include <pluginlib/class_list_macros.hpp>
#include <regex>
#include <sstream>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

namespace uav::drivers
{
namespace pwm
{

/**
 * @brief Rotor PWM output via the Linux PWM subsystem, using libpwm.
 *
 * libpwm uses the PWM character device /dev/pwmchipN if it is available and falls back to the
 * sysfs interface /sys/class/pwm/pwmchipN otherwise.
 *
 * Hardware parameters:
 * - 'chip': index N of the PWM controller pwmchipN
 * - 'channels' (optional): comma-separated list of PWM channels, one per rotor in the order of
 *   the rotor joints. Defaults to the channels 0, 1, ..., <number of rotors> - 1.
 *
 * The PWM period is set from the 'rw_rate' of the hardware component.
 */
class SysfsPWM : public hardware_interface::ActuatorInterface
{
public:
  ~SysfsPWM() override { release(); }

  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override
  {
    if (const CallbackReturn bcr = hardware_interface::ActuatorInterface::on_init(params);
        bcr != CallbackReturn::SUCCESS)
    {
      return bcr;
    }

    if (params.hardware_info.rw_rate > max_pwm_rate)
    {
      RCLCPP_WARN_STREAM(
        get_logger(), "Actuator '"
                        << params.hardware_info.name << "' ("
                        << params.hardware_info.hardware_plugin_name
                        << ") is configured with a 'rw_rate' of " << params.hardware_info.rw_rate
                        << " Hz. The maximum PWM rate will be limited to " << max_pwm_rate
                        << " Hz. Reduce 'rw_rate' to silence this warning.");
    }

    const double pwm_rate = params.hardware_info.rw_rate > 0
                              ? std::min<double>(params.hardware_info.rw_rate, max_pwm_rate)
                              : max_pwm_rate;  // [Hz]
    period_ns = static_cast<uint64_t>(std::round(1e9 / pwm_rate));

    nrotors = std::count_if(
      joint_command_interfaces_.cbegin(), joint_command_interfaces_.cend(),
      [](const auto & iface)
      {
        return iface.second.get_prefix_name().substr(0, actuator_prefix.size()) == actuator_prefix;
      });

    rotor_cmds.assign(nrotors, 0);

    if (!info_.hardware_parameters.contains("chip"))
    {
      RCLCPP_FATAL_STREAM(get_logger(), "PWM parameter 'chip' not set");
      return CallbackReturn::ERROR;
    }

    const unsigned int chip_id = std::stoul(info_.hardware_parameters["chip"]);

    // map rotors to PWM channels
    channels.clear();
    if (info_.hardware_parameters.contains("channels"))
    {
      std::istringstream iss(info_.hardware_parameters["channels"]);
      for (std::string token; std::getline(iss, token, ',');)
      {
        channels.push_back(std::stoul(token));
      }
    }
    else
    {
      for (unsigned int i = 0; i < nrotors; ++i)
      {
        channels.push_back(i);
      }
    }

    if (channels.size() != nrotors)
    {
      RCLCPP_FATAL_STREAM(
        get_logger(), "Number of PWM channels (" << channels.size()
                                                 << ") does not match the number of rotors ("
                                                 << uint16_t(nrotors) << ")");
      return CallbackReturn::ERROR;
    }

    if ((chip = pwm_chip_open_by_number(chip_id)) == nullptr)
    {
      RCLCPP_FATAL_STREAM(
        get_logger(),
        "Failed to open PWM controller pwmchip" << chip_id << ": " << strerror(errno));
      return CallbackReturn::ERROR;
    }

    const int npwm = pwm_chip_num_pwms(chip);

    for (const unsigned int channel : channels)
    {
      if (channel >= static_cast<unsigned int>(npwm))
      {
        RCLCPP_FATAL_STREAM(
          get_logger(), "PWM channel " << channel << " out of range, pwmchip" << chip_id
                                       << " only has " << npwm << " channels");
        release();
        return CallbackReturn::ERROR;
      }
    }

    // request (export) and configure all channels
    pwms.assign(nrotors, nullptr);
    duty_ns.assign(nrotors, 0);

    for (size_t i = 0; i < nrotors; ++i)
    {
      if ((pwms[i] = pwm_chip_get_pwm(chip, channels[i])) == nullptr)
      {
        RCLCPP_FATAL_STREAM(
          get_logger(), "Failed to request PWM channel " << channels[i] << ": " << strerror(errno));
        release();
        return CallbackReturn::ERROR;
      }

      // Configure the period with a zero duty cycle, i.e. a constant low output. Via sysfs, the
      // channel attributes may only become writable once udev adjusted their permissions after
      // the export. Retry until then.
      const auto deadline = std::chrono::steady_clock::now() + setup_timeout;
      while (!set_duty_cycle(i, 0))
      {
        if (std::chrono::steady_clock::now() > deadline)
        {
          RCLCPP_FATAL_STREAM(
            get_logger(),
            "Failed to configure PWM channel " << channels[i] << ": " << strerror(errno));
          release();
          return CallbackReturn::ERROR;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    }

    // Reading back the applied waveform is only supported by the character device. Otherwise,
    // the state reports the commanded value.
    pwm_waveform wf;
    read_waveform = pwm_get_waveform(pwms.front(), &wf) == 0;

    RCLCPP_INFO_STREAM(
      get_logger(), "Initialised PWM controller pwmchip"
                      << chip_id << " with " << uint16_t(nrotors) << " PWM channels @ " << pwm_rate
                      << " Hz" << (read_waveform ? "" : " (waveform read-back not supported)"));

    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    const std::regex position_pattern{
      std::format(R"({}/(\d+)/{})", actuator_prefix, hardware_interface::HW_IF_POSITION)};

    const std::regex velocity_pattern{
      std::format(R"({}/(\d+)/{})", actuator_prefix, hardware_interface::HW_IF_VELOCITY)};

    rotor_cmd_ifaces.clear();
    rotor_state_pos_ifaces.clear();
    rotor_state_vel_ifaces.clear();

    for (const hardware_interface::CommandInterface::SharedPtr & iface : joint_commands_)
    {
      if (std::regex_match(iface->get_name(), velocity_pattern))
      {
        rotor_cmd_ifaces.push_back(iface);
      }
    }

    for (const hardware_interface::StateInterface::SharedPtr & iface : joint_states_)
    {
      const std::string & name = iface->get_name();

      if (std::regex_match(name, position_pattern))
      {
        rotor_state_pos_ifaces.push_back(iface);
      }
      else if (std::regex_match(name, velocity_pattern))
      {
        rotor_state_vel_ifaces.push_back(iface);
      }
    }

    if (
      rotor_cmd_ifaces.size() != nrotors || rotor_state_pos_ifaces.size() != nrotors ||
      rotor_state_vel_ifaces.size() != nrotors)
    {
      RCLCPP_FATAL_STREAM(
        get_logger(), "Every rotor requires a '"
                        << hardware_interface::HW_IF_VELOCITY << "' command interface and '"
                        << hardware_interface::HW_IF_POSITION << "' and '"
                        << hardware_interface::HW_IF_VELOCITY << "' state interfaces");
      return CallbackReturn::ERROR;
    }

    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    return reset() ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    return reset() ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    const bool suc = reset();

    release();

    return suc ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
  }

  CallbackReturn on_error(const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    // stop the motors
    return reset() ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
  }

  hardware_interface::return_type read(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) override
  {
    // The state interfaces are only updated if their lock is free. A state interface that is
    // currently accessed by another thread keeps its last value until the next cycle.
    for (size_t i = 0; i < nrotors; ++i)
    {
      double value = rotor_cmds[i];

      // report the waveform that is applied by the hardware
      pwm_waveform wf;
      if (read_waveform && pwm_get_waveform(pwms[i], &wf) == 0)
      {
        value = command(wf);
      }

      std::ignore = rotor_state_vel_ifaces[i]->set_value<double>(value);
      std::ignore = rotor_state_pos_ifaces[i]->set_value<double>(0);
    }

    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type write(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) override
  {
    for (size_t i = 0; i < nrotors; ++i)
    {
      // keep the last command if the command interface is currently accessed by another thread
      if (const std::optional<double> cmd = rotor_cmd_ifaces[i]->get_optional())
      {
        rotor_cmds[i] = *cmd;
      }

      // skip unchanged pulse widths to avoid reconfiguring the PWM controller
      const uint64_t pulse_ns = pulse_width_ns(rotor_cmds[i]);
      if (pulse_ns != duty_ns[i] && !set_duty_cycle(i, pulse_ns))
      {
        RCLCPP_ERROR_STREAM_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "Failed to write PWM value of channel " << channels[i] << ": " << strerror(errno));
      }
    }

    return hardware_interface::return_type::OK;
  }

private:
  static uint64_t pulse_width_ns(const double value)
  {
    // scale [0, 1] to [min_us, max_us]
    const double pulse_width_us = min_us + (max_us - min_us) * std::clamp<double>(value, 0, 1);
    return std::round(pulse_width_us * 1000);
  }

  static double command(const pwm_waveform & wf)
  {
    // a disabled output or zero pulse width does not drive the motor
    if (wf.period_length_ns == 0 || wf.duty_length_ns == 0)
    {
      return 0;
    }

    // scale [min_us, max_us] to [0, 1]
    return std::clamp<double>((wf.duty_length_ns / 1000.0 - min_us) / (max_us - min_us), 0, 1);
  }

  bool set_duty_cycle(const size_t i, const uint64_t ns)
  {
    const pwm_waveform wf = {
      .period_length_ns = period_ns,
      .duty_length_ns = ns,
      .duty_offset_ns = 0,
    };

    if (pwm_set_waveform(pwms[i], &wf) != 0)
    {
      return false;
    }

    duty_ns[i] = ns;
    return true;
  }

  bool reset()
  {
    // reset all PWM values to 0
    bool suc = true;
    for (size_t i = 0; i < pwms.size(); ++i)
    {
      if (pwms[i] && !set_duty_cycle(i, 0))
      {
        RCLCPP_FATAL_STREAM(
          get_logger(),
          "Failed to reset PWM value of channel " << channels[i] << ": " << strerror(errno));
        suc = false;
      }
    }

    return suc;
  }

  void release()
  {
    if (chip)
    {
      // disable the outputs, the channels are freed (unexported) when the chip is closed
      const pwm_waveform wf_disabled = {};
      for (::pwm * const p : pwms)
      {
        if (p)
        {
          std::ignore = pwm_set_waveform(p, &wf_disabled);
        }
      }

      pwm_chip_close(chip);
      chip = nullptr;
    }

    pwms.clear();
  }

  static constexpr std::string_view actuator_prefix = "rotor";
  uint8_t nrotors = 0;
  std::vector<double> rotor_cmds;

  std::vector<hardware_interface::CommandInterface::SharedPtr> rotor_cmd_ifaces;
  std::vector<hardware_interface::StateInterface::SharedPtr> rotor_state_pos_ifaces;
  std::vector<hardware_interface::StateInterface::SharedPtr> rotor_state_vel_ifaces;

  // PWM controller and per-rotor channels
  pwm_chip * chip = nullptr;
  std::vector<unsigned int> channels;
  std::vector<::pwm *> pwms;
  std::vector<uint64_t> duty_ns;  // last written duty cycle [ns]
  bool read_waveform = false;     // applied waveform can be read back

  static constexpr std::chrono::seconds setup_timeout{1};

  // PWM cycle settings
  // At 2ms maximum pulse width, the theoretical PWM frequency is 500Hz. To ensure that the ESC
  // detects the falling edge of the PWM signal, we have to leave a gap.
  static constexpr double max_pwm_rate = 490;  // [Hz]
  uint64_t period_ns = 0;

  // pulse range [μs]
  static constexpr double min_us = 1000;
  static constexpr double max_us = 2000;
};

}  // namespace pwm
}  // namespace uav::drivers

PLUGINLIB_EXPORT_CLASS(uav::drivers::pwm::SysfsPWM, hardware_interface::ActuatorInterface)
