#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <crsf/crsf.hpp>
#include <hardware_interface/system_interface.hpp>
#include <numbers>
#include <optional>
#include <pluginlib/class_list_macros.hpp>
#include <realtime_tools/realtime_thread_safe_box.hpp>
#include <sstream>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace uav::drivers
{
namespace rc
{

/// Reads the RC channels from a CRSF receiver and sends telemetry back to it.
///
/// The sensor values for the telemetry are received via the command interfaces of the GPIO
/// component 'telemetry', in SI units:
///  - orientation.{x,y,z,w}: orientation of the base frame (x: forward, y: left, z: up)
///  - magnetic_field.{x,y,z}: in the sensor frame, used to calculate the heading
/// Values that are not available or NaN are not sent.
///
/// Parameters:
///  - device: (optional) serial port of the receiver, searches for it if empty
///  - baud_rate: (optional) baud rate of the serial port
///  - telemetry_rate: (optional) telemetry messages per second, 0 disables telemetry
///  - magnetometer_quat: (optional) orientation "x y z w" of the magnetometer in the base frame
///  - mode_topic: (optional) std_msgs/String with the flight mode, latched
class CRSF : public hardware_interface::SystemInterface
{
public:
  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override
  {
    if (const CallbackReturn bcr = hardware_interface::SystemInterface::on_init(params);
        bcr != CallbackReturn::SUCCESS)
    {
      return bcr;
    }

    // check if sensor exist
    const bool has_sensor = std::any_of(
      info_.sensors.cbegin(), info_.sensors.cend(),
      [](const hardware_interface::ComponentInfo & info) { return info.name == sensor_name; });

    if (!has_sensor)
    {
      RCLCPP_FATAL_STREAM(get_logger(), "missing sensor '" << sensor_name << "'");
      return CallbackReturn::ERROR;
    }

    // if empty, the library searches for a port on which CRSF messages arrive
    const std::string device = get_parameter("device");

    uint32_t baud_rate = crsf::default_baud_rate;
    double telemetry_rate = default_telemetry_rate;
    try
    {
      if (const std::string value = get_parameter("baud_rate"); !value.empty())
      {
        baud_rate = std::stoul(value);
      }
      if (const std::string value = get_parameter("telemetry_rate"); !value.empty())
      {
        telemetry_rate = std::stod(value);
      }
    }
    catch (const std::logic_error & e)
    {
      RCLCPP_FATAL_STREAM(
        get_logger(), "'baud_rate' and 'telemetry_rate' must be numbers: " << e.what());
      return CallbackReturn::ERROR;
    }

    if (const std::string value = get_parameter("magnetometer_quat"); !value.empty())
    {
      std::istringstream iss(value);
      Eigen::Quaterniond q;
      if (!(iss >> q.x() >> q.y() >> q.z() >> q.w()) || q.norm() < 1e-6)
      {
        RCLCPP_FATAL_STREAM(
          get_logger(), "'magnetometer_quat' must be a quaternion 'x y z w', got: " << value);
        return CallbackReturn::ERROR;
      }
      q_bm = q.normalized();
    }

    crsf::Result<crsf::Connection> result = crsf::Connection::open(device, baud_rate);
    if (!result)
    {
      if (device.empty())
      {
        RCLCPP_FATAL_STREAM(
          get_logger(), "Failed to find a CRSF receiver: "
                          << result.error().message()
                          << ". Is the receiver connected to the remote control?");
      }
      else
      {
        RCLCPP_FATAL_STREAM(
          get_logger(),
          "Failed to open serial port '" << device << "': " << result.error().message());
      }
      return CallbackReturn::ERROR;
    }
    connection = std::move(*result);
    RCLCPP_INFO_STREAM(get_logger(), "Using CRSF receiver at " << connection->device());

    if (telemetry_rate > 0)
    {
      telemetry_period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1 / telemetry_rate));
      if (const std::string topic = get_parameter("mode_topic"); !topic.empty())
      {
        // the mode is only published when it changes
        sub_mode = get_node()->create_subscription<std_msgs::msg::String>(
          topic, rclcpp::QoS(1).transient_local(),
          [this](const std_msgs::msg::String::ConstSharedPtr msg)
          { latest_mode.set(std::optional<std::string>{msg->data}); });
      }
    }

    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    const std::string prefix{sensor_name};

    channel_ifaces.clear();
    for (std::size_t i = 0; i < max_channels; i++)
    {
      const std::string name = prefix + "/channel/" + std::to_string(i + 1);
      if (has_state(name))
      {
        channel_ifaces.emplace_back(i, get_state_interface_handle(name));
      }
    }

    failsafe_iface =
      has_state(prefix + "/failsafe") ? get_state_interface_handle(prefix + "/failsafe") : nullptr;

    orientation_ifaces = get_telemetry_interfaces<4>("orientation", {"x", "y", "z", "w"});
    magnetic_field_ifaces = get_telemetry_interfaces<3>("magnetic_field", {"x", "y", "z"});

    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    // closes the serial port
    connection.reset();

    return CallbackReturn::SUCCESS;
  }

  hardware_interface::return_type read(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) override
  {
    if (!connection)
    {
      return hardware_interface::return_type::OK;
    }

    // Process everything that arrived since the last cycle without waiting for more. Only the
    // newest channels are used.
    std::optional<crsf::message::RcChannels> rc;
    while (true)
    {
      const crsf::Result<crsf::Message> message = connection->receive(std::chrono::milliseconds(0));
      if (message)
      {
        if (const auto * m = std::get_if<crsf::message::RcChannels>(&*message))
        {
          rc = *m;
        }
        else if (const auto * m = std::get_if<crsf::message::LinkStatistics>(&*message))
        {
          link_lost = m->up_link_quality == 0;
        }
      }
      else if (message.error() == crsf::Errc::timeout)
      {
        // no more data
        break;
      }
      else if (message.error().category() != crsf::error_category())
      {
        RCLCPP_ERROR_STREAM_THROTTLE(
          get_logger(), steady_clock, 1000,
          "Error reading from serial port: " << message.error().message());
        break;
      }
      // otherwise, a malformed frame was skipped
    }

    const Clock::time_point now = Clock::now();

    if (rc)
    {
      last_rc = now;
    }

    // CRSF has no failsafe flag. Depending on its configuration, a receiver without a radio link
    // either stops to send channels or sends predefined values and reports a link quality of 0.
    const bool failsafe = link_lost || !last_rc || now - *last_rc > failsafe_timeout;

    if (failsafe_iface)
    {
      set_state(failsafe_iface, failsafe, true);
    }

    // show connection lost/recovered messages once
    if (failsafe != connection_lost)
    {
      connection_lost = failsafe;
      if (failsafe)
      {
        RCLCPP_ERROR_STREAM(get_logger(), "Connection lost!");
      }
      else
      {
        RCLCPP_INFO_STREAM(get_logger(), "Connection established!");
      }
    }

    if (!rc || failsafe)
    {
      // keep the old values
      return hardware_interface::return_type::OK;
    }

    for (const auto & [index, iface] : channel_ifaces)
    {
      const double value = rc->channels[index];
      if (value == crsf::message::RcChannels::expresslrs_no_value)
      {
        // channel is not transmitted
        continue;
      }
      set_state(iface, (value - umin) / (umax - umin), true);
    }

    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type write(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) override
  {
    const Clock::time_point now = Clock::now();

    if (!connection || !telemetry_period || now < next_telemetry)
    {
      return hardware_interface::return_type::OK;
    }

    next_telemetry = now + *telemetry_period;

    // send the next telemetry message for which a value is available
    for (std::size_t i = 0; i < telemetry_schedule.size(); i++)
    {
      const Telemetry type = telemetry_schedule[telemetry_slot];
      telemetry_slot = (telemetry_slot + 1) % telemetry_schedule.size();

      if (const std::optional<crsf::Message> message = get_telemetry(type))
      {
        if (const crsf::Result<void> sent = connection->send(*message); !sent)
        {
          RCLCPP_ERROR_STREAM_THROTTLE(
            get_logger(), steady_clock, 1000,
            "Failed to send telemetry: " << sent.error().message());
        }
        break;
      }
    }

    return hardware_interface::return_type::OK;
  }

private:
  using Clock = std::chrono::steady_clock;

  enum class Telemetry
  {
    Attitude,
    Heading,
    FlightMode,
  };

  template <std::size_t N>
  using CommandInterfaces = std::array<hardware_interface::CommandInterface::SharedPtr, N>;

  /// @return the value of a hardware parameter, or an empty string if it is not set
  std::string get_parameter(const std::string & name) const
  {
    const auto it = info_.hardware_parameters.find(name);
    return it == info_.hardware_parameters.cend() ? std::string{} : it->second;
  }

  /// @return the command interfaces of a vector, or nothing if any of them does not exist
  template <std::size_t N>
  std::optional<CommandInterfaces<N>> get_telemetry_interfaces(
    const std::string & quantity, const std::array<std::string, N> & axes) const
  {
    CommandInterfaces<N> ifaces;
    for (std::size_t i = 0; i < N; i++)
    {
      const std::string name = std::string{telemetry_name} + "/" + quantity + "." + axes[i];
      if (!has_command(name))
      {
        return std::nullopt;
      }
      ifaces[i] = get_command_interface_handle(name);
    }
    return ifaces;
  }

  /// @return the values of the command interfaces, or nothing if they are not available or NaN
  template <std::size_t N>
  std::optional<Eigen::Vector<double, N>> get_values(
    const std::optional<CommandInterfaces<N>> & ifaces) const
  {
    if (!ifaces)
    {
      return std::nullopt;
    }
    Eigen::Vector<double, N> values;
    for (std::size_t i = 0; i < N; i++)
    {
      get_command((*ifaces)[i], values[i], true);
    }
    return values.allFinite() ? std::optional{values} : std::nullopt;
  }

  /// @return the message, or nothing if there is no valid value
  std::optional<crsf::Message> get_telemetry(const Telemetry type) const
  {
    switch (type)
    {
      case Telemetry::Attitude:
        if (const auto orientation = get_values(orientation_ifaces);
            orientation && orientation->norm() > 1e-6)
        {
          // coefficients are ordered x, y, z, w
          return to_attitude(Eigen::Quaterniond{*orientation});
        }
        break;
      case Telemetry::Heading:
      {
        const auto orientation = get_values(orientation_ifaces);
        const auto magnetic_field = get_values(magnetic_field_ifaces);
        if (orientation && orientation->norm() > 1e-6 && magnetic_field)
        {
          if (
            const std::optional<double> heading =
              get_heading(Eigen::Quaterniond{*orientation}, q_bm * *magnetic_field))
          {
            return to_gps(*heading);
          }
        }
        break;
      }
      case Telemetry::FlightMode:
        if (const std::optional<std::string> mode = latest_mode.get())
        {
          crsf::message::FlightMode m;
          // an empty text would not be shown by the remote control
          m.mode = mode->empty() ? "none" : *mode;
          return m;
        }
        break;
    }
    return std::nullopt;
  }

  static crsf::message::Attitude to_attitude(const Eigen::Quaterniond & orientation)
  {
    const Eigen::Matrix3d R = orientation.normalized().toRotationMatrix();

    // roll right, nose up and clockwise (seen from above) rotations are positive
    crsf::message::Attitude m;
    m.roll = std::atan2(R(2, 1), R(2, 2));
    m.pitch = std::asin(std::clamp(R(2, 0), -1., 1.));
    m.yaw = -std::atan2(R(1, 0), R(0, 0));
    return m;
  }

  /// Calculates the heading from the magnetic field. Only the roll and pitch of the orientation are
  /// used, since its yaw is not necessarily relative to north.
  ///
  /// @param orientation     orientation of the base frame
  /// @param magnetic_field  magnetic field in the base frame
  /// @return the clockwise angle from magnetic north in degrees [0, 360), or nothing if the
  ///         magnetic field has no horizontal component
  static std::optional<double> get_heading(
    const Eigen::Quaterniond & orientation, const Eigen::Vector3d & magnetic_field)
  {
    // vertical axis of the world in the base frame
    const Eigen::Vector3d up = orientation.normalized().conjugate() * Eigen::Vector3d::UnitZ();

    // horizontal axes to the west and north, and the direction of the nose (x axis)
    const Eigen::Vector3d west = up.cross(magnetic_field);
    if (west.norm() < min_magnetic_field)
    {
      return std::nullopt;
    }
    const Eigen::Vector3d north = west.cross(up);
    const double heading = std::atan2(-west.x(), north.x()) * 180 / std::numbers::pi;

    // round to the transmitted resolution first, so that small negative angles become 0 and not 360
    return std::fmod(std::round(heading * 100) / 100 + 360, 360);
  }

  /// There is no message for the heading only. The other values keep their defaults, which are a
  /// position of 0°, 0° and no satellites.
  static crsf::message::Gps to_gps(const double heading)
  {
    crsf::message::Gps m;
    m.heading = heading;
    return m;
  }

  static constexpr std::string_view sensor_name = "rc";
  static constexpr std::string_view telemetry_name = "telemetry";
  static constexpr std::size_t max_channels = 16;

  // pulse widths [us] that correspond to 0 and 1, same range as S.BUS (raw values 172 and 1811)
  static constexpr double umin = 987.5;
  static constexpr double umax = 2011.875;

  static constexpr std::chrono::milliseconds failsafe_timeout{500};
  static constexpr double default_telemetry_rate = 20;  // [Hz]

  // horizontal magnetic field that is required for a heading [T]
  static constexpr double min_magnetic_field = 1e-7;

  // The attitude changes quickly and is sent every second time. The others take turns in between.
  static constexpr std::array telemetry_schedule = {
    Telemetry::Attitude,
    Telemetry::Heading,
    Telemetry::Attitude,
    Telemetry::FlightMode,
  };

  std::optional<crsf::Connection> connection;
  rclcpp::Clock steady_clock{RCL_STEADY_TIME};

  // channel index and state interface
  std::vector<std::pair<std::size_t, hardware_interface::StateInterface::SharedPtr>> channel_ifaces;
  hardware_interface::StateInterface::SharedPtr failsafe_iface;

  std::optional<Clock::time_point> last_rc;
  bool link_lost = false;
  bool connection_lost = true;

  std::optional<Clock::duration> telemetry_period;
  Clock::time_point next_telemetry{};
  std::size_t telemetry_slot = 0;

  // rotation from the magnetometer to the base frame
  Eigen::Quaterniond q_bm = Eigen::Quaterniond::Identity();

  std::optional<CommandInterfaces<4>> orientation_ifaces;
  std::optional<CommandInterfaces<3>> magnetic_field_ifaces;

  // shared between the subscription and the read/write thread
  realtime_tools::RealtimeThreadSafeBox<std::optional<std::string>> latest_mode;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_mode;
};

}  // namespace rc
}  // namespace uav::drivers

PLUGINLIB_EXPORT_CLASS(uav::drivers::rc::CRSF, hardware_interface::SystemInterface)
