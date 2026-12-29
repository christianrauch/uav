#include <controller_interface/controller_interface.hpp>
#include <limits>
#include <optional>
#include <pluginlib/class_list_macros.hpp>
#include <string>
#include <tuple>
#include <uav_controllers/telemetry_forwarder_parameters.hpp>
#include <vector>

namespace uav::telemetry
{

/// Copies state interfaces to the command interfaces of a telemetry driver. Hardware components
/// cannot access the state interfaces of other components or controllers themselves.
class TelemetryForwarder : public controller_interface::ControllerInterface
{
public:
  controller_interface::InterfaceConfiguration command_interface_configuration() const override
  {
    return {controller_interface::interface_configuration_type::INDIVIDUAL, targets};
  }

  controller_interface::InterfaceConfiguration state_interface_configuration() const override
  {
    return {controller_interface::interface_configuration_type::INDIVIDUAL, sources};
  }

  controller_interface::CallbackReturn on_init() override
  {
    param_listener = std::make_shared<ParamListener>(get_node());
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    const Params params = param_listener->get_params();

    if (params.sources.size() != params.targets.size())
    {
      RCLCPP_FATAL_STREAM(
        get_node()->get_logger(), "The number of sources ("
                                    << params.sources.size() << ") and targets ("
                                    << params.targets.size() << ") must be identical!");
      return controller_interface::CallbackReturn::ERROR;
    }

    sources = params.sources;
    targets = params.targets;

    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    // invalidate the values, otherwise the driver would continue to send the last ones
    for (hardware_interface::LoanedCommandInterface & target : command_interfaces_)
    {
      std::ignore = target.set_value(std::numeric_limits<double>::quiet_NaN());
    }

    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::return_type update(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) override
  {
    // An interface that is currently accessed by another thread keeps its last value until the
    // next cycle.
    for (size_t i = 0; i < state_interfaces_.size(); i++)
    {
      if (const std::optional<double> value = state_interfaces_[i].get_optional())
      {
        std::ignore = command_interfaces_[i].set_value(*value);
      }
    }

    return controller_interface::return_type::OK;
  }

private:
  std::shared_ptr<ParamListener> param_listener;
  std::vector<std::string> sources;
  std::vector<std::string> targets;
};

}  // namespace uav::telemetry

PLUGINLIB_EXPORT_CLASS(
  uav::telemetry::TelemetryForwarder, controller_interface::ControllerInterface)
