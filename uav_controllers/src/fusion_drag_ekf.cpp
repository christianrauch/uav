#include <Eigen/Dense>
#include <atomic>
#include <controller_interface/chainable_controller_interface.hpp>
#include <hardware_interface/handle.hpp>
#include <mutex>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <uav_controllers/fusion_drag_ekf_parameters.hpp>
#include <urdf/model.hpp>
#include <vector>

#include "drag_ekf.hpp"

namespace uav::controllers
{

namespace fusion
{

/**
 * @brief State estimation from gyroscope and accelerometer with a rotor drag model.
 *
 * Drop-in replacement for FusionMadgwick. Exports the bias-corrected angular velocity, the
 * linear acceleration (specific force) and the orientation in the base frame, and additionally
 * the body-frame velocity relative to the air and the gyroscope bias. See DragEKF.
 */
class FusionDragEKF : public controller_interface::ChainableControllerInterface
{
public:
  controller_interface::InterfaceConfiguration command_interface_configuration() const override
  {
    return {controller_interface::interface_configuration_type::NONE};
  }

  controller_interface::InterfaceConfiguration state_interface_configuration() const override
  {
    return {
      controller_interface::interface_configuration_type::INDIVIDUAL,
      {
        // gyroscope
        sensor_name + "/angular_velocity.x",
        sensor_name + "/angular_velocity.y",
        sensor_name + "/angular_velocity.z",
        // accelerometer
        sensor_name + "/linear_acceleration.x",
        sensor_name + "/linear_acceleration.y",
        sensor_name + "/linear_acceleration.z",
      }};
  }

  std::vector<hardware_interface::StateInterface::SharedPtr> on_export_state_interfaces_list()
    override
  {
    std::vector<hardware_interface::StateInterface::SharedPtr> state_interfaces;
    for (const std::string_view & state_interface_name : state_interface_names)
    {
      state_interfaces.push_back(
        std::make_shared<hardware_interface::StateInterface>(
          get_node()->get_name(), std::string{state_interface_name}));
    }
    return state_interfaces;
  }

  std::vector<hardware_interface::CommandInterface::SharedPtr> on_export_reference_interfaces_list()
    override
  {
    return {};
  }

  controller_interface::CallbackReturn on_init() override
  {
    model.initString(get_robot_description());

    param_listener = std::make_shared<ParamListener>(get_node());
    param_listener->setUserCallback(
      [this](const Params & params)
      {
        const std::lock_guard<std::mutex> lock(parameters_mutex);
        pending_parameters = to_filter_parameters(params);
        parameters_pending = true;
      });

    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    const Params params = param_listener->get_params();

    sensor_name = params.sensor_name;

    // get rotation between base link and IMU link
    if (const urdf::LinkConstSharedPtr imu_link = model.getLink(sensor_name))
    {
      const std::string & root = model.getRoot()->name;
      if (imu_link->getParent()->name != root)
      {
        RCLCPP_FATAL_STREAM(
          get_node()->get_logger(),
          "IMU link ('" << imu_link->name << "') must be child of root ('" << root << "')!");
        return CallbackReturn::ERROR;
      }

      const urdf::JointConstSharedPtr joint = imu_link->parent_joint;
      if (joint->type != urdf::Joint::FIXED)
      {
        RCLCPP_FATAL_STREAM(
          get_node()->get_logger(), "IMU joint ('" << joint->name << "') must be of type 'FIXED'!");
        return CallbackReturn::ERROR;
      }

      const urdf::Rotation & q = joint->parent_to_joint_origin_transform.rotation;
      q_bi = Eigen::Quaterniond{q.w, q.x, q.y, q.z}.normalized();

      RCLCPP_INFO_STREAM(get_node()->get_logger(), "IMU rotation: " << q_bi.coeffs().transpose());
    }

    filter.set_parameters(to_filter_parameters(params));

    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    // the vehicle must be at rest for the static alignment
    filter.reset();
    return controller_interface::CallbackReturn::SUCCESS;
  }

  bool on_set_chained_mode(bool /*chained_mode*/) override { return true; }

  controller_interface::return_type update_reference_from_subscribers(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) override
  {
    return controller_interface::return_type::OK;
  }

  controller_interface::return_type update_and_write_commands(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & period) override
  {
    // apply parameter changes without blocking the control loop
    if (parameters_pending.load())
    {
      std::unique_lock<std::mutex> lock(parameters_mutex, std::try_to_lock);
      if (lock.owns_lock())
      {
        filter.set_parameters(pending_parameters);
        parameters_pending = false;
      }
    }

    // rotate sensor data from IMU to base frame
    const Eigen::Vector3d gyro = q_bi * Eigen::Vector3d{
                                          state_interfaces_[0].get_optional().value_or(NAN),
                                          state_interfaces_[1].get_optional().value_or(NAN),
                                          state_interfaces_[2].get_optional().value_or(NAN),
                                        };
    const Eigen::Vector3d accel = q_bi * Eigen::Vector3d{
                                           state_interfaces_[3].get_optional().value_or(NAN),
                                           state_interfaces_[4].get_optional().value_or(NAN),
                                           state_interfaces_[5].get_optional().value_or(NAN),
                                         };

    filter.update(gyro, accel, period.seconds());

    const Eigen::Vector3d & w = filter.angular_velocity();
    const Eigen::Quaterniond & q = filter.orientation();
    const Eigen::Vector3d & v = filter.velocity();
    const Eigen::Vector3d & b = filter.gyro_bias();

    const double values[] = {
      // gyroscope (bias corrected)
      w.x(), w.y(), w.z(),
      // accelerometer
      accel.x(), accel.y(), accel.z(),
      // orientation
      q.w(), q.x(), q.y(), q.z(),
      // velocity relative to the air in the base frame
      v.x(), v.y(), v.z(),
      // gyroscope bias
      b.x(), b.y(), b.z(),
      // linear rotor drag coefficients
      filter.drag().x(), filter.drag().y(),
      // filter status
      filter.initialised() ? 1.0 : 0.0, filter.in_air() ? 1.0 : 0.0};
    static_assert(std::size(values) == std::size(state_interface_names));

    bool status_ok = true;
    for (std::size_t i = 0; i < std::size(values); i++)
    {
      status_ok &= ordered_exported_state_interfaces_[i]->set_value(values[i]);
    }

    return status_ok ? controller_interface::return_type::OK
                     : controller_interface::return_type::ERROR;
  }

private:
  static estimation::DragEKF::Parameters to_filter_parameters(const Params & params)
  {
    estimation::DragEKF::Parameters p;
    p.drag_x = params.drag.x;
    p.drag_y = params.drag.y;
    p.estimate_drag = params.drag.estimate;
    p.drag_std = params.drag.std;
    p.drag_walk = params.drag.walk;
    p.drag_min = params.drag.min;
    p.drag_max = params.drag.max;
    p.gyro_noise = params.process_noise.gyro;
    p.accel_noise = params.process_noise.accel;
    p.gyro_bias_noise = params.process_noise.gyro_bias;
    p.drag_model_noise = params.process_noise.drag_model;
    p.drag_noise = params.measurement_noise.drag;
    p.gravity_noise = params.measurement_noise.gravity;
    p.zero_velocity_noise = params.measurement_noise.zero_velocity;
    p.vertical_velocity_noise = params.measurement_noise.vertical_velocity;
    p.vertical_velocity_rate = params.vertical_velocity_rate;
    p.drag_innovation_gate = params.drag_innovation_gate;
    p.drag_fusion_rate = params.drag_fusion_rate;
    p.gyro_bias_limit = params.gyro_bias_limit;
    p.alignment_duration = params.alignment_duration;
    p.takeoff_accel_margin = params.takeoff.accel_margin;
    p.takeoff_filter_tau = params.takeoff.filter_tau;
    p.takeoff_hold_time = params.takeoff.hold_time;
    return p;
  }

  static constexpr std::array<std::string_view, 20> state_interface_names = {
    // gyroscope
    "angular_velocity.x",
    "angular_velocity.y",
    "angular_velocity.z",
    // accelerometer
    "linear_acceleration.x",
    "linear_acceleration.y",
    "linear_acceleration.z",
    // orientation
    "orientation.w",
    "orientation.x",
    "orientation.y",
    "orientation.z",
    // velocity relative to the air
    "linear_velocity.x",
    "linear_velocity.y",
    "linear_velocity.z",
    // gyroscope bias
    "gyro_bias.x",
    "gyro_bias.y",
    "gyro_bias.z",
    // linear rotor drag coefficients
    "drag.x",
    "drag.y",
    // status
    "initialised",
    "in_air",
  };

  std::string sensor_name;
  std::shared_ptr<ParamListener> param_listener;

  std::mutex parameters_mutex;
  estimation::DragEKF::Parameters pending_parameters;
  std::atomic<bool> parameters_pending = false;

  urdf::Model model;
  // rotation from base to IMU frame
  Eigen::Quaterniond q_bi = Eigen::Quaterniond::Identity();

  estimation::DragEKF filter;
};

}  // namespace fusion

}  // namespace uav::controllers

PLUGINLIB_EXPORT_CLASS(
  uav::controllers::fusion::FusionDragEKF, controller_interface::ChainableControllerInterface)
