#include <imu_filter_madgwick/imu_filter.h>
#include <Eigen/Dense>
#include <controller_interface/chainable_controller_interface.hpp>
#include <hardware_interface/handle.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <uav_controllers/fusion_madgwick_parameters.hpp>
#include <urdf/model.hpp>
#include <vector>

namespace uav::controllers
{

namespace fusion
{

class FusionMadgwick : public controller_interface::ChainableControllerInterface
{
public:
  controller_interface::InterfaceConfiguration command_interface_configuration() const override
  {
    return {controller_interface::interface_configuration_type::NONE};
  }

  controller_interface::InterfaceConfiguration state_interface_configuration() const override
  {
    std::vector<std::string> interface_names = {
      // gyroscope
      sensor_name + "/angular_velocity.x",
      sensor_name + "/angular_velocity.y",
      sensor_name + "/angular_velocity.z",
      // accelerometer
      sensor_name + "/linear_acceleration.x",
      sensor_name + "/linear_acceleration.y",
      sensor_name + "/linear_acceleration.z",
    };
    if (use_magnetometer)
    {
      // magnetometer
      interface_names.push_back(sensor_name + "/magnetic_field.x");
      interface_names.push_back(sensor_name + "/magnetic_field.y");
      interface_names.push_back(sensor_name + "/magnetic_field.z");
    }
    return {controller_interface::interface_configuration_type::INDIVIDUAL, interface_names};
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

    if (use_magnetometer)
    {
      for (const std::string_view & state_interface_name : state_interface_names_magnetometer)
      {
        state_interfaces.push_back(
          std::make_shared<hardware_interface::StateInterface>(
            get_node()->get_name(), std::string{state_interface_name}));
      }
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
    param_listener->setUserCallback([this](const Params & params)
                                    { filter.setAlgorithmGain(params.gain); });

    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    const Params params = param_listener->get_params();

    sensor_name = params.sensor_name;

    use_magnetometer = params.use_magnetometer;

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
      q_bi = {
        static_cast<float>(q.w),
        static_cast<float>(q.x),
        static_cast<float>(q.y),
        static_cast<float>(q.z),
      };

      RCLCPP_INFO_STREAM(get_node()->get_logger(), "IMU rotation: " << q_bi.coeffs().transpose());
    }

    filter.setWorldFrame(WorldFrame::WorldFrame::NWU);
    filter.setAlgorithmGain(params.gain);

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
    // rotate sensor data from IMU to base frame

    angular_velocity = q_bi * Eigen::Vector3d{
                                state_interfaces_[0].get_optional().value(),
                                state_interfaces_[1].get_optional().value(),
                                state_interfaces_[2].get_optional().value(),
                              };

    linear_acceleration = q_bi * Eigen::Vector3d{
                                   state_interfaces_[3].get_optional().value(),
                                   state_interfaces_[4].get_optional().value(),
                                   state_interfaces_[5].get_optional().value(),
                                 };

    magnetic_field = std::nullopt;
    if (use_magnetometer)
    {
      magnetic_field = q_bi * Eigen::Vector3d{
                                state_interfaces_[6].get_optional().value(),
                                state_interfaces_[7].get_optional().value(),
                                state_interfaces_[8].get_optional().value(),
                              };
    }

    if (!initialised)
    {
      // first run, initialize the filter orientation
      const Eigen::Quaterniond init_q = ecompass(linear_acceleration, magnetic_field);
      filter.setOrientation(init_q.w(), init_q.x(), init_q.y(), init_q.z());
      initialised = true;
    }

    // run the filter update
    if (magnetic_field.has_value())
    {
      filter.madgwickAHRSupdate(
        // gyroscope
        angular_velocity.x(), angular_velocity.y(), angular_velocity.z(),
        // accelerometer
        linear_acceleration.x(), linear_acceleration.y(), linear_acceleration.z(),
        // magnetometer
        magnetic_field->x(), magnetic_field->y(), magnetic_field->z(),
        // sample rate
        period.seconds());
    }
    else
    {
      filter.madgwickAHRSupdateIMU(
        // gyroscope
        angular_velocity.x(), angular_velocity.y(), angular_velocity.z(),
        // accelerometer
        linear_acceleration.x(), linear_acceleration.y(), linear_acceleration.z(),
        // sample rate
        period.seconds());
    }

    // set exported state interfaces

    bool status_ok = true;

    // gyroscope
    status_ok &= ordered_exported_state_interfaces_[0]->set_value(angular_velocity.x());
    status_ok &= ordered_exported_state_interfaces_[1]->set_value(angular_velocity.y());
    status_ok &= ordered_exported_state_interfaces_[2]->set_value(angular_velocity.z());

    // accelerometer
    status_ok &= ordered_exported_state_interfaces_[3]->set_value(linear_acceleration.x());
    status_ok &= ordered_exported_state_interfaces_[4]->set_value(linear_acceleration.y());
    status_ok &= ordered_exported_state_interfaces_[5]->set_value(linear_acceleration.z());

    // orientation
    Eigen::Quaterniond q;
    filter.getOrientation(q.w(), q.x(), q.y(), q.z());
    status_ok &= ordered_exported_state_interfaces_[6]->set_value(q.w());
    status_ok &= ordered_exported_state_interfaces_[7]->set_value(q.x());
    status_ok &= ordered_exported_state_interfaces_[8]->set_value(q.y());
    status_ok &= ordered_exported_state_interfaces_[9]->set_value(q.z());

    // magnetometer
    if (use_magnetometer && magnetic_field.has_value())
    {
      status_ok &= ordered_exported_state_interfaces_[10]->set_value(magnetic_field->x());
      status_ok &= ordered_exported_state_interfaces_[11]->set_value(magnetic_field->y());
      status_ok &= ordered_exported_state_interfaces_[12]->set_value(magnetic_field->z());
    }

    return controller_interface::return_type(!status_ok);
  }

private:
  static Eigen::Quaterniond ecompass(
    const Eigen::Vector3d & linear_acceleration,
    const std::optional<Eigen::Vector3d> magnetic_field = std::nullopt)
  {
    // Compute the orientatoin of the world frame from linear acceleration (gravity) and optionally
    // magnetic field, using a right-handed North-West-Up (NWU) coordinate system with:
    //   X axis pointing North
    //   Y axis pointing West
    //   Z axis pointing Up

    const Eigen::Vector3d up = linear_acceleration.normalized();

    Eigen::Matrix3d R;
    R.col(2) = up;  // Up

    if (magnetic_field.has_value())
    {
      const Eigen::Vector3d west = linear_acceleration.cross(*magnetic_field).normalized();
      const Eigen::Vector3d north = west.cross(linear_acceleration).normalized();
      R.col(0) = north;  // North
      R.col(1) = west;   // West
    }
    else
    {
      // Use arbitrary orthogonal vectors for North (X) and West (Y).
      const double xy2 = std::pow(up.x(), 2) + std::pow(up.y(), 2);
      if (xy2 < 0.01)
      {
        // up is close to z axis
        R.col(0) = Eigen::Vector3d::UnitX();
        R.col(1) = (std::signbit(up.z()) ? -1 : +1) * Eigen::Vector3d::UnitY();
      }
      else
      {
        // general case
        R.col(0) = Eigen::Vector3d{-up.y(), up.x(), 0};
        R.col(1) = Eigen::Vector3d{-up.x() * up.z(), -up.y() * up.z(), xy2};
      }
    }

    // return the pose of the body frame w.r.t. the world frame
    return Eigen::Quaterniond(R).conjugate();
  }

  std::string sensor_name;
  bool use_magnetometer = false;
  std::shared_ptr<ParamListener> param_listener;
  bool initialised = false;

  static constexpr std::array<std::string_view, 10> state_interface_names = {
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
  };

  static constexpr std::array<std::string_view, 3> state_interface_names_magnetometer = {
    // magnetometer
    "magnetic_field.x",
    "magnetic_field.y",
    "magnetic_field.z",
  };

  urdf::Model model;
  // rotation from base to IMU frame
  Eigen::Quaterniond q_bi{1, 0, 0, 0};

  // rotated IMU values
  Eigen::Vector3d angular_velocity;
  Eigen::Vector3d linear_acceleration;
  std::optional<Eigen::Vector3d> magnetic_field = std::nullopt;

  ImuFilter filter;
};

}  // namespace fusion

}  // namespace uav::controllers

PLUGINLIB_EXPORT_CLASS(
  uav::controllers::fusion::FusionMadgwick, controller_interface::ChainableControllerInterface)
