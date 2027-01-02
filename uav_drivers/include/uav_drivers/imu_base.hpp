#pragma once
#include <Eigen/Geometry>
#include <hardware_interface/sensor_interface.hpp>

namespace uav::drivers
{

namespace imu
{

class IMUInterfaceBase : public hardware_interface::SensorInterface
{
public:
  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  std::vector<hardware_interface::InterfaceDescription>
  export_unlisted_state_interface_descriptions() override;

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & /*previous_state*/) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

protected:
  struct
  {
    Eigen::Vector3d angular_velocity = {0, 0, 0};
    Eigen::Vector3d linear_acceleration = {0, 0, 0};
    std::optional<Eigen::Vector3d> magnetic_field;
    std::optional<double> temperature;
  } imu;

  virtual bool read_imu_data() = 0;

  virtual bool init_driver() = 0;

  virtual bool deinit_driver() = 0;

private:
  static constexpr double g0 = 9.80665;                      // m/s^2
  static constexpr double deg2rad = std::numbers::pi / 180;  // rad/s per deg/s

  static constexpr char read_errors_name[] = "read_errors";

  std::string sensor_name;
  uint32_t read_errors = 0;
  std::optional<Eigen::Vector3d> calib_gyroscope;
  std::optional<Eigen::Affine3d> calib_accelerometer;
  std::optional<Eigen::Affine3d> calib_magnetometer;
};

}  // namespace imu

}  // namespace uav::drivers
