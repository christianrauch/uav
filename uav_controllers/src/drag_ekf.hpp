#pragma once

#include <Eigen/Dense>

namespace uav::estimation
{

/**
 * @brief Attitude and velocity estimator for multirotors using only a gyroscope and accelerometer.
 *
 * Error-state (multiplicative) extended Kalman filter with the nominal state
 *   q   : orientation of the body frame w.r.t. a gravity-aligned world frame (z up)
 *   v   : velocity relative to the air, expressed in the body frame [m/s]
 *   b_g : gyroscope bias [rad/s]
 * and the 9-dimensional error state [δθ, δv, δb_g] with R = R̂ Exp(δθ) (body-frame attitude error).
 *
 * Ground phase (until take-off is detected):
 *   The vehicle is at rest. The accelerometer measures the reaction to gravity and the velocity is
 *   zero. This aligns the tilt (also on sloped ground) and estimates the gyroscope bias, including
 *   the z-axis bias.
 *
 * Flight phase (after take-off, latched):
 *   In flight, the accelerometer does not measure gravity. It measures the specific force of the
 *   thrust (body z) and of the rotor drag (body x/y), as in the Crazyflie EKF (Mueller et al.):
 *     v̇ = -ω × v + Rᵀ g + [-d_x v_x, -d_y v_y, a_z]ᵀ
 *   The accelerometer x/y readings are fused as a measurement of the linear rotor drag
 *   (Leishman et al. 2014, Abeywardena et al. 2013; drag fusion in PX4 EKF2 and ArduPilot EKF3):
 *     a_xy = -D v_xy
 *   A tilt error projects gravity into the predicted velocity, so the drag measurement corrects
 *   the tilt. Since the velocity is relative to the air, a constant wind does not bias the tilt.
 *   The vertical velocity is unobservable; a synthetic zero vertical velocity with a large
 *   uncertainty (as the ArduPilot EKF3 synthetic measurements without aiding) bounds its drift
 *   without affecting the attitude.
 *
 * The heading (yaw) is not observable without a magnetometer and is initialised to zero.
 */
class DragEKF
{
public:
  struct Parameters
  {
    // linear rotor drag coefficients, mass normalised [1/s]
    double drag_x = 0.49;
    double drag_y = 0.29;

    // process noise (PX4 EKF2 / ArduPilot EKF3 defaults)
    double gyro_noise = 0.015;       // [rad/s]
    double accel_noise = 0.35;       // [m/s²]
    double gyro_bias_noise = 0.001;  // [rad/s²]
    double drag_model_noise = 1.0;   // body x/y velocity model error, gusts [m/s²]

    // measurement noise
    double drag_noise = 1.0;                // accelerometer x/y as drag [m/s²]
    double gravity_noise = 0.5;             // ground phase: accelerometer as gravity [m/s²]
    double zero_velocity_noise = 0.1;       // ground phase: zero velocity [m/s]
    double vertical_velocity_noise = 10.0;  // flight phase: synthetic zero vertical velocity [m/s]
    double vertical_velocity_rate = 5.0;    // [Hz]

    // innovation gate for the drag measurement [standard deviations]
    double drag_innovation_gate = 5.0;

    // gyroscope bias limit [rad/s]
    double gyro_bias_limit = 0.15;

    // static alignment before starting the filter [s]
    double alignment_duration = 1.0;

    // take-off detection: low-pass filtered |a| > g + margin for the hold time
    double takeoff_accel_margin = 0.4;  // [m/s²]
    double takeoff_filter_tau = 0.1;    // [s]
    double takeoff_hold_time = 0.1;     // [s]

    // initial standard deviations after alignment
    double initial_tilt_std = 0.05;        // [rad]
    double initial_yaw_std = 0.01;         // [rad]
    double initial_velocity_std = 0.1;     // [m/s]
    double initial_gyro_bias_std = 0.005;  // [rad/s]
  };

  using Vector3 = Eigen::Vector3d;
  using Quaternion = Eigen::Quaterniond;

  DragEKF();
  explicit DragEKF(const Parameters & parameters);

  /// replace the parameters (keeps the state)
  void set_parameters(const Parameters & parameters);

  /// restart with static alignment
  void reset();

  /**
   * @brief process one IMU sample
   * @param gyro angular velocity in the body frame [rad/s]
   * @param accel specific force in the body frame [m/s²]
   * @param dt time since the previous sample [s]
   */
  void update(const Vector3 & gyro, const Vector3 & accel, double dt);

  /// alignment completed and filter running
  bool initialised() const { return initialised_; }

  /// take-off detected, flight model active
  bool in_air() const { return in_air_; }

  /// orientation of the body w.r.t. the world (z up)
  const Quaternion & orientation() const { return q_; }

  /// bias-corrected angular velocity of the last sample [rad/s]
  const Vector3 & angular_velocity() const { return angular_velocity_; }

  /// velocity relative to the air, in the body frame [m/s]
  const Vector3 & velocity() const { return v_; }

  /// gyroscope bias [rad/s]
  const Vector3 & gyro_bias() const { return b_g_; }

  /// error-state covariance
  const Eigen::Matrix<double, 9, 9> & covariance() const { return P_; }

  static constexpr double gravity = 9.80665;

private:
  using Matrix9 = Eigen::Matrix<double, 9, 9>;

  void predict(const Vector3 & accel, double dt);

  template <int M>
  bool correct(
    const Eigen::Matrix<double, M, 9> & H, const Eigen::Matrix<double, M, 1> & residual,
    const Eigen::Matrix<double, M, M> & R_noise, bool attitude_and_bias = true);

  void fuse_ground(const Vector3 & accel);
  void fuse_drag(const Vector3 & accel);
  void fuse_vertical_velocity();
  void detect_takeoff(const Vector3 & accel, double dt);

  Parameters p_;

  // state
  Quaternion q_ = Quaternion::Identity();
  Vector3 v_ = Vector3::Zero();
  Vector3 b_g_ = Vector3::Zero();
  Matrix9 P_ = Matrix9::Identity();

  Vector3 angular_velocity_ = Vector3::Zero();

  // phases
  bool initialised_ = false;
  bool in_air_ = false;

  // alignment
  double align_time_ = 0;
  int align_samples_ = 0;
  Vector3 align_accel_ = Vector3::Zero();
  Vector3 align_gyro_ = Vector3::Zero();

  // take-off detection
  double accel_norm_filtered_ = 0;
  bool accel_norm_filter_init_ = false;
  double takeoff_time_ = 0;

  // vertical velocity fusion timer
  double vertical_velocity_time_ = 0;
};

/// quaternion with zero yaw whose body z-axis is aligned with the measured specific force
Eigen::Quaterniond tilt_from_accel(const Eigen::Vector3d & accel);

}  // namespace uav::estimation
