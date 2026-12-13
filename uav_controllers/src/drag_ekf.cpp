#include "drag_ekf.hpp"

#include <cmath>

namespace uav::estimation
{

namespace
{

Eigen::Matrix3d skew(const Eigen::Vector3d & v)
{
  Eigen::Matrix3d S;
  S << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return S;
}

Eigen::Quaterniond quat_exp(const Eigen::Vector3d & v)
{
  const double angle = v.norm();
  if (angle < 1e-12)
  {
    return Eigen::Quaterniond(1, 0.5 * v.x(), 0.5 * v.y(), 0.5 * v.z()).normalized();
  }
  return Eigen::Quaterniond(Eigen::AngleAxisd(angle, v / angle));
}

}  // namespace

Eigen::Quaterniond tilt_from_accel(const Eigen::Vector3d & accel)
{
  const Eigen::Vector3d up = accel.normalized();
  const double roll = std::atan2(up.y(), up.z());
  const double pitch = std::atan2(-up.x(), std::hypot(up.y(), up.z()));
  return Eigen::Quaterniond(
    Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()));
}

DragEKF::DragEKF() : p_(Parameters{}) {}

DragEKF::DragEKF(const Parameters & parameters) : p_(parameters) {}

void DragEKF::set_parameters(const Parameters & parameters)
{
  const bool restart_drag = parameters.estimate_drag != p_.estimate_drag ||
                            parameters.drag_x != p_.drag_x || parameters.drag_y != p_.drag_y;
  p_ = parameters;
  if (initialised_ && restart_drag)
  {
    init_drag();
  }
}

bool DragEKF::drag_enabled() const { return p_.estimate_drag || (d_.array() > 0).any(); }

void DragEKF::init_drag()
{
  d_ << p_.drag_x, p_.drag_y;
  P_.block<2, N>(9, 0).setZero();
  P_.block<N, 2>(0, 9).setZero();
  if (p_.estimate_drag)
  {
    d_ = d_.cwiseMax(p_.drag_min).cwiseMin(p_.drag_max);
    P_.block<2, 2>(9, 9).diagonal().setConstant(p_.drag_std * p_.drag_std);
  }
}

void DragEKF::reset()
{
  q_ = Quaternion::Identity();
  v_.setZero();
  b_g_.setZero();
  d_.setZero();
  P_.setIdentity();
  angular_velocity_.setZero();
  initialised_ = false;
  in_air_ = false;
  align_time_ = 0;
  align_samples_ = 0;
  align_accel_.setZero();
  align_gyro_.setZero();
  accel_norm_filtered_ = 0;
  accel_norm_filter_init_ = false;
  takeoff_time_ = 0;
  vertical_velocity_time_ = 0;
  drag_accel_sum_.setZero();
  drag_samples_ = 0;
  drag_time_ = 0;
}

void DragEKF::update(const Vector3 & gyro, const Vector3 & accel, double dt)
{
  if (!gyro.allFinite() || !accel.allFinite() || !(dt > 0) || dt > 0.1)
  {
    return;
  }

  if (!initialised_)
  {
    // static alignment: average the specific force (tilt) and angular velocity (bias)
    align_accel_ += accel;
    align_gyro_ += gyro;
    align_samples_++;
    align_time_ += dt;
    angular_velocity_ = gyro;
    if (accel.norm() > 0)
    {
      q_ = tilt_from_accel(accel);
    }
    if (align_time_ < p_.alignment_duration || align_accel_.norm() == 0)
    {
      return;
    }
    q_ = tilt_from_accel(align_accel_ / align_samples_);
    b_g_ = align_gyro_ / align_samples_;
    v_.setZero();
    P_.setZero();
    P_.diagonal().head<9>() << Vector3(
      std::pow(p_.initial_tilt_std, 2), std::pow(p_.initial_tilt_std, 2),
      std::pow(p_.initial_yaw_std, 2)),
      Vector3::Constant(std::pow(p_.initial_velocity_std, 2)),
      Vector3::Constant(std::pow(p_.initial_gyro_bias_std, 2));
    init_drag();
    initialised_ = true;
    return;
  }

  angular_velocity_ = gyro - b_g_;

  detect_takeoff(accel, dt);
  predict(accel, dt);

  if (in_air_)
  {
    if (drag_enabled())
    {
      drag_accel_sum_ += accel.head<2>();
      drag_samples_++;
      drag_time_ += dt;
      if (p_.drag_fusion_rate <= 0 || drag_time_ >= 1.0 / p_.drag_fusion_rate)
      {
        fuse_drag(drag_accel_sum_ / drag_samples_);
        drag_accel_sum_.setZero();
        drag_samples_ = 0;
        drag_time_ = 0;
      }
    }
    vertical_velocity_time_ += dt;
    if (vertical_velocity_time_ >= 1.0 / p_.vertical_velocity_rate)
    {
      vertical_velocity_time_ = 0;
      fuse_vertical_velocity();
    }
  }
  else
  {
    fuse_ground(accel);
  }

  b_g_ = b_g_.cwiseMax(-p_.gyro_bias_limit).cwiseMin(p_.gyro_bias_limit);
  if (p_.estimate_drag)
  {
    d_ = d_.cwiseMax(p_.drag_min).cwiseMin(p_.drag_max);
  }
}

void DragEKF::detect_takeoff(const Vector3 & accel, double dt)
{
  if (in_air_)
  {
    return;
  }
  const double n = accel.norm();
  if (!accel_norm_filter_init_)
  {
    accel_norm_filtered_ = n;
    accel_norm_filter_init_ = true;
  }
  accel_norm_filtered_ += (n - accel_norm_filtered_) * std::min(dt / p_.takeoff_filter_tau, 1.0);
  takeoff_time_ =
    (accel_norm_filtered_ > gravity + p_.takeoff_accel_margin) ? takeoff_time_ + dt : 0.0;
  in_air_ = takeoff_time_ >= p_.takeoff_hold_time;
}

void DragEKF::predict(const Vector3 & accel, double dt)
{
  const Vector3 & w = angular_velocity_;
  const Eigen::Matrix3d Rwb = q_.toRotationMatrix();
  const Vector3 g_b = Rwb.transpose() * Vector3(0, 0, -gravity);

  // specific force model and Jacobian of the velocity dynamics w.r.t. velocity
  Vector3 specific_force;
  Eigen::Matrix3d A_vv = -skew(w);
  Vector3 velocity_noise;
  if (in_air_)
  {
    specific_force << -d_.x() * v_.x(), -d_.y() * v_.y(), accel.z();
    A_vv.diagonal() -= Vector3(d_.x(), d_.y(), 0);
    velocity_noise << p_.drag_model_noise, p_.drag_model_noise, p_.accel_noise;
  }
  else
  {
    specific_force = accel;
    velocity_noise.setConstant(p_.accel_noise);
  }

  const Vector3 v_dot = -w.cross(v_) + g_b + specific_force;

  // error-state transition F = I + A dt
  MatrixN F = MatrixN::Identity();
  F.block<3, 3>(0, 0) -= skew(w) * dt;
  F.block<3, 3>(0, 6) = -Eigen::Matrix3d::Identity() * dt;
  F.block<3, 3>(3, 0) = skew(g_b) * dt;
  F.block<3, 3>(3, 3) += A_vv * dt;
  F.block<3, 3>(3, 6) = -skew(v_) * dt;

  MatrixN Q = MatrixN::Zero();
  Q.diagonal().head<9>() << Vector3::Constant(p_.gyro_noise * p_.gyro_noise * dt),
    velocity_noise.cwiseAbs2() * dt,
    Vector3::Constant(p_.gyro_bias_noise * p_.gyro_bias_noise * dt);
  if (in_air_ && p_.estimate_drag)
  {
    F(3, 9) = -v_.x() * dt;
    F(4, 10) = -v_.y() * dt;
    Q.diagonal().tail<2>().setConstant(p_.drag_walk * p_.drag_walk * dt);
  }

  // nominal state
  v_ += v_dot * dt;
  q_ = (q_ * quat_exp(w * dt)).normalized();

  P_ = F * P_ * F.transpose() + Q;
  P_ = 0.5 * (P_ + P_.transpose());
}

template <int M>
bool DragEKF::correct(
  const Eigen::Matrix<double, M, N> & H, const Eigen::Matrix<double, M, 1> & residual,
  const Eigen::Matrix<double, M, M> & R_noise, bool velocity_only)
{
  const Eigen::Matrix<double, M, M> S = H * P_ * H.transpose() + R_noise;
  Eigen::Matrix<double, N, M> K = P_ * H.transpose() * S.inverse();
  if (!K.allFinite())
  {
    return false;
  }
  if (velocity_only)
  {
    K.template topRows<3>().setZero();
    K.template bottomRows<N - 6>().setZero();
  }

  const Eigen::Matrix<double, N, 1> dx = K * residual;

  // Joseph form (valid for the masked gain)
  const MatrixN IKH = MatrixN::Identity() - K * H;
  P_ = IKH * P_ * IKH.transpose() + K * R_noise * K.transpose();
  P_ = 0.5 * (P_ + P_.transpose());

  // inject the error state
  q_ = (q_ * quat_exp(dx.template head<3>())).normalized();
  v_ += dx.template segment<3>(3);
  b_g_ += dx.template segment<3>(6);
  d_ += dx.template tail<2>();
  return true;
}

void DragEKF::fuse_ground(const Vector3 & accel)
{
  // at rest: specific force = -gravity (in the body frame), velocity = 0
  const Vector3 g_b = q_.toRotationMatrix().transpose() * Vector3(0, 0, -gravity);

  Eigen::Matrix<double, 6, N> H = Eigen::Matrix<double, 6, N>::Zero();
  H.block<3, 3>(0, 0) = -skew(g_b);
  H.block<3, 3>(3, 3).setIdentity();

  Eigen::Matrix<double, 6, 1> residual;
  residual << accel + g_b, -v_;

  Eigen::Matrix<double, 6, 6> R_noise = Eigen::Matrix<double, 6, 6>::Zero();
  R_noise.diagonal() << Vector3::Constant(p_.gravity_noise * p_.gravity_noise),
    Vector3::Constant(p_.zero_velocity_noise * p_.zero_velocity_noise);

  correct<6>(H, residual, R_noise);
}

void DragEKF::fuse_drag(const Eigen::Vector2d & accel_xy)
{
  // sequential fusion of the x/y specific force as linear rotor drag: a_i = -d_i v_i
  const double R_acc = p_.drag_noise * p_.drag_noise;
  for (int i = 0; i < 2; i++)
  {
    if (d_[i] <= 0)
    {
      continue;
    }
    Eigen::Matrix<double, 1, N> H = Eigen::Matrix<double, 1, N>::Zero();
    H(0, 3 + i) = -d_[i];
    if (p_.estimate_drag)
    {
      H(0, 9 + i) = -v_[i];
    }
    const double residual = accel_xy[i] - (-d_[i] * v_[i]);
    const double S = (H * P_ * H.transpose())(0, 0) + R_acc;
    if (residual * residual > std::pow(p_.drag_innovation_gate, 2) * S)
    {
      continue;
    }
    correct<1>(H, Eigen::Matrix<double, 1, 1>(residual), Eigen::Matrix<double, 1, 1>(R_acc));
  }
}

void DragEKF::fuse_vertical_velocity()
{
  // synthetic zero vertical velocity in the world frame, only corrects the velocity
  const Eigen::RowVector3d r3 = q_.toRotationMatrix().row(2);
  Eigen::Matrix<double, 1, N> H = Eigen::Matrix<double, 1, N>::Zero();
  H.block<1, 3>(0, 3) = r3;
  const double residual = -r3.dot(v_);
  correct<1>(
    H, Eigen::Matrix<double, 1, 1>(residual),
    Eigen::Matrix<double, 1, 1>(std::pow(p_.vertical_velocity_noise, 2)), true);
}

}  // namespace uav::estimation
