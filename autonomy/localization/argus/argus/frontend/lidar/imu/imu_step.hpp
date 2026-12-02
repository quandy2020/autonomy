/*
 * Copyright 2026 The Openbot Authors
 */
#ifndef ARGUS_FRONTEND_LIDAR_IMU_IMU_STEP_HPP_
#define ARGUS_FRONTEND_LIDAR_IMU_IMU_STEP_HPP_

#include "common/math/so3.hpp"
#include "frontend/lidar/imu/imu_state.hpp"

namespace argus::vxslam::imu_internal {

struct ImuStep {
  Eigen::Vector3d rotation_vector;
  Eigen::Matrix3d rotation;
  // Both bias-corrected endpoint forces, expressed in the interval's first
  // body frame. Gravity is added by the caller in the world frame.
  Eigen::Vector3d average_body_force;
};

inline ImuStep ProjectImuEndpoints(const Eigen::Vector3d& angular_rate,
                                    const Eigen::Vector3d& first_force,
                                    const Eigen::Vector3d& last_force,
                                    double dt) {
  ImuStep step;
  step.rotation_vector = angular_rate * dt;
  step.rotation = math::Exp(step.rotation_vector);
  step.average_body_force = 0.5 * (first_force + step.rotation * last_force);
  return step;
}

struct ImuStepLinearization {
  Eigen::Matrix<double, 9, 9> motion;
  // Shared sample perturbation on the averaged gyro and on both force
  // endpoints; the constant bias Jacobian has the opposite sign.
  Eigen::Matrix<double, 9, 6> measurement;
};

inline ImuStepLinearization LinearizeImuStep(
    const ImuStep& step, const Eigen::Matrix3d& world_from_first,
    const Eigen::Vector3d& last_force, double dt) {
  const Eigen::Matrix3d world_from_last = world_from_first * step.rotation;
  const Eigen::Matrix3d angular = Jr(step.rotation_vector) * dt;
  const Eigen::Matrix3d force_attitude =
      -world_from_first * math::SkewSymmetric(step.average_body_force);
  const Eigen::Matrix3d force_gyro =
      -0.5 * world_from_last * math::SkewSymmetric(last_force) * angular;
  const Eigen::Matrix3d force_accel = 0.5 * (world_from_first + world_from_last);
  const double half_dt_squared = 0.5 * dt * dt;

  ImuStepLinearization result;
  result.motion.setIdentity();
  result.motion.block<3, 3>(0, 0) = step.rotation.transpose();
  result.motion.block<3, 3>(3, 0) = half_dt_squared * force_attitude;
  result.motion.block<3, 3>(3, 6).diagonal().setConstant(dt);
  result.motion.block<3, 3>(6, 0) = dt * force_attitude;
  result.measurement.setZero();
  result.measurement.block<3, 3>(0, 0) = angular;
  result.measurement.block<3, 3>(3, 0) = half_dt_squared * force_gyro;
  result.measurement.block<3, 3>(3, 3) = half_dt_squared * force_accel;
  result.measurement.block<3, 3>(6, 0) = dt * force_gyro;
  result.measurement.block<3, 3>(6, 3) = dt * force_accel;
  return result;
}

}  // namespace argus::vxslam::imu_internal

#endif  // ARGUS_FRONTEND_LIDAR_IMU_IMU_STEP_HPP_
