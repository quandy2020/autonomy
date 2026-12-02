/*
 * Copyright 2026 The Openbot Authors
 */

#include "frontend/lidar/imu/imu_ekf.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>

#include "common/math/so3.hpp"
#include "frontend/lidar/imu/imu_step.hpp"
#include "glog/logging.h"

namespace argus {
namespace vxslam {
namespace {

constexpr double kMaxImuStepSec = 0.05;

sensor::ImuData SampleAt(const sensor::ImuData& left,
                         const sensor::ImuData* right, double time) {
  sensor::ImuData sample = left;
  if (right && left.time < time && time <= right->time &&
      right->time - left.time <= kMaxImuStepSec) {
    const double alpha = (time - left.time) / (right->time - left.time);
    sample.angular_velocity += alpha * (right->angular_velocity - left.angular_velocity);
    sample.linear_acceleration +=
        alpha * (right->linear_acceleration - left.linear_acceleration);
  }
  sample.time = time;
  return sample;
}

// Keep only IMU intervals that can cover the overlapping prefix. The
// previous end state was propagated before LiDAR and local BA corrected it.
// Reanchor the retained motion at the corrected state before deskewing.
void RetainOverlap(double scan_begin, double previous_end,
                   const ImuState& corrected, std::vector<ImuState>* poses) {
  if (scan_begin >= previous_end || poses->size() < 2 ||
      poses->back().t != previous_end) {
    poses->clear();
    return;
  }
  const Eigen::Matrix3d correction = corrected.R * poses->back().R.transpose();
  const Eigen::Vector3d old_position = poses->back().p;
  const Eigen::Vector3d velocity_delta = corrected.v - correction * poses->back().v;
  const auto terminal = std::prev(poses->end());
  auto first = terminal;
  while (first != poses->begin()) {
    const auto previous = std::prev(first);
    if (first->t - previous->t > kMaxImuStepSec) break;
    first = previous;
    if (first->t <= scan_begin) break;
  }
  poses->erase(poses->begin(), first);
  poses->pop_back();
  for (auto& head : *poses) {
    head.p = (corrected.p + correction * (head.p - old_position) +
              velocity_delta * (head.t - previous_end)).eval();
    head.v = (correction * head.v + velocity_delta).eval();
    head.R = (correction * head.R).eval();
    head.ba = (correction * head.ba).eval();
  }
}

}  // namespace

void ImuEkf::ImuInit(const std::deque<sensor::ImuData>& imus) {
  for (const sensor::ImuData& imu : imus) {
    const Eigen::Vector3d cur_acc = imu.linear_acceleration;
    const Eigen::Vector3d cur_gyr = imu.angular_velocity;
    if (init_num != 0) {
      mean_acc += (cur_acc - mean_acc) / static_cast<double>(init_num);
      mean_gyr += (cur_gyr - mean_gyr) / static_cast<double>(init_num);
    } else {
      mean_acc = cur_acc;
      mean_gyr = cur_gyr;
      init_num = 1;
    }
    ++init_num;
  }
  if (!imus.empty()) {
    last_imu = imus.back();
  }
}

void ImuEkf::MotionBlur(ImuState* xc, sensor::PointCloudXYZI* pcl_in,
                        std::deque<sensor::ImuData>* imus,
                        const sensor::ImuData* imu_after_end) {
  CHECK(xc != nullptr && pcl_in != nullptr && imus != nullptr);
  imus->push_front(last_imu);
  while (imus->size() > 1 && (*imus)[1].time <= last_pcl_end_time) {
    imus->pop_front();
  }
  // Keep the first sample after the end outside the output window, including
  // when a direct caller supplies it in the batch rather than separately.
  sensor::ImuData batch_lookahead;
  while (imus->size() > 1 && imus->back().time > pcl_end_time) {
    batch_lookahead = imus->back();
    imus->pop_back();
    imu_after_end = &batch_lookahead;
  }
  if (imus->front().time < last_pcl_end_time) {
    const auto* next = imus->size() > 1 ? &(*imus)[1] : imu_after_end;
    imus->front() = SampleAt(imus->front(), next, last_pcl_end_time);
  } else if (imus->front().time > last_pcl_end_time) {
    imus->push_front(SampleAt(imus->front(), nullptr, last_pcl_end_time));
  }
  if (imus->back().time < pcl_end_time) {
    imus->push_back(SampleAt(imus->back(), imu_after_end, pcl_end_time));
  }
  if (last_pcl_end_time - pcl_beg_time > 0.01) {
    LOG(WARNING) << "LiDAR time regress: beg=" << pcl_beg_time
                 << " last_end=" << last_pcl_end_time;
  }

  if (point_notime) {
    imu_poses.clear();
  } else {
    RetainOverlap(pcl_beg_time, last_pcl_end_time, *xc, &imu_poses);
  }
  const std::size_t overlap_count = imu_poses.size();
  Eigen::Vector3d acc_imu = Eigen::Vector3d::Zero();
  Eigen::Vector3d angvel_avr = Eigen::Vector3d::Zero();
  Eigen::Vector3d vel_imu(xc->v);
  Eigen::Vector3d pos_imu(xc->p);
  Eigen::Matrix3d R_imu(xc->R);
  Eigen::Matrix<double, kStateDim, kStateDim> F_x;
  Eigen::Matrix<double, kStateDim, kStateDim> cov_w;
  Eigen::Matrix<double, 6, 1> sample_variances;
  sample_variances << cov_gyr, cov_acc;

  for (auto it = imus->begin(); it + 1 != imus->end(); ++it) {
    const sensor::ImuData& head = *it;
    const sensor::ImuData& tail = *(it + 1);
    const double dt = tail.time - head.time;
    if (!(dt > 0.0) || dt > kMaxImuStepSec) {
      continue;
    }
    angvel_avr = 0.5 * (head.angular_velocity + tail.angular_velocity) - xc->bg;
    const Eigen::Vector3d first_force = head.linear_acceleration * scale_gravity - xc->ba;
    const Eigen::Vector3d last_force = tail.linear_acceleration * scale_gravity - xc->ba;
    const auto step = imu_internal::ProjectImuEndpoints(angvel_avr, first_force,
                                                       last_force, dt);
    acc_imu = R_imu * step.average_body_force + xc->g;
    if (!point_notime) {
      imu_poses.emplace_back(head.time, R_imu, pos_imu, vel_imu, angvel_avr,
                             acc_imu);
    }

    const auto model = imu_internal::LinearizeImuStep(step, R_imu, last_force, dt);
    F_x.setIdentity();
    cov_w.setZero();
    F_x.topLeftCorner<9, 9>() = model.motion;
    F_x.topRightCorner<9, 6>() = -model.measurement;
    cov_w.topLeftCorner<9, 9>().noalias() =
        model.measurement * sample_variances.asDiagonal() * model.measurement.transpose();
    // Both the EKF and the BA preintegrator model bias as a continuous
    // random walk. Its variance accumulates with elapsed time.
    cov_w.block<3, 3>(9, 9).diagonal() = cov_bias_gyr * dt;
    cov_w.block<3, 3>(12, 12).diagonal() = cov_bias_acc * dt;
    xc->cov = F_x * xc->cov * F_x.transpose() + cov_w;

    pos_imu = pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt;
    vel_imu = vel_imu + acc_imu * dt;
    R_imu = R_imu * step.rotation;
  }

  xc->v = vel_imu;
  xc->R = R_imu;
  xc->p = pos_imu;
  xc->t = pcl_end_time;
  // Use the same end measurement at the start of the next scan and in BA.
  last_imu = imus->back();
  last_pcl_end_time = pcl_end_time;
  // Keep the endpoint for the next packet in the sensor's units. The caller
  // hands this owned packet to the initializer and preintegration in SI.
  if (scale_gravity != 1.0) {
    for (auto& imu : *imus) imu.linear_acceleration *= scale_gravity;
  }

  if (point_notime || imu_poses.size() == overlap_count) {
    imu_poses.clear();
    return;
  }
  // Store the propagated end pose separately from interval heads. Do not
  // return old IMU samples in `imus`: preintegration still starts at the
  // previous scan end, and its covariance must advance exactly once.
  imu_poses.emplace_back(pcl_end_time, xc->R, xc->p, xc->v,
                         Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  if (pcl_in->empty()) return;

  const auto earlier = [](const auto& lhs, const auto& rhs) {
    return lhs.curvature < rhs.curvature;
  };
  if (!std::is_sorted(pcl_in->points.begin(), pcl_in->points.end(), earlier)) {
    std::stable_sort(pcl_in->points.begin(), pcl_in->points.end(), earlier);
  }
  std::size_t remaining = pcl_in->points.size();
  for (std::size_t i = imu_poses.size() - 1; i > 0 && remaining > 0;) {
    const ImuState& head = imu_poses[--i];
    const double head_offset = head.t - pcl_beg_time;
    R_imu = head.R;
    acc_imu = head.ba;
    vel_imu = head.v;
    pos_imu = head.p;
    angvel_avr = head.bg;
    while (remaining > 0 &&
           pcl_in->points[remaining - 1].curvature >= head_offset) {
      auto& point = pcl_in->points[--remaining];
      const double dtp = point.curvature - head_offset;
      const Eigen::Matrix3d R_i = R_imu * math::Exp(angvel_avr, dtp);
      const Eigen::Vector3d T_ei =
          pos_imu + vel_imu * dtp + 0.5 * acc_imu * dtp * dtp - xc->p;
      const Eigen::Vector3d P_i(point.x, point.y, point.z);
      const Eigen::Vector3d P_compensate = lid_rot_to_imu.transpose() *
          (xc->R.transpose() *
               (R_i * (lid_rot_to_imu * P_i + lid_offset_to_imu) + T_ei) -
           lid_offset_to_imu);
      point.x = static_cast<float>(P_compensate.x());
      point.y = static_cast<float>(P_compensate.y());
      point.z = static_cast<float>(P_compensate.z());
    }
  }

}

int ImuEkf::Process(ImuState* x_curr, sensor::PointCloudXYZI* pcl_in,
                    std::deque<sensor::ImuData>* imus,
                    const sensor::ImuData* imu_after_end) {
  CHECK(x_curr != nullptr && pcl_in != nullptr && imus != nullptr);
  if (!init_flag) {
    imu_poses.clear();
    ImuInit(*imus);
    scale_gravity = livox_imu_scale && mean_acc.norm() < 2.0
                        ? kGravityMs2 : 1.0;
    x_curr->g = -mean_acc * scale_gravity;
    x_curr->t = pcl_end_time;
    if (init_num > min_init_num) {
      init_flag = true;
      LOG(INFO) << "vxslam scale_gravity=" << scale_gravity
                << " mean_acc_norm=" << mean_acc.norm()
                << " init_num=" << init_num;
    }
    last_pcl_end_time = pcl_end_time;
    return 0;
  }
  if (pcl_end_time <= last_pcl_end_time) {
    LOG(WARNING) << "LiDAR end time did not advance: end=" << pcl_end_time
                 << " last_end=" << last_pcl_end_time;
    return 0;
  }
  MotionBlur(x_curr, pcl_in, imus, imu_after_end);
  return 1;
}

}  // namespace vxslam
}  // namespace argus
