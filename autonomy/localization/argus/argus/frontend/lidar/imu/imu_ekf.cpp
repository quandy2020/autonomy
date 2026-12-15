/*
 * Copyright 2026 The Openbot Authors
 */

#include "frontend/lidar/imu/imu_ekf.hpp"

#include <algorithm>
#include <cmath>

#include "common/math/so3.hpp"
#include "glog/logging.h"

namespace argus {
namespace vxslam {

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
  (void)imu_after_end;
  imus->push_front(last_imu);
  if (last_pcl_end_time - pcl_beg_time > 0.01) {
    LOG(WARNING) << "LiDAR time regress: beg=" << pcl_beg_time
                 << " last_end=" << last_pcl_end_time;
  }

  imu_poses.clear();
  Eigen::Vector3d acc_imu = Eigen::Vector3d::Zero();
  Eigen::Vector3d angvel_avr = Eigen::Vector3d::Zero();
  Eigen::Vector3d vel_imu(xc->v);
  Eigen::Vector3d pos_imu(xc->p);
  Eigen::Matrix3d R_imu(xc->R);
  Eigen::Matrix<double, kStateDim, kStateDim> F_x;
  Eigen::Matrix<double, kStateDim, kStateDim> cov_w;
  const Eigen::Matrix3d I33 = Eigen::Matrix3d::Identity();

  for (auto it = imus->begin(); it + 1 != imus->end(); ++it) {
    const sensor::ImuData& head = *it;
    const sensor::ImuData& tail = *(it + 1);
    if (tail.time < last_pcl_end_time) {
      continue;
    }
    angvel_avr = 0.5 * (head.angular_velocity + tail.angular_velocity) - xc->bg;
    Eigen::Vector3d acc_avr =
        0.5 * (head.linear_acceleration + tail.linear_acceleration) *
            scale_gravity -
        xc->ba;
    acc_imu = R_imu * acc_avr + xc->g;
    double cur_time = head.time;
    if (cur_time < last_pcl_end_time) {
      cur_time = last_pcl_end_time;
    }
    const double dt = tail.time - cur_time;
    imu_poses.emplace_back(cur_time - pcl_beg_time, R_imu, pos_imu, vel_imu,
                           angvel_avr, acc_imu);

    F_x.setIdentity();
    cov_w.setZero();
    F_x.block<3, 3>(0, 0) = math::Exp(angvel_avr, -dt);
    F_x.block<3, 3>(0, 9) = -I33 * dt;
    F_x.block<3, 3>(3, 6) = I33 * dt;
    F_x.block<3, 3>(6, 0) = -R_imu * math::SkewSymmetric(acc_avr) * dt;
    F_x.block<3, 3>(6, 12) = -R_imu * dt;
    cov_w.block<3, 3>(0, 0).diagonal() = cov_gyr * dt * dt;
    cov_w.block<3, 3>(6, 6) =
        R_imu * cov_acc.asDiagonal() * R_imu.transpose() * dt * dt;
    cov_w.block<3, 3>(9, 9).diagonal() = cov_bias_gyr * dt * dt;
    cov_w.block<3, 3>(12, 12).diagonal() = cov_bias_acc * dt * dt;
    xc->cov = F_x * xc->cov * F_x.transpose() + cov_w;

    pos_imu = pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt;
    vel_imu = vel_imu + acc_imu * dt;
    R_imu = R_imu * math::Exp(angvel_avr, dt);
  }

  const double imu_end_time = imus->back().time;
  const double note = pcl_end_time > imu_end_time ? 1.0 : -1.0;
  const double extra = note * (pcl_end_time - imu_end_time);
  xc->v = vel_imu + note * acc_imu * extra;
  xc->R = R_imu * math::Exp(note * angvel_avr, extra);
  xc->p = pos_imu + note * vel_imu * extra + note * 0.5 * acc_imu * extra * extra;
  xc->t = pcl_end_time;
  const double previous_end = last_pcl_end_time;
  last_imu = imus->back();
  last_pcl_end_time = pcl_end_time;
  imus->front().time = previous_end;
  imus->back().time = pcl_end_time;

  if (point_notime) {
    return;
  }
  if (pcl_in->empty() || imu_poses.empty()) {
    return;
  }
  auto it_pcl = pcl_in->points.end() - 1;
  for (int i = static_cast<int>(imu_poses.size()) - 1; i >= 0; --i) {
    const ImuState& head = imu_poses[static_cast<size_t>(i)];
    R_imu = head.R;
    acc_imu = head.ba;
    vel_imu = head.v;
    pos_imu = head.p;
    angvel_avr = head.bg;
    for (; it_pcl->curvature > head.t; --it_pcl) {
      const double dt = it_pcl->curvature - head.t;
      const Eigen::Matrix3d R_i = R_imu * math::Exp(angvel_avr, dt);
      const Eigen::Vector3d T_ei =
          pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt - xc->p;
      const Eigen::Vector3d P_i(it_pcl->x, it_pcl->y, it_pcl->z);
      const Eigen::Vector3d P_compensate =
          lid_rot_to_imu.transpose() *
          (xc->R.transpose() *
               (R_i * (lid_rot_to_imu * P_i + lid_offset_to_imu) + T_ei) -
           lid_offset_to_imu);
      it_pcl->x = static_cast<float>(P_compensate.x());
      it_pcl->y = static_cast<float>(P_compensate.y());
      it_pcl->z = static_cast<float>(P_compensate.z());
      if (it_pcl == pcl_in->points.begin()) {
        break;
      }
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
