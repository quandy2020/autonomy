/*
 * Copyright 2026 The Openbot Authors
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "sensor/sensor_sync.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <utility>

namespace argus {
namespace vxslam {
namespace frontend {

void SensorSync::PushLidar(const sensor::PointCloudXYZI::Ptr& cloud,
                           double header_time) {
  if (!cloud || !std::isfinite(header_time)) {
    return;
  }
  if (cloud->empty()) {
    sensor::PointType pad;
    pad.curvature = 0.0f;
    cloud->push_back(pad);
    pad.curvature = 90.0f;
    cloud->push_back(pad);
  }
  std::sort(cloud->points.begin(), cloud->points.end(),
            [](const sensor::PointType& a, const sensor::PointType& b) {
              return a.curvature < b.curvature;
            });
  while (!cloud->points.empty() && cloud->points.back().curvature > 110.0f) {
    cloud->points.pop_back();
  }
  if (cloud->empty()) {
    sensor::PointType pad;
    pad.curvature = 0.0f;
    cloud->push_back(pad);
    pad.curvature = 90.0f;
    cloud->push_back(pad);
  }
  cloud->width = static_cast<std::uint32_t>(cloud->points.size());
  cloud->height = 1;
  std::lock_guard<std::mutex> lock(mtx_);
  if (!enable_lidar_) {
    return;
  }
  if (last_timestamp_lidar_ >= 0.0 && header_time < last_timestamp_lidar_) {
    std::cerr << "lidar loop back, clear buffer" << std::endl;
    lidar_buffer_.clear();
    loopback_ = true;
  }
  lidar_buffer_.push_back({cloud, header_time, LidarEndTime(*cloud, header_time)});
  last_timestamp_lidar_ = header_time;
  cv_.notify_all();
}

void SensorSync::PushImu(const sensor::ImuData& imu) {
  if (!std::isfinite(imu.time)) {
    return;
  }
  std::lock_guard<std::mutex> lock(mtx_);
  if (!enable_imu_) {
    return;
  }
  if (last_timestamp_imu_ >= 0.0 && imu.time < last_timestamp_imu_) {
    std::cerr << "imu loop back, clear buffer" << std::endl;
    imu_buffer_.clear();
    loopback_ = true;
  }
  imu_buffer_.push_back(imu);
  last_timestamp_imu_ = imu.time;
  cv_.notify_all();
}

bool SensorSync::ConsumeLoopback() {
  std::lock_guard<std::mutex> lock(mtx_);
  const bool hit = loopback_;
  loopback_ = false;
  return hit;
}

void SensorSync::SetLidarPointTimingEnabled(bool enabled) {
  std::lock_guard<std::mutex> lock(mtx_);
  if (lidar_point_timing_enabled_ == enabled) return;
  lidar_point_timing_enabled_ = enabled;
  for (auto& scan : lidar_buffer_) {
    scan.end = LidarEndTime(*scan.cloud, scan.begin);
  }
  cv_.notify_all();
}

bool SensorSync::HasReadyScan() const {
  std::lock_guard<std::mutex> lock(mtx_);
  if (!enable_lidar_ || lidar_buffer_.empty()) return false;
  if (slam_mode_ == kOnlyLo) return true;
  if (slam_mode_ != kOnlyLio) return false;
  return !enable_imu_ || (!imu_buffer_.empty() &&
                         last_timestamp_imu_ > lidar_buffer_.front().end);
}

bool SensorSync::Sync(LidarMeasureGroup& meas) {
  // Inspection and consumption must share one critical section: a producer
  // can clear a queue on timestamp loopback while packaging reads its front.
  std::lock_guard<std::mutex> lock(mtx_);
  if (!enable_lidar_ || lidar_buffer_.empty()) {
    return false;
  }
  if (slam_mode_ == kOnlyLio && enable_imu_ && imu_buffer_.empty()) {
    return false;
  }

  switch (slam_mode_) {
    case kOnlyLio:
      return SyncOnlyLio(meas);
    case kOnlyLo:
      return SyncOnlyLo(meas);
    default:
      return false;
  }
}

double SensorSync::LidarEndTime(const sensor::PointCloudXYZI& cloud,
                               double header_time) const {
  if (!lidar_point_timing_enabled_) {
    return header_time;
  }
  const auto last_firing = std::max_element(
      cloud.points.begin(), cloud.points.end(),
      [](const auto& lhs, const auto& rhs) {
        return lhs.curvature < rhs.curvature;
      });
  const double span_sec = last_firing->curvature / 1000.0;
  return header_time + (span_sec < 1e-6 ? kDefaultScanPeriodSec : span_sec);
}

bool SensorSync::SyncOnlyLio(LidarMeasureGroup& meas) {
  const auto& scan = lidar_buffer_.front();
  if (meas.last_lio_update_time < 0.0) meas.last_lio_update_time = scan.begin;
  meas.lidar = scan.cloud;
  meas.lidar_frame_beg_time = scan.begin;
  meas.lidar_frame_end_time = scan.end;
  meas.cloud_proc_cur = meas.lidar;

  if (enable_imu_ && last_timestamp_imu_ <= meas.lidar_frame_end_time) {
    return false;
  }

  MeasureGroup m;
  m.imu.clear();
  m.lio_time = meas.lidar_frame_end_time;
  while (!imu_buffer_.empty()) {
    if (imu_buffer_.front().time > meas.lidar_frame_end_time) {
      break;
    }
    m.imu.push_back(imu_buffer_.front());
    imu_buffer_.pop_front();
  }
  if (!imu_buffer_.empty()) {
    m.imu_after_end = imu_buffer_.front();
  }
  lidar_buffer_.pop_front();
  cv_.notify_all();

  meas.ekf_phase = kLio;
  meas.measures.clear();
  meas.measures.push_back(m);
  return !enable_imu_ || m.imu.size() > 4;
}

bool SensorSync::SyncOnlyLo(LidarMeasureGroup& meas) {
  const auto& scan = lidar_buffer_.front();
  meas.lidar = scan.cloud;
  meas.lidar_frame_beg_time = scan.begin;
  meas.lidar_frame_end_time = scan.end;
  MeasureGroup m;
  m.lio_time = meas.lidar_frame_end_time;
  lidar_buffer_.pop_front();
  cv_.notify_all();
  meas.ekf_phase = kLo;
  meas.measures.clear();
  meas.measures.push_back(m);
  return true;
}

}  // namespace frontend
}  // namespace vxslam
}  // namespace argus
