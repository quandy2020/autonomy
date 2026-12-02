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

/**
 * @file sensor_sync.hpp
 * @brief LiDAR / IMU package sync for Voxel-SLAM (LIO / LO).
 */

#ifndef ARGUS_FRONTEND_SENSOR_SYNC_HPP_
#define ARGUS_FRONTEND_SENSOR_SYNC_HPP_

#include <condition_variable>
#include <deque>
#include <mutex>

#include "common/macros.hpp"
#include "sensor/imu_types.hpp"
#include "sensor/point_types.hpp"
#include "sensor/states.hpp"

namespace argus {
namespace vxslam {
namespace frontend {

/**
 * @brief Buffers LiDAR / IMU streams and packs @ref LidarMeasureGroup packages.
 */
class SensorSync {
 public:
  ARGUS_SHARED_PTR_DEFINITIONS(SensorSync);

  /**
   * @brief Select packaging policy.
   * @param[in] mode One of @c kOnlyLio / @c kOnlyLo.
   */
  void SetSlamMode(SlamMode mode) {
    std::lock_guard<std::mutex> lock(mtx_);
    slam_mode_ = mode;
  }

  /**
   * @brief Enable or disable LiDAR stream contribution.
   * @param[in] enable True to accept @ref PushLidar; false ignores pushes.
   */
  void SetLidarEnabled(bool enable) {
    std::lock_guard<std::mutex> lock(mtx_);
    enable_lidar_ = enable;
  }

  /**
   * @brief Enable or disable IMU stream contribution.
   * @param[in] enable True to accept @ref PushImu; false ignores pushes.
   */
  void SetImuEnabled(bool enable) {
    std::lock_guard<std::mutex> lock(mtx_);
    enable_imu_ = enable;
  }

  /** @brief Use the message timestamp for an instantaneous or deskewed cloud. */
  void SetLidarPointTimingEnabled(bool enabled);

  /**
   * @brief Enqueue a LiDAR sweep.
   * @param[in] cloud       Body-frame cloud (shared ownership).
   * @param[in] header_time Cloud timestamp in seconds (sweep start for timed points).
   */
  void PushLidar(const sensor::PointCloudXYZI::Ptr& cloud, double header_time);

  /**
   * @brief Enqueue one IMU sample.
   * @param[in] imu Timestamped accel / gyro in the IMU body frame.
   */
  void PushImu(const sensor::ImuData& imu);

  /**
   * @brief Try to assemble one complete measure package.
   * @param[out] meas Filled when a complete package is ready.
   * @return True when @p meas holds a complete package; false if more data
   *         is needed.
   */
  bool Sync(LidarMeasureGroup& meas);

  /** @brief Check pending scan readiness without consuming sensor data. */
  bool HasReadyScan() const;

  /**
   * @brief Consume the sticky loopback flag (timestamp went backwards).
   * @return True if a sensor stream restarted since the last consume.
   */
  bool ConsumeLoopback();

  /** @return Last accepted LiDAR header time, or -1. */
  double LastLidarTimestamp() const {
    std::lock_guard<std::mutex> lock(mtx_);
    return last_timestamp_lidar_;
  }

  /** @return Last accepted IMU sample time, or -1. */
  double LastImuTimestamp() const {
    std::lock_guard<std::mutex> lock(mtx_);
    return last_timestamp_imu_;
  }

  /** @return Mutex guarding the internal buffers. */
  std::mutex& mutex() { return mtx_; }

  /** @return Condition variable notified on each successful push. */
  std::condition_variable& cv() { return cv_; }

 private:
  // Packaging helpers are called with mtx_ held by Sync.
  bool SyncOnlyLio(LidarMeasureGroup& meas);
  bool SyncOnlyLo(LidarMeasureGroup& meas);
  double LidarEndTime(const sensor::PointCloudXYZI& cloud,
                      double header_time) const;

  SlamMode slam_mode_ = kOnlyLio;
  bool enable_lidar_ = true;
  bool enable_imu_ = true;
  bool lidar_point_timing_enabled_ = true;
  bool loopback_ = false;
  double last_timestamp_lidar_ = -1.0;
  double last_timestamp_imu_ = -1.0;
  /** Default sweep length when points lack relative time (curvature). */
  static constexpr double kDefaultScanPeriodSec = 0.1;

  struct QueuedScan {
    sensor::PointCloudXYZI::Ptr cloud;
    double begin;
    double end;
  };
  std::deque<QueuedScan> lidar_buffer_;
  std::deque<sensor::ImuData> imu_buffer_;

  mutable std::mutex mtx_;
  std::condition_variable cv_;
};

}  // namespace frontend
}  // namespace vxslam
}  // namespace argus

#endif  // ARGUS_FRONTEND_SENSOR_SYNC_HPP_
