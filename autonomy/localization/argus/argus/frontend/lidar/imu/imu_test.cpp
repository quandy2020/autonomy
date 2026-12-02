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

#include <gtest/gtest.h>

#include <cmath>
#include <deque>

#include "frontend/lidar/imu/imu_ekf.hpp"
#include "frontend/lidar/imu/imu_state.hpp"
#include "frontend/lidar/odometry/lidar_vendor.hpp"
#include "map/voxel/point_cluster.hpp"

namespace argus {
namespace vxslam {
namespace {

sensor::ImuData MakeImu(double time, const Eigen::Vector3d& accel) {
  sensor::ImuData imu;
  imu.time = time;
  imu.linear_acceleration = accel;
  imu.angular_velocity = Eigen::Vector3d::Zero();
  return imu;
}

TEST(So3, PreservesDerivativeForTinyBiasCorrections) {
  const double epsilon = 1e-8;
  for (int axis = 0; axis < 3; ++axis) {
    Eigen::Vector3d step = Eigen::Vector3d::Zero(); step[axis] = epsilon;
    const Eigen::Matrix3d numerical =
        (math::Exp(step) - math::Exp(-step)) / (2 * epsilon);
    Eigen::Vector3d unit = Eigen::Vector3d::Zero(); unit[axis] = 1;
    EXPECT_NEAR((numerical - math::SkewSymmetric(unit)).norm(), 0, 1e-10);
    EXPECT_GT((math::Exp(step) - Eigen::Matrix3d::Identity()).norm(), 0);
  }
}

TEST(So3, LogRecoversHalfTurnsAboutCoordinateAndObliqueAxes) {
  const double pi = std::acos(-1.0);
  const Eigen::Vector3d axes[] = {Eigen::Vector3d::UnitX(),
                                  Eigen::Vector3d(2, -3, 4).normalized()};
  for (const auto& axis : axes) {
    const Eigen::Matrix3d half_turn =
        2.0 * axis * axis.transpose() - Eigen::Matrix3d::Identity();
    Eigen::Vector3d log = math::Log(half_turn);
    EXPECT_NEAR(log.norm(), pi, 1e-12);
    EXPECT_TRUE(math::Exp(log).isApprox(half_turn, 1e-12));
    for (double delta : {-1e-5, 1e-5}) {
      const Eigen::Matrix3d almost = math::Exp((pi + delta) * axis);
      log = math::Log(almost);
      EXPECT_NEAR(log.norm(), pi - std::abs(delta), 1e-12);
      EXPECT_TRUE(math::Exp(log).isApprox(almost, 1e-12));
    }
  }
}

TEST(ImuEkf, InitializesGravityThenUndistorts) {
  ImuEkf ekf;
  ekf.min_init_num = 5;
  ImuState state;
  sensor::PointCloudXYZI cloud;
  sensor::PointType point;
  point.x = 1.f;
  point.y = 0.f;
  point.z = 0.f;
  point.curvature = 0.05f;
  cloud.push_back(point);

  std::deque<sensor::ImuData> imus;
  for (int i = 0; i < 8; ++i) {
    imus.push_back(MakeImu(0.01 * i, Eigen::Vector3d(0.0, 0.0, 9.8)));
  }
  ekf.pcl_beg_time = 0.0;
  ekf.pcl_end_time = 0.07;
  EXPECT_EQ(ekf.Process(&state, &cloud, &imus), 0);

  for (int i = 0; i < 10; ++i) {
    imus.push_back(MakeImu(0.1 + 0.01 * i, Eigen::Vector3d(0.0, 0.0, 9.8)));
  }
  ekf.pcl_beg_time = 0.1;
  ekf.pcl_end_time = 0.2;
  ekf.Process(&state, &cloud, &imus);
  EXPECT_TRUE(ekf.init_flag);
  EXPECT_NEAR(state.g.z(), -9.8, 1e-6);
}

TEST(ImuEkf, PreservesSlowConstantVelocityWithoutStationaryEvidence) {
  for (double speed : {0.15, -0.15, 0.3}) {
    ImuEkf ekf;
    ekf.init_flag = true;
    ekf.point_notime = true;
    ekf.last_imu = MakeImu(0.0, Eigen::Vector3d(0, 0, 9.81));
    ImuState state;
    state.g = Eigen::Vector3d(0, 0, -9.81);
    state.v = Eigen::Vector3d(speed, 0, 0);
    sensor::PointCloudXYZI cloud;
    for (int scan = 0; scan < 3; ++scan) {
      std::deque<sensor::ImuData> samples;
      for (int i = 1; i <= 20; ++i) {
        samples.push_back(MakeImu(scan * 0.1 + i * 0.005,
                                  Eigen::Vector3d(0, 0, 9.81)));
      }
      ekf.pcl_beg_time = scan * 0.1;
      ekf.pcl_end_time = (scan + 1) * 0.1;
      ASSERT_EQ(ekf.Process(&state, &cloud, &samples), 1);
      EXPECT_NEAR(state.v.x(), speed, 1e-12);
      EXPECT_NEAR(state.p.x(), speed * ekf.pcl_end_time, 1e-12);
    }
  }
}

TEST(ImuEkf, BiasVarianceDependsOnElapsedTimeRatherThanSampleRate) {
  constexpr double kGyroVariancePerSecond = 0.002;
  constexpr double kAccelVariancePerSecond = 0.003;
  const Eigen::Vector3d acceleration(0.0, 0.0, 9.81);
  for (int rate : {100, 400}) {
    ImuEkf ekf;
    ekf.init_flag = true;
    ekf.point_notime = true;
    ekf.pcl_end_time = 1.0;
    ekf.last_imu = MakeImu(0.0, acceleration);
    ekf.cov_gyr.setZero();
    ekf.cov_acc.setZero();
    ekf.cov_bias_gyr.setConstant(kGyroVariancePerSecond);
    ekf.cov_bias_acc.setConstant(kAccelVariancePerSecond);
    ImuState state;
    state.cov.setZero();
    std::deque<sensor::ImuData> samples;
    for (int i = 1; i <= rate; ++i) {
      samples.push_back(MakeImu(static_cast<double>(i) / rate, acceleration));
    }
    sensor::PointCloudXYZI cloud;
    ASSERT_EQ(ekf.Process(&state, &cloud, &samples), 1);
    EXPECT_TRUE((state.cov.block<3, 3>(9, 9).isApprox(
        kGyroVariancePerSecond * Eigen::Matrix3d::Identity(), 1e-12)));
    EXPECT_TRUE((state.cov.block<3, 3>(12, 12).isApprox(
        kAccelVariancePerSecond * Eigen::Matrix3d::Identity(), 1e-12)));
  }
}

TEST(ImuEkf, InterpolatesBothScanBoundariesAndPropagatesTailCovariance) {
  auto moving_sample = [](double time) {
    auto sample = MakeImu(time, Eigen::Vector3d(0.0, 0.0, 9.81 + 4.0 * time));
    sample.angular_velocity.z() = 2.0 * time;
    return sample;
  };
  constexpr double kStart = 0.003;
  ImuEkf ekf;
  ekf.init_flag = true;
  ekf.last_pcl_end_time = kStart;
  ekf.last_imu = moving_sample(0.0);
  ekf.cov_bias_gyr.setZero();
  ekf.cov_gyr.setOnes();
  ImuState state;
  state.g = Eigen::Vector3d(0.0, 0.0, -9.81);
  state.cov.setZero();
  sensor::PointCloudXYZI cloud;
  double start = kStart;
  double expected_yaw_variance = 0.0;
  for (int i = 0; i < 2; ++i) {
    const double raw_time = 0.01 * (i + 1);
    const double end = i == 0 ? 0.015 : 0.026;
    std::deque<sensor::ImuData> samples{moving_sample(raw_time)};
    const auto lookahead = moving_sample(raw_time + 0.01);
    ekf.pcl_beg_time = start;
    ekf.pcl_end_time = end;
    ASSERT_EQ(ekf.Process(&state, &cloud, &samples, &lookahead), 1);
    ASSERT_EQ(samples.size(), 3u);
    EXPECT_DOUBLE_EQ(samples.front().time, start);
    EXPECT_DOUBLE_EQ(samples.back().time, end);
    EXPECT_NEAR(samples.front().angular_velocity.z(), 2 * start, 1e-12);
    EXPECT_NEAR(samples.back().linear_acceleration.z(), 9.81 + 4 * end, 1e-12);
    const double integral = end * end - kStart * kStart;
    EXPECT_NEAR(std::atan2(state.R(1, 0), state.R(0, 0)), integral, 1e-12);
    EXPECT_NEAR(state.v.z(), 2 * integral, 1e-12);
    expected_yaw_variance += std::pow(raw_time - start, 2) +
                             std::pow(end - raw_time, 2);
    EXPECT_NEAR(state.cov(2, 2), expected_yaw_variance, 1e-12);
    start = end;
  }
}

TEST(ImuEkf, DeskewsNonmonotonicPacketTimes) {
  ImuState state;
  state.g = Eigen::Vector3d(0, 0, -9.81);
  state.v = Eigen::Vector3d(0.5, 0, 0);
  sensor::PointCloudXYZI raw;
  const std::vector<double> times{0.075, 0.0, 0.099, 0.035, 0.005};
  const Eigen::Vector3d fixed_world(2, 1, 0.4);
  for (double time : times) {
    const Eigen::Matrix3d rotation =
        math::Exp(Eigen::Vector3d(0, 0, 0.5 * time * time));
    const Eigen::Vector3d measured = rotation.transpose() *
        (fixed_world - Eigen::Vector3d(0.5 * time, 0, 0));
    sensor::PointType point;
    point.x = measured.x(); point.y = measured.y(); point.z = measured.z();
    point.curvature = 1000 * time;
    raw.push_back(point);
  }
  LidarVendorOptions options;
  options.point_filter_num = 1;
  options.blind = 0;
  sensor::PointCloudXYZI cloud;
  ProcessLidarVendor(raw, &cloud, options);
  for (auto& point : cloud.points) point.curvature *= 1e-3;
  ImuEkf ekf;
  ekf.init_flag = true;
  ekf.last_imu = MakeImu(0, Eigen::Vector3d(0, 0, 9.81));
  ekf.pcl_beg_time = 0; ekf.pcl_end_time = 0.1;
  std::deque<sensor::ImuData> samples;
  for (int i = 1; i <= 20; ++i) {
    auto sample = MakeImu(i * 0.005, Eigen::Vector3d(0, 0, 9.81));
    sample.angular_velocity.z() = sample.time; samples.push_back(sample);
  }
  ASSERT_EQ(ekf.Process(&state, &cloud, &samples), 1);
  const Eigen::Vector3d expected = state.R.transpose() *
      (fixed_world - state.p);
  for (const auto& point : cloud.points) {
    EXPECT_NEAR((Eigen::Vector3d(point.x, point.y, point.z) - expected).norm(),
                0, 1e-4);
  }
}

TEST(PointCluster, AccumulatesMoments) {
  PointCluster cluster;
  cluster.Push(Eigen::Vector3d(1, 0, 0));
  cluster.Push(Eigen::Vector3d(0, 1, 0));
  cluster.Push(Eigen::Vector3d(0, 0, 0));
  EXPECT_EQ(cluster.N, 3);
  EXPECT_NEAR(cluster.v.x(), 1.0, 1e-12);
  EXPECT_NEAR(cluster.v.y(), 1.0, 1e-12);
}

}  // namespace
}  // namespace vxslam
}  // namespace argus
