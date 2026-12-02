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
#include "frontend/lidar/imu/imu_preintegration.hpp"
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

TEST(ImuEkf, DeskewsAnOverlappingSweepAfterTheLastPoseWasCorrected) {
  const Eigen::Vector3d gravity(0, 0, 9.81);
  const Eigen::Vector3d velocity(0.9, 0.1, 0);
  const Eigen::Vector3d angular_velocity(0, 0, 0.7);
  const Eigen::Vector3d landmark(2, -0.7, 0.2);
  const auto measurement = [&](double time) {
    auto imu = MakeImu(time, gravity);
    imu.angular_velocity = angular_velocity;
    return imu;
  };
  ImuEkf ekf;
  ekf.init_flag = true;
  ekf.last_imu = measurement(0.0);
  ekf.pcl_end_time = 0.1;
  ImuState state;
  state.g = -gravity;
  state.v = velocity;
  sensor::PointCloudXYZI cloud;
  std::deque<sensor::ImuData> imu;
  for (int i = 1; i <= 20; ++i) imu.push_back(measurement(i * 0.005));
  ASSERT_EQ(ekf.Process(&state, &cloud, &imu), 1);

  // A correction of the last body pose must also move the saved history.
  const Eigen::Matrix3d rotation = math::Exp(Eigen::Vector3d(0, 0, 0.4));
  state.R = (rotation * state.R).eval();
  state.p = (rotation * state.p + Eigen::Vector3d(1.3, -0.8, 0.5)).eval();
  state.v = (rotation * state.v).eval();
  ekf.pcl_beg_time = 0.0975;
  ekf.pcl_end_time = 0.2;
  imu.clear();
  for (int i = 21; i <= 40; ++i) imu.push_back(measurement(i * 0.005));
  for (double t : {0.098, 0.105, 0.155, 0.1975}) {
    const Eigen::Vector3d raw = math::Exp(angular_velocity, t).transpose() *
                                (landmark - velocity * t);
    sensor::PointType point{};
    point.x = raw.x(); point.y = raw.y(); point.z = raw.z();
    point.curvature = t - ekf.pcl_beg_time;
    cloud.push_back(point);
  }
  ASSERT_EQ(ekf.Process(&state, &cloud, &imu), 1);
  ASSERT_EQ(cloud.size(), 4u);
  EXPECT_DOUBLE_EQ(imu.front().time, 0.1);
  EXPECT_DOUBLE_EQ(imu.back().time, 0.2);
  const Eigen::Vector3d expected = math::Exp(angular_velocity, 0.2).transpose() *
                                   (landmark - velocity * 0.2);
  for (const auto& point : cloud.points) {
    EXPECT_NEAR((Eigen::Vector3d(point.x, point.y, point.z) - expected).norm(),
                0, 1e-6);
  }
}

TEST(ImuEkf, RotationInPlaceDoesNotInventTranslation) {
  ImuEkf ekf;
  ekf.init_flag = true;
  ekf.point_notime = true;
  ekf.pcl_end_time = 1.0;
  const Eigen::Vector3d omega(0.8, -0.4, 0.3);
  const Eigen::Vector3d opposite_gravity(0.0, 0.0, 9.81);
  const auto sample = [&](double time) {
    auto m = MakeImu(time, math::Exp(omega, time).transpose() * opposite_gravity);
    m.angular_velocity = omega;
    return m;
  };
  ekf.last_imu = sample(0.0);
  ImuState state;
  state.g = -opposite_gravity;
  std::deque<sensor::ImuData> samples;
  for (int i = 1; i <= 100; ++i) samples.push_back(sample(i * 0.01));
  sensor::PointCloudXYZI cloud;
  ASSERT_EQ(ekf.Process(&state, &cloud, &samples), 1);
  EXPECT_TRUE(state.R.isApprox(math::Exp(omega, 1.0), 1e-12));
  EXPECT_LT(state.v.norm(), 1e-10);
  EXPECT_LT(state.p.norm(), 1e-10);
}

TEST(ImuEkf, PreintegratesEquivalentPacketsFromGAndSiSensors) {
  ImuEkf ekf_g, ekf_si;
  ekf_g.livox_imu_scale = true;
  ekf_si.livox_imu_scale = true;
  ImuState state_g, state_si;
  sensor::PointCloudXYZI a, b;
  ImuPreintegration pre_g, pre_si;
  for (int frame = 0; frame < 3; ++frame) {
    std::deque<sensor::ImuData> from_g, from_si;
    for (int i = 1; i <= 10; ++i) {
      const double t = (frame * 10 + i) * 0.005;
      const Eigen::Vector3d acceleration(frame == 0 ? 0.0 : 0.25,
                                        0.0, kGravityMs2);
      from_si.push_back(MakeImu(t, acceleration));
      from_g.push_back(MakeImu(t, acceleration / kGravityMs2));
    }
    ekf_g.min_init_num = ekf_si.min_init_num = 3;
    ekf_g.point_notime = ekf_si.point_notime = true;
    ekf_g.pcl_end_time = ekf_si.pcl_end_time = (frame + 1) * 0.05;
    ekf_g.pcl_beg_time = ekf_si.pcl_beg_time = frame * 0.05;
    const int expected = frame == 0 ? 0 : 1;
    ASSERT_EQ(ekf_g.Process(&state_g, &a, &from_g), expected);
    ASSERT_EQ(ekf_si.Process(&state_si, &b, &from_si), expected);
    EXPECT_TRUE(state_g.g.isApprox(state_si.g, 1e-12));
    EXPECT_LT((state_g.p - state_si.p).norm(), 1e-12);
    EXPECT_LT((state_g.v - state_si.v).norm(), 1e-12);
    if (frame != 0) {
      pre_g.PushImu(from_g);
      pre_si.PushImu(from_si);
      EXPECT_NEAR(pre_g.dtime, pre_si.dtime, 1e-12);
      EXPECT_TRUE(pre_g.v_delta.isApprox(pre_si.v_delta, 1e-12));
      EXPECT_TRUE(pre_g.p_delta.isApprox(pre_si.p_delta, 1e-12));
    }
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
