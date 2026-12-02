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

#include "frontend/lidar/odometry/point_cov.hpp"

#include <gtest/gtest.h>

#include "frontend/lidar/odometry/downsample.hpp"
#include "common/math/so3.hpp"

namespace argus {
namespace vxslam {
namespace {

sensor::PointCloudXYZI MakeCloud(int size) {
  sensor::PointCloudXYZI cloud;
  for (int i = 0; i < size; ++i) {
    sensor::PointType point;
    point.x = 0.1f * i;
    point.y = 0.f;
    point.z = 1.f;
    point.curvature = 0.01f * i;
    cloud.push_back(point);
  }
  return cloud;
}

TEST(PointCov, BodyVarIsPositiveDefinite) {
  Eigen::Matrix3d var;
  CalcBodyVar(Eigen::Vector3d(1.0, 0.0, 2.0), 0.05f, 0.2f, &var);
  EXPECT_GT(var.norm(), 1e-9);
  EXPECT_GT(var.determinant(), 0.0);
}

TEST(PointCov, InitAndWorldUpdateKeepSize) {
  const sensor::PointCloudXYZI cloud = MakeCloud(5);
  ImuState extrinsic;
  PointVarList vars;
  InitPointVars(extrinsic, cloud, 0.05, 0.2, &vars);
  ASSERT_EQ(vars.size(), 5u);

  ImuState state;
  state.p = Eigen::Vector3d(1.0, 2.0, 3.0);
  VectorList<3> world;
  UpdateWorldVars(state, &vars, &world);
  ASSERT_EQ(world.size(), 5u);
  EXPECT_NEAR(world[0].z(), 4.0, 1e-9);
}

Eigen::Matrix<double, 6, 6> CorrelatedPoseCovariance() {
  Eigen::Matrix<double, 6, 6> factor =
      0.05 * Eigen::Matrix<double, 6, 6>::Identity();
  factor(3, 0) = 0.015;
  factor(4, 1) = -0.012;
  factor(5, 2) = 0.020;
  return factor * factor.transpose();
}

TEST(PointCov, WorldCovarianceIsEquivariantUnderWorldFrameRotation) {
  ImuState state;
  state.R = math::Exp(Eigen::Vector3d(0.2, -0.1, 0.3));
  state.cov.setZero();
  state.cov.block<6, 6>(0, 0) = CorrelatedPoseCovariance();
  PointVar point;
  point.pnt = Eigen::Vector3d(1.2, -0.8, 2.1);
  point.var = 0.001 * Eigen::Matrix3d::Identity();
  PointVarList original{point}, rotated{point};
  const Eigen::Matrix3d rotation =
      math::Exp(Eigen::Vector3d(0.4, 0.5, -0.7));
  ImuState rotated_state = state;
  rotated_state.R = rotation * state.R;
  Eigen::Matrix<double, 6, 6> covariance_frame =
      Eigen::Matrix<double, 6, 6>::Identity();
  covariance_frame.block<3, 3>(3, 3) = rotation;
  rotated_state.cov.block<6, 6>(0, 0) = covariance_frame *
      state.cov.block<6, 6>(0, 0) * covariance_frame.transpose();
  UpdateWorldVars(state, &original, nullptr);
  UpdateWorldVars(rotated_state, &rotated, nullptr);
  const Eigen::Matrix3d expected =
      rotation * original.front().var * rotation.transpose();
  EXPECT_NEAR((rotated.front().var - expected).norm(), 0, 1e-10);
}

TEST(PointCov, WorldCovarianceMatchesNumericalPoseJacobian) {
  ImuState state;
  state.R = math::Exp(Eigen::Vector3d(0.3, -0.2, 0.5));
  state.p = Eigen::Vector3d(0.3, 0.4, 0.5);
  state.cov.setZero();
  const Eigen::Matrix<double, 6, 6> covariance = CorrelatedPoseCovariance();
  state.cov.block<6, 6>(0, 0) = covariance;
  PointVar point;
  point.pnt = Eigen::Vector3d(1.2, -0.8, 2.1);
  point.var = 0.001 * Eigen::Matrix3d::Identity();
  constexpr double epsilon = 1e-6;
  Eigen::Matrix<double, 3, 6> numerical;
  for (int axis = 0; axis < 6; ++axis) {
    ImuState plus = state, minus = state;
    Eigen::Vector3d delta = Eigen::Vector3d::Zero();
    delta[axis % 3] = epsilon;
    if (axis < 3) {
      plus.R = state.R * math::Exp(delta);
      minus.R = state.R * math::Exp(-delta);
    } else {
      plus.p += delta;
      minus.p -= delta;
    }
    const Eigen::Vector3d positive = plus.R * point.pnt + plus.p;
    const Eigen::Vector3d negative = minus.R * point.pnt + minus.p;
    numerical.col(axis) = (positive - negative) / (2 * epsilon);
  }
  const Eigen::Matrix3d expected = state.R * point.var * state.R.transpose() +
      numerical * covariance * numerical.transpose();
  PointVarList propagated{point};
  UpdateWorldVars(state, &propagated, nullptr);
  EXPECT_NEAR((propagated.front().var - expected).norm(), 0, 1e-8);
}

TEST(PointCov, ReprojectionDoesNotAccumulatePoseUncertainty) {
  const auto cloud = MakeCloud(3);
  PointVarList original;
  InitPointVars(ImuState{}, cloud, 0.05, 0.2, &original);
  ImuState state;
  state.R = math::Exp(Eigen::Vector3d(0.4, -0.2, 0.7));
  state.cov.setZero();
  state.cov.block<6, 6>(0, 0) = CorrelatedPoseCovariance();
  PointVarList projected = original;
  UpdateWorldVars(state, &projected, nullptr);
  const PointVarList first = projected;
  UpdateWorldVars(state, &projected, nullptr);
  for (std::size_t i = 0; i < projected.size(); ++i) {
    EXPECT_NEAR((projected[i].var - first[i].var).norm(), 0, 1e-10);
  }
  state.R = math::Exp(Eigen::Vector3d(-0.8, 0.2, 0.6));
  PointVarList fresh = original;
  UpdateWorldVars(state, &fresh, nullptr);
  UpdateWorldVars(state, &projected, nullptr);
  for (std::size_t i = 0; i < projected.size(); ++i) {
    EXPECT_NEAR((projected[i].var - fresh[i].var).norm(), 0, 1e-10);
  }
}

TEST(Downsample, VoxelAverageCollapsesPoints) {
  sensor::PointCloudXYZI cloud = MakeCloud(5);
  DownsampleVoxel(&cloud, 1.0);
  EXPECT_EQ(cloud.size(), 1u);
  EXPECT_NEAR(cloud[0].x, 0.2f, 1e-6);
}

TEST(Downsample, PreservesPointAcquisitionTimes) {
  sensor::PointCloudXYZI cloud;
  const auto add = [&](float x, float time, float intensity) {
    sensor::PointType point;
    point.x = x; point.y = .1f; point.z = .1f;
    point.curvature = time; point.intensity = intensity;
    cloud.push_back(point);
  };
  add(.1f, .02f, 10); add(.2f, .04f, 20); add(1.1f, .09f, 30);
  DownsampleVoxel(&cloud, 1.0);
  ASSERT_EQ(cloud.size(), 2u);
  EXPECT_NEAR(cloud[0].curvature, .03f, 1e-6f);
  EXPECT_NEAR(cloud[1].curvature, .09f, 1e-6f);
  EXPECT_NEAR(cloud[0].intensity, 15.f, 1e-6f);
}

}  // namespace
}  // namespace vxslam
}  // namespace argus
