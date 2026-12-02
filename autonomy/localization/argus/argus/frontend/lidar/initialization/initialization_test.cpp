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

#include "frontend/lidar/initialization/initialization.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <deque>
#include <initializer_list>

namespace argus {
namespace vxslam {
namespace {

TEST(Initialization, AlignsGravityFromMeanAcceleration) {
  std::deque<sensor::ImuData> imus;
  for (int i = 0; i < 20; ++i) {
    sensor::ImuData imu;
    imu.time = 0.01 * i;
    imu.linear_acceleration = Eigen::Vector3d(0.1, -0.2, 9.7);
    imus.push_back(imu);
  }
  ImuState state;
  ASSERT_TRUE(AlignGravity(imus, &state));
  EXPECT_LT(state.g.z(), 0.0);
  EXPECT_NEAR(state.g.norm(), Eigen::Vector3d(0.1, -0.2, 9.7).norm(), 1e-9);
  EXPECT_TRUE(MotionInitReady(5, 5));
  EXPECT_FALSE(MotionInitReady(4, 5));
}

TEST(Initialization, RequiresIndependentRotationalAndTranslationalSupport) {
  LidarFactor across_planes(1);
  LidarFactor along_normals(1);
  for (int axis = 0; axis < 3; ++axis) {
    const Eigen::Vector3d normal = Eigen::Vector3d::Unit(axis);
    const Eigen::Vector3d u = Eigen::Vector3d::Unit((axis + 1) % 3);
    const Eigen::Vector3d v = Eigen::Vector3d::Unit((axis + 2) % 3);
    for (int i = 0; i < 12; ++i) {
      PointCluster distributed;
      distributed.push(4.0 * normal + (i / 4 - 1.0) * 2.0 * u +
                       (i % 4 - 1.5) * 2.0 * v);
      across_planes.pcr_adds.push_back(distributed);
      PointCluster on_axis;
      on_axis.push((1.0 + 0.1 * i) * normal);
      along_normals.pcr_adds.push_back(on_axis);
      Eigen::Matrix3d basis;
      basis << normal, u, v;
      across_planes.eig_vectors.push_back(basis);
      along_normals.eig_vectors.push_back(basis);
    }
  }
  const Eigen::Vector3d normals = Eigen::Vector3d::Constant(12.0);
  const Eigen::Vector3d center = Eigen::Vector3d::Zero();
  EXPECT_TRUE(initialization_internal::HasIndependentPlaneSupport(
      across_planes, center, normals));
  EXPECT_FALSE(initialization_internal::HasIndependentPlaneSupport(
      along_normals, center, normals));
  EXPECT_FALSE(initialization_internal::HasIndependentPlaneSupport(
      across_planes, center, Eigen::Vector3d(0.0, 0.0, 36.0)));
}

TEST(Initialization, PreservesEveryFiringDuringDeskew) {
  std::deque<sensor::ImuData> imus;
  for (double time : {0.0, 0.01, 0.02}) {
    sensor::ImuData sample;
    sample.time = time;
    sample.linear_acceleration.z() = 9.81;
    imus.push_back(sample);
  }
  ImuState end;
  end.t = 0.02;
  end.p.x() = end.t;
  end.v.x() = 1.0;
  end.g.z() = -9.81;
  const ImuState extrinsic;
  for (const auto times : {std::initializer_list<float>{0.015f, 0.016f, 0.02f},
                           std::initializer_list<float>{0.0f, 0.02f},
                           std::initializer_list<float>{-0.002f, 0.01f, 0.022f}}) {
    sensor::PointCloudXYZI scan;
    for (float time : times) {
      sensor::PointType point{};
      point.x = 1.0f - std::clamp(time, 0.0f, 0.02f);
      point.curvature = time;
      scan.push_back(point);
    }
    PointVarList points;
    MotionBlur(scan, &points, end, end, imus, 0.0, extrinsic, false);
    ASSERT_EQ(points.size(), scan.size());
    for (const PointVar& point : points) {
      EXPECT_NEAR(point.pnt.x(), 1.0 - end.t, 1e-7);
    }
  }
}

}  // namespace
}  // namespace vxslam
}  // namespace argus
