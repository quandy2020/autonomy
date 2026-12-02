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

#include "backend/loop_closure/lidar/triangle_descriptor/triangle_detector.hpp"

#include "backend/loop_closure/lidar/triangle_descriptor/binary_extractor.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <unordered_map>
#include <utility>
#include <vector>

#include "backend/loop_closure/lidar/triangle_descriptor/triangle_verify.hpp"

namespace argus {
namespace vxslam {
namespace loop_closure {
namespace triangle {
namespace {

sensor::PointCloudXYZI MakeThreePlanes(float offset) {
  sensor::PointCloudXYZI cloud;
  for (int plane = 0; plane < 3; ++plane) {
    for (int i = 0; i < 20; ++i) {
      for (int j = 0; j < 20; ++j) {
        sensor::PointType point;
        if (plane == 0) {
          point.x = offset + 0.05f * i;
          point.y = 0.05f * j;
          point.z = 0.f;
        } else if (plane == 1) {
          point.x = offset + 3.f + 0.05f * i;
          point.y = 0.05f * j;
          point.z = 0.f;
        } else {
          point.x = offset + 1.5f + 0.05f * i;
          point.y = 3.f + 0.05f * j;
          point.z = 0.f;
        }
        cloud.push_back(point);
      }
    }
  }
  return cloud;
}

TEST(TriangleDetector, KeepsPlanesWhenBinaryCornersAreUnavailable) {
  TriangleConfig config;
  config.voxel_init_num = 5;
  // The horizontal patches occupy only one projection height bin.
  config.summary_min_thre = 2.f;
  TriangleDetector detector(config);
  std::vector<TriangleDescriptor> descriptors;
  sensor::PointCloudXYZI planes;

  detector.GenerateDescriptors(MakeThreePlanes(0.f), 0, &descriptors, &planes);

  EXPECT_GE(planes.size(), 3u);
  EXPECT_TRUE(descriptors.empty());
  detector.AddDescriptors(descriptors, planes);
  EXPECT_EQ(detector.database_size(), 0);
}

TEST(TriangleDetector, MatchesBinaryTrianglesOutsideTheNearFrameWindow) {
  TriangleConfig config;
  config.voxel_init_num = 5;
  config.skip_near_num = 2;
  TriangleDetector detector(config);
  std::vector<TriangleDescriptor> reference;
  sensor::PointCloudXYZI planes;
  detector.GenerateDescriptors(MakeThreePlanes(0.f), 0, &reference, &planes);
  ASSERT_GE(planes.size(), 3u);
  reference.clear();
  for (int i = 0; i < 6; ++i) {
    auto& descriptor = reference.emplace_back();
    descriptor.binary_a.location = Eigen::Vector3d(i, 0, 0);
    descriptor.binary_b.location = Eigen::Vector3d(i + 1.25, 0, 0);
    descriptor.binary_c.location = Eigen::Vector3d(i, 2.25 + 0.5 * i, 0);
    const auto& a = descriptor.binary_a.location;
    const auto& b = descriptor.binary_b.location;
    const auto& c = descriptor.binary_c.location;
    descriptor.center = (a + b + c) / 3.0;
    descriptor.triangle = Eigen::Vector3d((a - b).norm(), (a - c).norm(),
                                          (b - c).norm());
    std::sort(descriptor.triangle.data(), descriptor.triangle.data() + 3);
    for (auto* corner : {&descriptor.binary_a, &descriptor.binary_b,
                         &descriptor.binary_c}) {
      corner->occupy_array = {true};
      corner->summary = 1;
    }
  }
  detector.AddDescriptors(reference, planes);
  ASSERT_EQ(detector.database_size(), 1);
  EXPECT_FALSE(detector.SearchLoop(reference, planes, 1).ok());

  const auto match = detector.SearchLoop(reference, planes, 100);

  ASSERT_TRUE(match.ok());
  EXPECT_EQ(match.match_frame_id, 0);
  EXPECT_NEAR(match.score, 1.0, 1e-9);
  EXPECT_TRUE(match.transform.first.isZero(1e-9));
  EXPECT_TRUE(match.transform.second.isIdentity(1e-9));
}

TEST(TriangleDetector, FindsValidMatchesInAdjacentSideLengthBins) {
  TriangleConfig config;
  constexpr int kReferenceFrame = 0;
  constexpr int kQueryFrame = 100;
  std::vector<TriangleDescriptor> query;
  std::vector<std::vector<TriangleDescriptor>> stored(1);
  std::unordered_map<int64_t, std::vector<std::pair<int, int>>> index;
  for (int i = 0; i < 6; ++i) {
    auto& descriptor = query.emplace_back();
    const double offset = 0.4 * i;
    descriptor.triangle = Eigen::Vector3d(1.09 + offset, 2.12 + offset,
                                          3.12 + offset);
    descriptor.frame_number = kQueryFrame;
    for (auto* corner : {&descriptor.binary_a, &descriptor.binary_b,
                         &descriptor.binary_c}) {
      corner->summary = 1;
      corner->occupy_array = {true};
    }
    auto& ref = stored.front().emplace_back(descriptor);
    ref.frame_number = kReferenceFrame;
    ref.triangle[0] += 0.02;  // Within the distance gate, across a bin edge.
    const auto key = HashTriangle(ref.triangle, config.std_side_resolution);
    ASSERT_NE(key, HashTriangle(descriptor.triangle,
                                config.std_side_resolution));
    index[key].emplace_back(0, i);
  }

  std::vector<TriangleMatchList> candidates;
  CandidateSelector(query, index, stored, {kReferenceFrame},
                    config.skip_near_num, kQueryFrame, config, &candidates);

  ASSERT_EQ(candidates.size(), 1u);
  EXPECT_EQ(candidates.front().match_frame, 0);
  EXPECT_EQ(candidates.front().match_list.size(), query.size());
}

TEST(TriangleDetector, ProjectsSparseOccupiedCellsAndKeepsFirstTie) {
  TriangleConfig config;
  config.proj_image_resolution = 0.5f;
  config.proj_image_high_inc = 0.5f;
  config.summary_min_thre = 2.f;
  const Eigen::Vector3d projection_x = Eigen::Vector3d(-1, 1, 0).normalized();
  const Eigen::Vector3d projection_y = Eigen::Vector3d(1, 1, 0).normalized();
  sensor::PointCloudXYZI cloud;
  const auto push = [&](double x, double y, double z) {
    const Eigen::Vector3d p = x * projection_x + y * projection_y;
    sensor::PointType point{};
    point.x = static_cast<float>(p.x());
    point.y = static_cast<float>(p.y());
    point.z = static_cast<float>(z);
    cloud.push_back(point);
  };
  push(0.0, 0.0, 0.0);
  for (double x : {0.6, 1.1}) {
    push(x, 0.6, 0.1);
    push(x, 0.6, 1.1);
  }
  push(30.6, 49.1, 0.2);
  push(30.6, 49.1, 2.3);
  std::vector<BinaryDescriptor> descriptors;
  ExtractBinary(Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitZ(), cloud,
                config, &descriptors);
  ASSERT_EQ(descriptors.size(), 2u);
  EXPECT_NEAR(descriptors[0].location.dot(projection_x), 0.6, 1e-5);
  EXPECT_NEAR(descriptors[1].location.dot(projection_x), 30.6, 1e-5);
  EXPECT_EQ(descriptors[0].summary, 2);
  EXPECT_EQ(descriptors[1].summary, 2);
  ASSERT_EQ(descriptors[1].occupy_array.size(), 10u);
  EXPECT_TRUE(descriptors[1].occupy_array[0]);
  EXPECT_TRUE(descriptors[1].occupy_array[4]);
}

}  // namespace
}  // namespace triangle
}  // namespace loop_closure
}  // namespace vxslam
}  // namespace argus
