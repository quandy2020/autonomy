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

#include "map/voxel/hierarchical_bundle_adjustment.hpp"

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <vector>

#include "map/voxel/global_bundle_adjustment_octree.hpp"

namespace argus {
namespace vxslam {
namespace {

// Three nonparallel surfaces form an observable local registration. Sampling
// anew in each sensor frame also exercises bin-boundary changes across revisits.
void FillRevisitTestCloud(const Eigen::Matrix3d& rotation,
                          const Eigen::Vector3d& position, bool floor_only,
                          sensor::PointCloudXYZI* cloud) {
  const auto append = [&](const Eigen::Vector3d& world) {
    const Eigen::Vector3d body = rotation.transpose() * (world - position);
    sensor::PointType point{};
    point.x = static_cast<float>(body.x());
    point.y = static_cast<float>(body.y());
    point.z = static_cast<float>(body.z());
    cloud->push_back(point);
  };
  for (int u = 0; u < 71; ++u) {
    for (int v = 0; v < 67; ++v) {
      const double a = -4.13 + 0.12 * u;
      const double b = -3.79 + 0.12 * v;
      append(Eigen::Vector3d(a, b, -0.21));
      if (!floor_only) {
        append(Eigen::Vector3d(-3.63, a, 0.5 * b + 0.62));
        append(Eigen::Vector3d(a, 3.27, 0.5 * b + 0.62));
      }
    }
  }
}

TEST(HierarchicalBundleAdjustment, RecoversAGeometricallyOverlappingRevisit) {
  ImuState first;
  first.t = 1.0;
  Keyframe reference(first);
  reference.id = 17;
  reference.mp = 0;
  FillRevisitTestCloud(first.R, first.p, false, reference.plptr.get());

  const Eigen::Matrix3d true_rotation =
      Eigen::AngleAxisd(0.035, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d true_position(0.25, -0.18, 0.07);
  ImuState guess;
  guess.t = 50.0;
  guess.R = Eigen::AngleAxisd(0.050, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  guess.p = true_position + Eigen::Vector3d(0.14, 0.08, 0.10);
  Keyframe query(guess);
  query.id = 528;
  query.mp = 0;
  FillRevisitTestCloud(true_rotation, true_position, false, query.plptr.get());

  PgoEdges edges;
  const auto counts = HierarchicalBundleAdjustment::AddSpatialRevisitEdges(
      {&reference, nullptr, &query}, &edges);
  ASSERT_EQ(counts.candidates, 1);
  ASSERT_EQ(counts.accepted, 1);
  ASSERT_EQ(edges.edges.size(), 1u);
  const auto& edge = edges.edges.front();
  ASSERT_EQ(edge.ids1.size(), 1u);
  ASSERT_EQ(edge.ids2.size(), 1u);
  EXPECT_EQ(edge.ids1.front(), reference.id);
  EXPECT_EQ(edge.ids2.front(), query.id);
  EXPECT_LT((edge.tras.front() - true_position).norm(), 0.015);
  EXPECT_LT((edge.rots.front() - true_rotation).norm(), 0.02);

  // Even identical geometry should not proceed to ICP when the estimated
  // view is reversed by a half turn.
  query.x0.R = Eigen::Vector3d(-1.0, -1.0, 1.0).asDiagonal();
  PgoEdges reversed;
  const auto rejected = HierarchicalBundleAdjustment::AddSpatialRevisitEdges(
      {&reference, nullptr, &query}, &reversed);
  EXPECT_EQ(rejected.candidates, 1);
  EXPECT_TRUE(reversed.edges.empty());
}

TEST(HierarchicalBundleAdjustment, RecoversASupportedTurnedRevisit) {
  ImuState origin;
  origin.t = 1.0;
  Keyframe reference(origin);
  reference.id = 101;
  reference.mp = 0;
  FillRevisitTestCloud(origin.R, origin.p, false, reference.plptr.get());

  const Eigen::Matrix3d rotation =
      Eigen::AngleAxisd(3.1, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d translation(0.30, -0.15, 0.09);
  ImuState predicted;
  predicted.t = 45.0;
  predicted.R = Eigen::AngleAxisd(3.11, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  predicted.p = translation + Eigen::Vector3d(0.11, 0.06, 0.085);
  Keyframe query(predicted);
  query.id = 609;
  query.mp = 0;
  FillRevisitTestCloud(rotation, translation, false, query.plptr.get());

  PgoEdges edges;
  const auto counts = HierarchicalBundleAdjustment::AddSpatialRevisitEdges(
      {&reference, nullptr, &query}, &edges);
  ASSERT_EQ(counts.candidates, 1);
  ASSERT_EQ(counts.accepted, 1);
  ASSERT_EQ(edges.edges.size(), 1u);
  const auto& edge = edges.edges.front();
  ASSERT_EQ(edge.ids1.size(), 1u);
  EXPECT_EQ(edge.ids1.front(), reference.id);
  EXPECT_EQ(edge.ids2.front(), query.id);
  EXPECT_LT((edge.tras.front() - translation).norm(), 0.025);
  EXPECT_LT((edge.rots.front() - rotation).norm(), 0.025);
}

TEST(HierarchicalBundleAdjustment, RejectsNearPosesWithDegenerateGeometry) {
  ImuState first;
  Keyframe reference(first);
  reference.id = 17;
  reference.mp = 0;
  FillRevisitTestCloud(first.R, first.p, true, reference.plptr.get());
  ImuState later;
  later.t = 40.0;
  later.p.x() = 0.25;
  Keyframe query(later);
  query.id = 442;
  query.mp = 0;
  FillRevisitTestCloud(later.R, later.p, true, query.plptr.get());
  PgoEdges edges;
  auto counts = HierarchicalBundleAdjustment::AddSpatialRevisitEdges(
      {&reference, nullptr, &query}, &edges);
  EXPECT_EQ(counts.candidates, 1);
  EXPECT_EQ(counts.accepted, 0);
  EXPECT_TRUE(edges.edges.empty());

  query.x0.t = 5.0;
  counts = HierarchicalBundleAdjustment::AddSpatialRevisitEdges(
      {&reference, nullptr, &query}, &edges);
  EXPECT_EQ(counts.candidates, 0);
  EXPECT_TRUE(edges.edges.empty());
}

TEST(HierarchicalBundleAdjustment, PreservesEveryPoseAcrossBoundedWindows) {
  std::vector<ImuState> poses(17);
  std::vector<sensor::PointCloudXYZI> clouds(17);
  for (std::size_t i = 0; i < poses.size(); ++i) {
    poses[i].t = static_cast<double>(i);
    for (int x = 0; x < 25; ++x) for (int y = 0; y < 25; ++y) {
      sensor::PointType p;
      p.x = .1f * x; p.y = .1f * y; p.z = 1;
      clouds[i].push_back(p);
    }
  }
  GlobalBundleAdjustmentConfiguration options;
  options.maximum_dense_window_size = 4;
  options.worker_thread_count = 1;
  options.maximum_iteration_count = 1;
  HierarchicalBundleAdjustment optimizer(options);
  EXPECT_TRUE(std::isfinite(optimizer.Optimize(&poses, clouds)));
  ASSERT_EQ(poses.size(), 17u);
  for (std::size_t i = 0; i < poses.size(); ++i) {
    EXPECT_DOUBLE_EQ(poses[i].t, static_cast<double>(i));
    EXPECT_TRUE(poses[i].p.allFinite());
  }
  options.maximum_dense_window_size = 1;
  EXPECT_THROW(HierarchicalBundleAdjustment{options}, std::invalid_argument);
}

TEST(HierarchicalBundleAdjustment, MergedSubmapContainsAllFramesInOneReference) {
  std::vector<ImuState> poses(2);
  poses[0].R = math::Exp(Eigen::Vector3d(0, 0, .2));
  poses[0].p = Eigen::Vector3d(2, 3, 4);
  poses[1].R = math::Exp(Eigen::Vector3d(0, 0, .5));
  poses[1].p = Eigen::Vector3d(3, 2, 4);
  Keyframe first(poses[0]), second(poses[1]);
  sensor::PointType a, b; a.x = 1; a.y = 0; a.z = 0;
  b.x = 0; b.y = 1; b.z = 0;
  first.plptr->push_back(a); second.plptr->push_back(b);
  const std::vector<Keyframe*> keys{&first, &second};
  const auto merged = HierarchicalBundleAdjustment::MergeKeyframeClouds(poses, keys);
  ASSERT_EQ(merged.size(), 2u);
  EXPECT_NEAR(merged[0].x, 1, 1e-6);
  const Eigen::Vector3d expected = poses[0].R.transpose() *
      (poses[1].R * Eigen::Vector3d(0, 1, 0) + poses[1].p - poses[0].p);
  EXPECT_NEAR(merged[1].x, expected.x(), 1e-6);
  EXPECT_NEAR(merged[1].y, expected.y(), 1e-6);
  EXPECT_NEAR(merged[1].z, expected.z(), 1e-6);
}

TEST(HierarchicalBundleAdjustment, OptimizeReturnsFiniteResidualOnThreeFrames) {
  std::vector<ImuState> poses(3);
  std::vector<sensor::PointCloudXYZI> clouds(3);
  for (int i = 0; i < 3; ++i) {
    poses[static_cast<std::size_t>(i)].p = Eigen::Vector3d(i * 0.5, 0.0, 0.0);
    for (int u = 0; u < 15; ++u) {
      for (int v = 0; v < 15; ++v) {
        sensor::PointType point;
        point.x = 0.1f * u;
        point.y = 0.1f * v;
        point.z = 0.0f;
        clouds[static_cast<std::size_t>(i)].push_back(point);
      }
    }
  }
  HierarchicalBundleAdjustment gba;
  const double residual = gba.Optimize(&poses, clouds);
  EXPECT_TRUE(std::isfinite(residual));
}

}  // namespace
}  // namespace vxslam
}  // namespace argus

namespace argus::vxslam {
namespace {

TEST(HierarchicalBundleAdjustment, VoxelIndexUsesFloorAtNegativeBoundaries) {
  auto configuration =
      std::make_shared<const GlobalBundleAdjustmentOctreeConfiguration>();
  std::unordered_map<map::voxel::VoxelKey,
                     std::unique_ptr<GlobalBundleAdjustmentOctree>>
      voxel_octrees;
  sensor::PointCloudXYZI cloud;
  sensor::PointType point;
  point.x = -1.0f;
  point.y = 0.0f;
  point.z = 0.0f;
  cloud.push_back(point);
  GlobalBundleAdjustmentOctree::InsertPointCloudIntoVoxelMap(
      &voxel_octrees, ImuState{}, cloud, 0, 1, configuration);
  EXPECT_EQ(voxel_octrees.count(map::voxel::VoxelKey(-1, 0, 0)), 1u);
}

TEST(HierarchicalBundleAdjustment, BuildsPlaneWithMoreWorkersThanVoxels) {
  auto configuration =
      std::make_shared<const GlobalBundleAdjustmentOctreeConfiguration>();
  std::unordered_map<map::voxel::VoxelKey,
                     std::unique_ptr<GlobalBundleAdjustmentOctree>>
      voxel_octrees;
  sensor::PointCloudXYZI cloud;
  for (int point_index = 0; point_index < 16; ++point_index) {
    sensor::PointType point;
    point.x = 0.1f * (point_index % 4);
    point.y = 0.1f * (point_index / 4);
    point.z = 0.0f;
    cloud.push_back(point);
  }
  for (int window_index = 0; window_index < 2; ++window_index) {
    GlobalBundleAdjustmentOctree::InsertPointCloudIntoVoxelMap(
        &voxel_octrees, ImuState{}, cloud, window_index, 2, configuration);
  }
  common::ThreadPool pool(2);
  LidarFactor factors(2);
  RebuildVoxelPlaneFactors(&voxel_octrees, &factors, 4, &pool);
  EXPECT_TRUE(voxel_octrees.empty());
  EXPECT_EQ(factors.plvec_voxels.size(), 1u);
}

}  // namespace
}  // namespace argus::vxslam
