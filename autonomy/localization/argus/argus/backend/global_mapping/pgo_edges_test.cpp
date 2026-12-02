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

#include "backend/global_mapping/pgo_edges.hpp"

#include <gtest/gtest.h>

#include <memory>
#include <vector>

#include "backend/global_mapping/gtsam_pgo.hpp"
#include "map/voxel/hierarchical_bundle_adjustment.hpp"

namespace argus {
namespace vxslam {
namespace {

TEST(PgoEdges, PushAndBuildPoseGraph) {
  PgoEdges edges;
  Eigen::Matrix<double, 6, 1> information;
  information.setConstant(1e-6);
  edges.Push(0, 1, 0, 5, Eigen::Matrix3d::Identity(),
             Eigen::Vector3d(1.0, 0.0, 0.0), information);
  ASSERT_EQ(edges.edges.size(), 1u);
  EXPECT_EQ(edges.edges[0].ids1[0], 0);

  std::vector<ImuState> poses(3);
  for (int i = 0; i < 3; ++i) {
    poses[static_cast<std::size_t>(i)].p = Eigen::Vector3d(i, 0.0, 0.0);
  }
  backend::PoseGraph graph;
  BuildPoseGraph(&graph, poses, {});
  const backend::OptimizeResult result = graph.Optimize(5);
  EXPECT_TRUE(result.ok);
}

TEST(PgoEdges, RejectsLoopWithIndexOutsideItsSession) {
  backend::PoseGraph graph;
  for (int node = 0; node < 4; ++node) {
    graph.AddNode(node, transform::Rigid3d::Identity());
  }
  const Eigen::Matrix<double, 6, 1> variance =
      Eigen::Matrix<double, 6, 1>::Constant(1e-3);
  PgoEdges loop_edges;
  loop_edges.Push(0, 1, 1, 0, Eigen::Matrix3d::Identity(),
                  Eigen::Vector3d::Zero(), variance);
  // ID 2 does not exist in session 0. A simple base + ID would refer to
  // session 1's node 0 and silently add a different, valid-looking loop.
  loop_edges.Push(0, 1, 2, 1, Eigen::Matrix3d::Identity(),
                  Eigen::Vector3d::Zero(), variance);
  HierarchicalBundleAdjustment::TopDownApplyEdges(
      &graph, loop_edges, PgoEdges{}, {0, 1}, {0, 2, 4});
  const auto graph_snapshot = graph.Snapshot();
  ASSERT_EQ(graph_snapshot.edges.size(), 1u);
  EXPECT_EQ(graph_snapshot.edges.front().from_id, 1);
  EXPECT_EQ(graph_snapshot.edges.front().to_id, 2);
}

TEST(PgoEdges, KeyframeWritebackUsesIdEvenForSparseHistory) {
  ImuState first;
  first.t = 1.0;
  first.p << 1.0, 2.0, 3.0;
  ImuState last;
  last.t = 3.0;
  last.p << 9.0, 8.0, 7.0;
  const std::vector<ScanPosePtr> scans = {
      std::make_shared<ScanPose>(first, nullptr), nullptr,
      std::make_shared<ScanPose>(last, nullptr)};
  ImuState uncorrected;
  uncorrected.p << -1.0, 0.0, 0.0;
  Keyframe sparse(uncorrected);
  sparse.id = 2;
  Keyframe missing(uncorrected);
  missing.id = 1;
  Keyframe out_of_range(uncorrected);
  out_of_range.id = 3;
  Keyframe start(uncorrected);
  start.id = 0;

  SyncKeyframePosesFromScans(scans,
                            {&sparse, nullptr, &missing, &out_of_range, &start});

  EXPECT_EQ(sparse.x0.p, last.p);
  EXPECT_DOUBLE_EQ(sparse.x0.t, last.t);
  EXPECT_EQ(start.x0.p, first.p);
  EXPECT_EQ(missing.x0.p, uncorrected.p);
  EXPECT_EQ(out_of_range.x0.p, uncorrected.p);
}

}  // namespace
}  // namespace vxslam
}  // namespace argus
