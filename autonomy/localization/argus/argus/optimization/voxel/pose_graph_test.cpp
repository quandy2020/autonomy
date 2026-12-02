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
#include <iostream>
#include <random>
#include "optimization/voxel/pose_graph.hpp"
#include "common/math/so3.hpp"
namespace argus::vxslam::backend {
namespace {

using argus::transform::Rigid3d;
using argus::vxslam::backend::PoseGraph;
double Cost(const PoseGraph& graph) {
 const auto snapshot = graph.Snapshot(); double sum = 0;
 for (const auto& edge : snapshot.edges) {
  const auto residual = edge.T_i_j.inverse() *
      (snapshot.poses.at(edge.from_id).inverse() * snapshot.poses.at(edge.to_id));
  sum += edge.information * (residual.translation().squaredNorm() +
      argus::math::Log(residual.rotation().toRotationMatrix()).squaredNorm());
 }
 return sum;
}
TEST(PoseGraph, NonlinearUpdateDoesNotIncreaseObjective) {
 std::mt19937 generator(42); std::uniform_real_distribution<double> noise(-2, 2);
 for (int trial = 0; trial < 32; ++trial) {
  PoseGraph graph; std::vector<Rigid3d> truth;
  for (int i=0; i<6; ++i) {
   const Eigen::Vector3d t(i, std::sin(i), .1*i);
   const Eigen::Vector3d rotation(.1*i, -.05*i, .2*i);
   truth.emplace_back(t,Eigen::Quaterniond(argus::math::Exp(rotation)));
   Eigen::Vector3d dt(noise(generator),noise(generator),noise(generator));
   Eigen::Vector3d dr(noise(generator),noise(generator),noise(generator));
   graph.AddNode(i,truth.back()*Rigid3d(dt,Eigen::Quaterniond(argus::math::Exp(dr))));
   if(i)graph.AddOdometryEdge(i-1,i,truth[i-1].inverse()*truth[i]);
  }
  for(int i=0;i<4;++i)graph.AddOdometryEdge(i,i+2,truth[i].inverse()*truth[i+2]);
  const Rigid3d anchor = graph.Pose(0);
  const double before=Cost(graph); const auto result=graph.Optimize(1); const double after=Cost(graph);
  ASSERT_TRUE(result.ok) << "trial=" << trial;
  EXPECT_LE(after, before * (1 + 1e-10)) << "trial=" << trial;
  EXPECT_NEAR((anchor.inverse() * graph.Pose(0)).translation().norm(), 0, 1e-12);
  EXPECT_EQ(graph.Snapshot().poses.size(), 6u);
  EXPECT_EQ(graph.Snapshot().edges.size(), 9u);
 }

}

}  // namespace
}  // namespace argus::vxslam::backend
