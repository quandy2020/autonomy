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

#include <deque>
#include <memory>
#include <vector>

#include "frontend/lidar/imu/imu_preintegration.hpp"
#include "frontend/lidar/local_mapping/li_ba_optimizer.hpp"
#include "frontend/lidar/local_mapping/lidar_factor.hpp"
#include "map/voxel/sliding_octree.hpp"

namespace argus {
namespace vxslam {
namespace {

TEST(LidarFactor, TrialResidualDoesNotCommitPlaneModel) {
  LidarFactor factor(2);
  std::vector<PointCluster> points(2);
  PointCluster sum, fixed;
  for (int i = 0; i < 2; ++i)
    for (int x = 0; x < 6; ++x) for (int y = 0; y < 6; ++y)
      points[i].push(Eigen::Vector3d(x * .1, y * .1, 0));
  sum = points[0]; sum += points[1];
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(sum.cov());
  Eigen::Vector3d values = eig.eigenvalues();
  Eigen::Matrix3d vectors = eig.eigenvectors();
  factor.push_voxel(points, fixed, 1., values, vectors, sum);
  std::vector<ImuState> trial(2); trial[1].p.z() = .3;
  double residual = 0;
  factor.evaluate_only_residual(trial, 0, 1, residual);
  EXPECT_GT(residual, 0);
  EXPECT_NEAR((factor.pcr_adds[0].v - sum.v).norm(), 0, 1e-12);
  EXPECT_NEAR((factor.eig_values[0] - values).norm(), 0, 1e-12);
  factor.UpdateModels(trial);
  EXPECT_GT((factor.pcr_adds[0].v - sum.v).norm(), 0);
}

TEST(SlidingOctree, CommitsAcceptedPlaneBeforeNextScan) {
  LidarFactor factor(2);
  std::vector<PointCluster> original(2);
  PointCluster sum, fixed;
  for (int i = 0; i < 2; ++i)
    for (int x = 0; x < 6; ++x) for (int y = 0; y < 6; ++y)
      original[i].push(Eigen::Vector3d(0.1 * x, 0.1 * y, 0));
  sum = original[0]; sum += original[1];
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(sum.cov());
  Eigen::Vector3d values = eig.eigenvalues();
  Eigen::Matrix3d vectors = eig.eigenvectors();
  factor.push_voxel(original, fixed, 1, values, vectors, sum);
  SlidingOctree node(0, 2);
  node.isexist = true; node.plane.is_plane = true; node.opt_state = 0;
  node.pcr_add = sum; node.eig_value = values; node.eig_vector = vectors;
  node.cov_add.setZero(); node.plane_update();
  EXPECT_NEAR(node.plane.center.z(), 0, 1e-12);
  std::vector<ImuState> accepted(2); accepted[1].p.z() = 0.05;
  factor.UpdateModels(accepted);
  node.CommitOptimizedModel(factor);
  EXPECT_NEAR(node.plane.center.z(), 0.025, 1e-12);
  EXPECT_NEAR((node.pcr_add.v - factor.pcr_adds[0].v).norm(), 0, 1e-12);
}

TEST(LiBaOptimizer, BuildsDampedHessianFromOnePlane) {
  const int window = 3;
  LidarFactor factor(window);
  std::vector<PointCluster> original(static_cast<std::size_t>(window));
  PointCluster sum;
  for (int i = 0; i < window; ++i) {
    for (int k = 0; k < 30; ++k) {
      original[static_cast<std::size_t>(i)].push(
          Eigen::Vector3d(0.1 * k, 0.05 * (k % 5), 0.0));
    }
    sum += original[static_cast<std::size_t>(i)];
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(sum.cov());
  PointCluster fixed;
  double coefficient = 1.0;
  Eigen::Vector3d eigenvalues = solver.eigenvalues();
  Eigen::Matrix3d eigenvectors = solver.eigenvectors();
  factor.push_voxel(original, fixed, coefficient, eigenvalues, eigenvectors,
                    sum);

  std::vector<ImuState> states(static_cast<std::size_t>(window));
  std::deque<ImuPreintegration*> imus;
  for (int i = 0; i < window - 1; ++i) {
    imus.push_back(new ImuPreintegration());
    imus.back()->AddImu(Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, 9.8),
                        0.1);
    imus.back()->cov.setIdentity();
    imus.back()->cov *= 1e-3;
  }
  imu_coef = 1e-6;
  LiBaOptimizer optimizer;
  Eigen::MatrixXd hessian;
  optimizer.DampingIter(states, factor, imus, &hessian);
  for (ImuPreintegration* pre : imus) {
    delete pre;
  }
  EXPECT_GE(hessian.rows(), window);
}

TEST(LiBaOptimizer, CorrectsObservableBiasWithUncertainInitialState) {
  constexpr int window = 5;
  std::vector<ImuState> states(window);
  LidarFactor factor(window);
  for (int i = 0; i < window; ++i) {
    states[i].g = Eigen::Vector3d(0, 0, -9.81);
    states[i].p = Eigen::Vector3d(0.05 * i, 0, 0);
    states[i].v = Eigen::Vector3d(0.5, 0, 0);
    states[i].cov = 10 * Eigen::Matrix<double, 15, 15>::Identity();
  }
  for (int axis = 0; axis < 3; ++axis) {
    std::vector<PointCluster> clusters(window);
    PointCluster fixed, sum;
    for (int x = 0; x < 10; ++x) for (int y = 0; y < 10; ++y) {
      Eigen::Vector3d world;
      world[axis] = 2;
      world[(axis + 1) % 3] = 0.1 * x;
      world[(axis + 2) % 3] = 0.1 * y;
      fixed.push(world);
      for (int i = 0; i < window; ++i) clusters[i].push(world - states[i].p);
    }
    sum = fixed;
    for (int i = 0; i < window; ++i) {
      PointCluster world; world.transform(clusters[i], states[i]); sum += world;
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(sum.cov());
    Eigen::Vector3d values = eig.eigenvalues();
    Eigen::Matrix3d vectors = eig.eigenvectors();
    factor.push_voxel(clusters, fixed, 100000, values, vectors, sum);
  }
  std::deque<ImuPreintegration*> factors;
  std::vector<std::unique_ptr<ImuPreintegration>> owned;
  for (int i = 0; i < window - 1; ++i) {
    owned.push_back(std::make_unique<ImuPreintegration>());
    auto* measurement = owned.back().get();
    for (int j = 0; j < 40; ++j)
      measurement->AddImu(Eigen::Vector3d::Zero(),
                          Eigen::Vector3d(0.2, 0, 9.81), 0.0025);
    measurement->cov.setIdentity(); measurement->cov *= 1e-4;
    measurement->cov.block<6, 6>(9, 9) *= 10;
    factors.push_back(measurement);
  }
  const double previous_coefficient = imu_coef;
  imu_coef = 1;
  LiBaOptimizer optimizer;
  Eigen::MatrixXd hessian;
  optimizer.DampingIter(states, factor, factors, &hessian);
  imu_coef = previous_coefficient;
  EXPECT_GT(states.front().ba.x(), 0.05);
  EXPECT_LT(states.front().ba.x(), 0.25);
  EXPECT_LT((states.back().p - Eigen::Vector3d(0.2, 0, 0)).norm(), 0.001);
  EXPECT_NEAR(states.front().p.norm(), 0, 1e-12);
  EXPECT_NEAR((states.front().R - Eigen::Matrix3d::Identity()).norm(), 0, 1e-12);
}

}  // namespace
}  // namespace vxslam
}  // namespace argus
