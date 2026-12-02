/*
 * Copyright 2026 The Openbot Authors
 */
#include "map/voxel/hierarchical_bundle_adjustment.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "common/math/kdtree.hpp"
#include "common/math/so3.hpp"
#include "common/transform/rigid_transform.hpp"
#include "frontend/lidar/local_mapping/lidar_factor.hpp"
#include "frontend/lidar/odometry/normal_icp.hpp"
#include "glog/logging.h"
#include "map/voxel/global_bundle_adjustment_octree.hpp"

namespace argus {
namespace vxslam {
namespace {

constexpr double kRevisitRadius = 1.5;
constexpr double kMinRevisitTime = 30.0;
constexpr double kMaxSeedAngle = 0.8;
constexpr std::size_t kMaxRevisitCandidates = 3;
// Consecutive level-2 submaps share half their input frames.
constexpr std::size_t kRevisitStride = 2;
using RevisitTransform = std::pair<Eigen::Vector3d, Eigen::Matrix3d>;
using RevisitCandidate = std::pair<double, std::size_t>;

struct RevisitPlaneSet {
  sensor::PointCloudXYZI cloud;
  math::KdTree index;
};

map::voxel::VoxelKey RevisitCell(const Eigen::Vector3d& point, double width) {
  return {static_cast<int64_t>(std::floor(point.x() / width)),
          static_cast<int64_t>(std::floor(point.y() / width)),
          static_cast<int64_t>(std::floor(point.z() / width))};
}

std::unique_ptr<RevisitPlaneSet> BuildRevisitPlanes(const Keyframe& frame) {
  auto planes = std::make_unique<RevisitPlaneSet>();
  if (!frame.plptr) return planes;
  std::unordered_map<map::voxel::VoxelKey, PointCluster> moments;
  for (const auto& sample : frame.plptr->points) {
    const Eigen::Vector3d point(sample.x, sample.y, sample.z);
    if (point.allFinite()) {
      moments[RevisitCell(point, 1.0)].push(point);
    }
  }
  std::vector<Eigen::Vector3d> centers;
  for (const auto& entry : moments) {
    const auto& cluster = entry.second;
    if (cluster.N < 8) continue;
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(cluster.cov());
    if (eigen.info() != Eigen::Success || eigen.eigenvalues()[1] < 0.004 ||
        eigen.eigenvalues()[0] > std::min(0.01, 0.18 * eigen.eigenvalues()[1])) {
      continue;
    }
    const Eigen::Vector3d center = cluster.v / cluster.N;
    const Eigen::Vector3d normal = eigen.eigenvectors().col(0);
    sensor::PointType point{};
    point.x = static_cast<float>(center.x());
    point.y = static_cast<float>(center.y());
    point.z = static_cast<float>(center.z());
    point.normal_x = static_cast<float>(normal.x());
    point.normal_y = static_cast<float>(normal.y());
    point.normal_z = static_cast<float>(normal.z());
    planes->cloud.push_back(point);
    centers.emplace_back(point.x, point.y, point.z);
  }
  if (!centers.empty()) planes->index.SetInput(centers);
  return planes;
}

struct PlaneOverlap {
  double fraction = 0.0;
  double rmse = std::numeric_limits<double>::infinity();
  double weakest_normal_count = 0.0;
};

PlaneOverlap ScoreRevisit(const RevisitPlaneSet& source,
                          const RevisitPlaneSet& target,
                          const RevisitTransform& fit) {
  PlaneOverlap overlap;
  if (source.cloud.empty() || target.cloud.empty()) return overlap;
  Eigen::Matrix3d normal_information = Eigen::Matrix3d::Zero();
  std::vector<int> indices(1);
  std::vector<float> distances(1);
  double squared_error = 0.0;
  int count = 0;
  for (const auto& point : source.cloud.points) {
    const Eigen::Vector3d local(point.x, point.y, point.z);
    const Eigen::Vector3d query = fit.second * local + fit.first;
    if (target.index.NearestKSearch(query, 1, &indices, &distances) <= 0 ||
        distances.front() > 0.75 * 0.75) {
      continue;
    }
    const auto& match = target.cloud.points[indices.front()];
    const Eigen::Vector3d n(match.normal_x, match.normal_y, match.normal_z);
    const Eigen::Vector3d src_normal =
        fit.second * Eigen::Vector3d(point.normal_x, point.normal_y,
                                     point.normal_z);
    if (std::abs(src_normal.dot(n)) < 0.97) continue;
    const Eigen::Vector3d center(match.x, match.y, match.z);
    const double residual = n.dot(query - center);
    if (std::abs(residual) > 0.12) continue;
    normal_information.noalias() += n * n.transpose();
    squared_error += residual * residual;
    ++count;
  }
  if (count < 30) return overlap;
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(
      normal_information, Eigen::EigenvaluesOnly);
  if (eigen.info() != Eigen::Success) return overlap;
  overlap.fraction = static_cast<double>(count) / source.cloud.size();
  overlap.rmse = std::sqrt(squared_error / count);
  overlap.weakest_normal_count = eigen.eigenvalues()[0];
  return overlap;
}

RevisitTransform InverseRevisitTransform(const RevisitTransform& transform) {
  const Eigen::Matrix3d rotation = transform.second.transpose();
  return {Eigen::Vector3d(-rotation * transform.first), rotation};
}

std::optional<std::pair<double, RevisitTransform>> VerifyRevisit(
    const RevisitPlaneSet& source, const RevisitPlaneSet& target,
    const RevisitTransform& seed) {
  if (source.cloud.size() < 45 || target.cloud.size() < 45) {
    return std::nullopt;
  }
  auto fit = seed;
  auto reverse_fit = InverseRevisitTransform(seed);
  if (!NormalIcp(source.cloud, target.cloud, &fit, 0.01) ||
      !NormalIcp(target.cloud, source.cloud, &reverse_fit, 0.01) ||
      !fit.first.allFinite() || !fit.second.allFinite() ||
      !reverse_fit.first.allFinite() || !reverse_fit.second.allFinite()) {
    return std::nullopt;
  }
  const Eigen::Vector3d round_trip =
      reverse_fit.second * fit.first + reverse_fit.first;
  const double round_angle = math::Log(
      Eigen::Matrix3d(reverse_fit.second * fit.second)).norm();
  const double seed_angle = math::Log(
      Eigen::Matrix3d(seed.second.transpose() * fit.second)).norm();
  // Reject a fit that moves too far from the seed or disagrees with its
  // independently solved reverse registration.
  if ((fit.first - seed.first).norm() > 0.5 || seed_angle > 0.1 ||
      round_trip.norm() > 0.045 || round_angle > 0.02) {
    return std::nullopt;
  }
  const auto fwd = ScoreRevisit(source, target, fit);
  const auto rev = ScoreRevisit(target, source, InverseRevisitTransform(fit));
  const double score = std::min(fwd.fraction, rev.fraction);
  if (score < 0.28 || std::max(fwd.rmse, rev.rmse) > 0.063 ||
      std::min(fwd.weakest_normal_count, rev.weakest_normal_count) < 2.5) {
    return std::nullopt;
  }
  return std::pair<double, RevisitTransform>(score, std::move(fit));
}

GlobalBundleAdjustmentOctreeConfiguration MakeOctreeConfiguration(
    const GlobalBundleAdjustmentConfiguration& configuration) {
  GlobalBundleAdjustmentOctreeConfiguration octree_configuration;
  octree_configuration.voxel_size = configuration.voxel_size;
  octree_configuration.minimum_eigenvalue = configuration.minimum_eigenvalue;
  octree_configuration.eigenvalue_thresholds =
      configuration.eigenvalue_thresholds;
  octree_configuration.maximum_octree_layer =
      configuration.maximum_octree_layer;
  for (double& threshold : octree_configuration.eigenvalue_thresholds) {
    if (threshold > 1e-9) {
      threshold = 1.0 / threshold;
    }
  }
  return octree_configuration;
}

double OptimizeClouds(const GlobalBundleAdjustmentConfiguration& configuration,
                      common::ThreadPoolInterface* thread_pool,
                      std::vector<ImuState>* poses,
                      const std::function<const sensor::PointCloudXYZI&(std::size_t)>& cloud_accessor) {
  if (thread_pool == nullptr || poses == nullptr || poses->empty() ||
      poses->size() >
          static_cast<std::size_t>(std::numeric_limits<int>::max() / 6)) {
    return -1.0;
  }
  const auto limit = static_cast<std::size_t>(configuration.maximum_dense_window_size);
  if (poses->size() > limit) {
    std::vector<ImuState> refined = *poses;
    double residual = 0;
    const std::size_t stride = std::max<std::size_t>(1, limit / 2);
    for (std::size_t begin = 0; begin < refined.size(); begin += stride) {
      const auto end = std::min(begin + limit, refined.size());
      std::vector<ImuState> window(refined.begin() + begin, refined.begin() + end);
      const double value = OptimizeClouds(configuration, thread_pool, &window,
          [&](std::size_t index) -> const sensor::PointCloudXYZI& {
            return cloud_accessor(begin + index);
          });
      if (!std::isfinite(value) || value < 0) return -1.0;
      residual += value;
      std::copy(window.begin(), window.end(), refined.begin() + begin);
      if (end == refined.size()) break;
    }
    *poses = std::move(refined);
    return residual;
  }
  const auto octree_configuration =
      std::make_shared<const GlobalBundleAdjustmentOctreeConfiguration>(
          MakeOctreeConfiguration(configuration));
  const int window_size = static_cast<int>(poses->size());

  double last_residual = 0.0;
  for (int iteration_index = 0;
       iteration_index < configuration.maximum_iteration_count;
       ++iteration_index) {
    std::unordered_map<map::voxel::VoxelKey,
                       std::unique_ptr<GlobalBundleAdjustmentOctree>>
        voxel_octrees;
    for (int window_index = 0; window_index < window_size; ++window_index) {
      GlobalBundleAdjustmentOctree::InsertPointCloudIntoVoxelMap(
          &voxel_octrees, (*poses)[static_cast<size_t>(window_index)],
          cloud_accessor(static_cast<size_t>(window_index)), window_index,
          window_size, octree_configuration);
    }
    LidarFactor plane_factors(window_size);
    RebuildVoxelPlaneFactors(&voxel_octrees, &plane_factors,
                             configuration.worker_thread_count, thread_pool);
    if (plane_factors.plvec_voxels.size() < 5) {
      std::cerr << "HierarchicalBundleAdjustment: too few voxels\n";
      return last_residual;
    }
    LidarBaOptimizer optimizer;
    std::vector<double> residual_history;
    Eigen::MatrixXd hessian;
    optimizer.DampingIter(*poses, plane_factors, &hessian, residual_history,
                          /*maximum_iteration_count=*/3,
                          /*is_display=*/false);
    if (!residual_history.empty()) {
      last_residual = residual_history.back();
    }
  }
  return last_residual;
}

GlobalBundleAdjustmentConfiguration ValidateConfiguration(
    GlobalBundleAdjustmentConfiguration configuration) {
  if (!std::isfinite(configuration.voxel_size) ||
      configuration.voxel_size <= 0.0 ||
      !std::isfinite(configuration.minimum_eigenvalue) ||
      configuration.minimum_eigenvalue < 0.0 ||
      configuration.maximum_octree_layer < 0 ||
      configuration.maximum_iteration_count < 0 ||
      configuration.worker_thread_count <= 0 ||
      configuration.maximum_dense_window_size < 2 ||
      configuration.maximum_dense_window_size > 256) {
    throw std::invalid_argument("invalid hierarchical BA configuration");
  }
  for (double threshold : configuration.eigenvalue_thresholds) {
    if (!std::isfinite(threshold) || threshold <= 0.0) {
      throw std::invalid_argument(
          "invalid hierarchical BA eigenvalue threshold");
    }
  }
  return configuration;
}

}  // namespace

HierarchicalBundleAdjustment::HierarchicalBundleAdjustment(
    GlobalBundleAdjustmentConfiguration configuration)
    : configuration_(ValidateConfiguration(std::move(configuration))),
      thread_pool_(
          static_cast<std::size_t>(configuration_.worker_thread_count)) {}

double HierarchicalBundleAdjustment::Optimize(
    std::vector<ImuState>* poses,
    const std::vector<sensor::PointCloudXYZI>& clouds) {
  if (poses == nullptr || poses->size() != clouds.size()) {
    return -1.0;
  }
  return OptimizeClouds(
      configuration_, &thread_pool_, poses,
      [&clouds](std::size_t index) -> const sensor::PointCloudXYZI& {
        return clouds[index];
      });
}

double HierarchicalBundleAdjustment::Optimize(
    std::vector<ImuState>* poses,
    const std::vector<std::shared_ptr<const sensor::PointCloudXYZI>>& clouds) {
  if (poses == nullptr || poses->size() != clouds.size()) {
    return -1.0;
  }
  for (const auto& cloud : clouds) {
    if (!cloud) {
      return -1.0;
    }
  }
  return OptimizeClouds(
      configuration_, &thread_pool_, poses,
      [&clouds](std::size_t index) -> const sensor::PointCloudXYZI& {
        return *clouds[index];
      });
}

void HierarchicalBundleAdjustment::AddEdgesFromHierarchicalBundleAdjustment(
    std::vector<ImuState>* poses, const std::vector<Keyframe*>& keyframes,
    PgoEdges* bundle_adjustment_edges, const std::vector<int>& session_ids,
    int maximum_iteration_count, int worker_thread_count) {
  if (poses == nullptr || bundle_adjustment_edges == nullptr ||
      poses->size() != keyframes.size()) {
    return;
  }
  std::unordered_set<int> selected_session_ids(session_ids.begin(),
                                               session_ids.end());
  std::vector<Keyframe*> selected_keyframes;
  std::vector<ImuState> selected_poses;
  std::vector<std::size_t> selected_pose_indices;
  selected_keyframes.reserve(keyframes.size());
  selected_poses.reserve(keyframes.size());
  selected_pose_indices.reserve(keyframes.size());
  for (std::size_t keyframe_index = 0; keyframe_index < keyframes.size();
       ++keyframe_index) {
    Keyframe* keyframe = keyframes[keyframe_index];
    if (keyframe == nullptr || keyframe->mp < 0 ||
        selected_session_ids.count(keyframe->mp) == 0) {
      continue;
    }
    selected_keyframes.push_back(keyframe);
    selected_poses.push_back((*poses)[keyframe_index]);
    selected_pose_indices.push_back(keyframe_index);
  }
  if (selected_keyframes.size() >
      static_cast<std::size_t>(std::numeric_limits<int>::max() / 6)) {
    return;
  }
  const int window_size = static_cast<int>(selected_keyframes.size());
  if (window_size < 2) {
    return;
  }

  const auto limit = static_cast<std::size_t>(configuration_.maximum_dense_window_size);
  if (selected_keyframes.size() > limit) {
    const auto stride = std::max<std::size_t>(1, limit / 2);
    for (std::size_t begin = 0; begin < selected_keyframes.size(); begin += stride) {
      const auto end = std::min(begin + limit, selected_keyframes.size());
      std::vector<ImuState> window(selected_poses.begin() + begin, selected_poses.begin() + end);
      std::vector<Keyframe*> keys(selected_keyframes.begin() + begin, selected_keyframes.begin() + end);
      AddEdgesFromHierarchicalBundleAdjustment(&window, keys, bundle_adjustment_edges,
          session_ids, maximum_iteration_count, worker_thread_count);
      std::copy(window.begin(), window.end(), selected_poses.begin() + begin);
      if (end == selected_keyframes.size()) break;
    }
    for (std::size_t i = 0; i < selected_pose_indices.size(); ++i)
      (*poses)[selected_pose_indices[i]] = selected_poses[i];
    return;
  }

  const auto octree_configuration =
      std::make_shared<const GlobalBundleAdjustmentOctreeConfiguration>(
          MakeOctreeConfiguration(configuration_));

  Eigen::MatrixXd hessian;
  int convergence_stage = 0;
  double convergence_threshold = 0.05;
  const int maximum_solver_iterations = 4;
  const int partition_count = worker_thread_count > 0
                                  ? worker_thread_count
                                  : configuration_.worker_thread_count;

  for (int iteration_index = 0; iteration_index < maximum_iteration_count;
       ++iteration_index) {
    std::unordered_map<map::voxel::VoxelKey,
                       std::unique_ptr<GlobalBundleAdjustmentOctree>>
        voxel_octrees;
    for (int first_window_index = 0; first_window_index < window_size;
         ++first_window_index) {
      if (selected_keyframes[static_cast<size_t>(first_window_index)]->plptr ==
          nullptr) {
        continue;
      }
      GlobalBundleAdjustmentOctree::InsertPointCloudIntoVoxelMap(
          &voxel_octrees,
          selected_poses[static_cast<size_t>(first_window_index)],
          *selected_keyframes[static_cast<size_t>(first_window_index)]->plptr,
          first_window_index, window_size, octree_configuration);
    }
    LidarFactor plane_factors(window_size);
    RebuildVoxelPlaneFactors(&voxel_octrees, &plane_factors, partition_count,
                             &thread_pool_);
    LidarBaOptimizer optimizer;
    optimizer.thd_num = partition_count;
    std::vector<double> residual_history;
    const bool has_converged = optimizer.DampingIter(
        selected_poses, plane_factors, &hessian, residual_history,
        maximum_solver_iterations, false);
    if (residual_history.size() >= 2 &&
        ((std::fabs(residual_history[0] - residual_history[1]) /
                  std::max(residual_history[0], 1e-12) <
              convergence_threshold &&
          has_converged) ||
         (iteration_index == maximum_iteration_count - 2 &&
          convergence_stage == 0))) {
      convergence_threshold = 0.01;
      if (convergence_stage == 0) {
        convergence_stage = 1;
      } else {
        break;
      }
    }
  }

  if (hessian.rows() < 6 * window_size || hessian.cols() < 6 * window_size) {
    return;
  }
  for (int first_window_index = 0; first_window_index < window_size - 1;
       ++first_window_index) {
    for (int second_window_index = first_window_index + 1;
         second_window_index < window_size; ++second_window_index) {
      bool is_informative = true;
      Eigen::Matrix<double, 6, 1> variances;
      for (int axis_index = 0; axis_index < 6; ++axis_index) {
        const double information_magnitude =
            std::fabs(hessian(6 * first_window_index + axis_index,
                              6 * second_window_index + axis_index));
        if (!std::isfinite(information_magnitude) ||
            information_magnitude < 1e-6) {
          is_informative = false;
          break;
        }
        variances[axis_index] = 1.0 / information_magnitude;
      }
      if (!is_informative) {
        continue;
      }
      Keyframe& first_keyframe =
          *selected_keyframes[static_cast<size_t>(first_window_index)];
      Keyframe& second_keyframe =
          *selected_keyframes[static_cast<size_t>(second_window_index)];
      const Eigen::Vector3d relative_translation =
          selected_poses[static_cast<size_t>(first_window_index)]
              .R.transpose() *
          (selected_poses[static_cast<size_t>(second_window_index)].p -
           selected_poses[static_cast<size_t>(first_window_index)].p);
      const Eigen::Matrix3d relative_rotation =
          selected_poses[static_cast<size_t>(first_window_index)]
              .R.transpose() *
          selected_poses[static_cast<size_t>(second_window_index)].R;
      bundle_adjustment_edges->Push(first_keyframe.mp, second_keyframe.mp,
                                    first_keyframe.id, second_keyframe.id,
                                    relative_rotation, relative_translation,
                                    variances);
    }
  }

  for (std::size_t selected_index = 0;
       selected_index < selected_pose_indices.size(); ++selected_index) {
    (*poses)[selected_pose_indices[selected_index]] =
        selected_poses[selected_index];
  }
}

HierarchicalBundleAdjustment::SpatialRevisitStats
HierarchicalBundleAdjustment::AddSpatialRevisitEdges(
    const std::vector<Keyframe*>& submaps, PgoEdges* edges) {
  SpatialRevisitStats stats;
  if (edges == nullptr) return stats;

  std::unordered_map<map::voxel::VoxelKey, std::vector<std::size_t>> visited;
  std::vector<std::unique_ptr<RevisitPlaneSet>> cache(submaps.size());
  const auto get = [&](std::size_t index) -> const RevisitPlaneSet& {
    if (!cache[index]) cache[index] = BuildRevisitPlanes(*submaps[index]);
    return *cache[index];
  };
  for (std::size_t i = 0; i < submaps.size(); i += kRevisitStride) {
    const Keyframe* source = submaps[i];
    if (source == nullptr || source->id < 0 || source->mp < 0 ||
        !source->x0.p.allFinite() || !source->x0.R.allFinite() ||
        !std::isfinite(source->x0.t)) {
      continue;
    }
    const auto cell = RevisitCell(source->x0.p, kRevisitRadius);
    std::vector<RevisitCandidate> near;
    near.reserve(kMaxRevisitCandidates);
    std::vector<RevisitCandidate> turned;
    turned.reserve(kMaxRevisitCandidates);
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dz = -1; dz <= 1; ++dz) {
          const auto bin = visited.find({cell.x + dx, cell.y + dy, cell.z + dz});
          if (bin == visited.end()) continue;
          for (const std::size_t j : bin->second) {
            const Keyframe& target = *submaps[j];
            if (source->mp != target.mp ||
                source->x0.t - target.x0.t < kMinRevisitTime) {
              continue;
            }
            const double distance = (source->x0.p - target.x0.p).squaredNorm();
            if (distance > kRevisitRadius * kRevisitRadius) continue;
            const double angle = math::Log(Eigen::Matrix3d(
                target.x0.R.transpose() * source->x0.R)).norm();
            auto& candidates = angle <= kMaxSeedAngle ? near : turned;
            const RevisitCandidate candidate(distance, j);
            const std::size_t rank = std::lower_bound(
                candidates.begin(), candidates.end(), candidate) - candidates.begin();
            if (rank >= kMaxRevisitCandidates) continue;
            if (candidates.size() == kMaxRevisitCandidates) candidates.pop_back();
            candidates.insert(candidates.begin() + rank, candidate);
          }
        }
      }
    }
    visited[cell].push_back(i);
    double best_score = 0.0;
    std::size_t best_j = i;
    RevisitTransform best_transform;
    const auto match = [&](const std::vector<RevisitCandidate>& candidates,
                           double minimum_overlap) {
      for (const auto& entry : candidates) {
        const std::size_t j = entry.second;
        ++stats.candidates;
        const Keyframe& target = *submaps[j];
        const RevisitTransform seed{
            target.x0.R.transpose() * (source->x0.p - target.x0.p),
            target.x0.R.transpose() * source->x0.R};
        const auto verified = VerifyRevisit(get(i), get(j), seed);
        if (verified && verified->first >= minimum_overlap &&
            verified->first > best_score) {
          best_score = verified->first;
          best_j = j;
          best_transform = verified->second;
        }
      }
    };
    match(near, 0.0);
    // A spinning LiDAR can see the same geometry in reverse. Only try these
    // seeds when no standard closure survived, with greater overlap and
    // the same bidirectional consistency/observability checks.
    if (best_j == i) {
      match(turned, 0.40);
      if (best_j != i) {
        VLOG(1) << "GBA verified turned revisit source=" << source->id
                << " reference=" << submaps[best_j]->id << " overlap=" << best_score;
      }
    }
    if (best_j == i) continue;
    const Keyframe& target = *submaps[best_j];
    // Conservative diagonal variances: radians squared, then metres squared.
    Eigen::Matrix<double, 6, 1> variances;
    variances << 0.0002, 0.0002, 0.0002, 0.001, 0.001, 0.001;
    edges->Push(target.mp, source->mp, target.id, source->id,
                best_transform.second, best_transform.first, variances);
    ++stats.accepted;
    VLOG(1) << "GBA spatial revisit source=" << source->id
            << " reference=" << target.id << " overlap=" << best_score;
  }
  return stats;
}

sensor::PointCloudXYZI HierarchicalBundleAdjustment::MergeKeyframeClouds(
    const std::vector<ImuState>& poses, const std::vector<Keyframe*>& keyframes) {
  if (poses.size() != keyframes.size())
    throw std::invalid_argument("keyframe merge needs one pose per cloud");
  sensor::PointCloudXYZI result;
  if (poses.empty()) return result;
  const auto& origin = poses.front();
  for (std::size_t i = 0; i < poses.size(); ++i) {
    if (!keyframes[i] || !keyframes[i]->plptr) continue;
    const Eigen::Matrix3d rotation = origin.R.transpose() * poses[i].R;
    const Eigen::Vector3d translation = origin.R.transpose() * (poses[i].p - origin.p);
    for (const auto& point : keyframes[i]->plptr->points) {
      const Eigen::Vector3d merged =
          rotation * Eigen::Vector3d(point.x, point.y, point.z) + translation;
      if (!merged.allFinite()) continue;
      auto output = point;
      output.x = static_cast<float>(merged.x());
      output.y = static_cast<float>(merged.y());
      output.z = static_cast<float>(merged.z());
      result.push_back(output);
    }
  }
  return result;
}

void HierarchicalBundleAdjustment::TopDownApplyEdges(
    backend::PoseGraph* graph, const PgoEdges& local_bundle_adjustment_edges,
    const PgoEdges& global_bundle_adjustment_edges,
    const std::vector<int>& session_ids,
    const std::vector<int>& session_offsets) {
  if (graph == nullptr || session_ids.empty() ||
      session_offsets.size() != session_ids.size() + 1 ||
      session_offsets.front() != 0 ||
      !std::is_sorted(session_offsets.begin(), session_offsets.end())) {
    return;
  }
  auto apply = [&](const PgoEdges& edges) {
    for (const PgoEdge& edge : edges.edges) {
      std::vector<int> session_indices(2, -1);
      if (!edge.IsAdapt(session_ids, &session_indices) ||
          edge.ids1.size() != edge.rots.size() ||
          edge.ids2.size() != edge.rots.size() ||
          edge.tras.size() != edge.rots.size() ||
          edge.covs.size() != edge.rots.size()) {
        continue;
      }
      for (size_t i = 0; i < edge.rots.size(); ++i) {
        int from = 0;
        int to = 0;
        if (!ResolvePoseGraphNodeIndex(session_indices[0], edge.ids1[i],
                                       session_offsets, &from) ||
            !ResolvePoseGraphNodeIndex(session_indices[1], edge.ids2[i],
                                       session_offsets, &to) ||
            from == to || !graph->HasNode(from) || !graph->HasNode(to) ||
            !edge.rots[i].allFinite() || !edge.tras[i].allFinite() ||
            !edge.covs[i].allFinite() || edge.covs[i].minCoeff() < 0.0) {
          continue;
        }
        backend::LoopFactor loop_factor;
        loop_factor.from_id = from;
        loop_factor.to_id = to;
        loop_factor.T_i_j =
            transform::Rigid3d(edge.tras[i], Eigen::Quaterniond(edge.rots[i]));
        loop_factor.information = 1.0 / std::max(edge.covs[i].mean(), 1e-9);
        graph->AddLoopFactor(loop_factor);
      }
    }
  };
  apply(local_bundle_adjustment_edges);
  apply(global_bundle_adjustment_edges);
}

}  // namespace vxslam
}  // namespace argus
