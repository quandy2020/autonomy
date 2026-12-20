// Copyright 2026 The Openbot Authors
#include "automanip/planner/stomp/stomp_rollout.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>

#include "automanip/constraints/constraint_samplers.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/motion/scene/planning_scene.hpp"

namespace automanip {
namespace planner {
namespace stomp {

namespace {
// Symmetric negative five-point second derivative at a unit timestep.
Eigen::MatrixXd AccelerationMatrix(int steps) {
  Eigen::MatrixXd a = Eigen::MatrixXd::Zero(steps, steps);
  a.diagonal().setConstant(30.0 / 12);
  for (int sign : {-1, 1}) {
    a.diagonal(sign).setConstant(-16.0 / 12);
    a.diagonal(2 * sign).setConstant(1.0 / 12);
  }
  return a;
}
}  // namespace

Eigen::MatrixXd NoiseTransform(int steps) {
  if (steps < 3) return {};
  // Applying A^-1 to white noise gives covariance (A^T A)^-1.
  Eigen::LDLT<Eigen::MatrixXd> factor(AccelerationMatrix(steps));
  if (factor.info() != Eigen::Success) return {};
  Eigen::MatrixXd transform =
      factor.solve(Eigen::MatrixXd::Identity(steps, steps));
  const double scale = transform.rowwise().norm().maxCoeff();
  if (!std::isfinite(scale) || scale <= 0) return {};
  transform /= scale;
  transform.row(0).setZero();
  transform.row(steps - 1).setZero();
  return transform;
}

Eigen::MatrixXd SmoothingMatrix(int steps) {
  if (steps < 3) return {};
  // Two padding rows on each side retain the full stencil for the first
  // and last columns of the control cost, including boundary terms.
  const Eigen::MatrixXd padded = AccelerationMatrix(steps + 4);
  const auto active = padded.middleCols(2, steps);
  Eigen::LDLT<Eigen::MatrixXd> factor(active.transpose() * active);
  if (factor.info() != Eigen::Success || !factor.isPositive()) return {};
  Eigen::MatrixXd projection =
      factor.solve(Eigen::MatrixXd::Identity(steps, steps));
  for (int j = 0; j < steps; ++j) {
    const double diagonal = projection(j, j);
    if (!(diagonal > 0) || !std::isfinite(diagonal)) return {};
    projection.col(j) /= steps * diagonal;
  }
  if (!projection.allFinite()) return {};
  return projection;
}

Eigen::VectorXd SpreadPenalties(const Eigen::VectorXd& penalties) {
  const Eigen::Index n = penalties.size();
  Eigen::VectorXd result = Eigen::VectorXd::Zero(n);
  for (Eigen::Index i = 0; i < n;) {
    if (!(penalties[i] > 0)) {
      ++i;
      continue;
    }
    const Eigen::Index start = i;
    while (i < n && penalties[i] > 0) ++i;
    const double total = penalties.segment(start, i - start).sum();
    const double center = 0.5 * (start + i - 1);
    const double sigma = std::max(1.0, 0.5 * (i - start));
    const Eigen::Index first =
        std::max<Eigen::Index>(0, std::ceil(center - 4 * sigma));
    const Eigen::Index last =
        std::min<Eigen::Index>(n - 1, std::floor(center + 4 * sigma));
    Eigen::VectorXd weights(last - first + 1);
    for (Eigen::Index j = first; j <= last; ++j) {
      const double z = (j - center) / sigma;
      weights[j - first] = std::exp(-0.5 * z * z);
    }
    // Normalize after clipping at the endpoints. Overlapping windows add.
    result.segment(first, weights.size()) += (total / weights.sum()) * weights;
  }
  return result;
}

Eigen::VectorXd LocalCosts(const MotionPlanRequest& request, const Path& path,
                           const StompParams& params,
                           Eigen::MatrixXd* joint_costs) {
  const int n = path.points_size();
  if (!n || !(params.delta_t > 0)) return {};
  const int joints = path.points(0).positions_size();
  Eigen::MatrixXd effort = Eigen::MatrixXd::Zero(n, joints);
  Eigen::VectorXd collision = Eigen::VectorXd::Zero(n);
  Eigen::VectorXd violation = Eigen::VectorXd::Zero(n);
  const auto charge = [&](const auto& state, int i, double t) {
    const auto add = [&](Eigen::VectorXd& penalties, double amount) {
      penalties[i] += (1 - t) * amount;
      if (t > 0) penalties[i + 1] += t * amount;
    };
    if (request.scene) {
      if (!request.scene->IsStateValid(state)) {
        add(collision, params.collision_penalty);
      } else if (params.min_clearance > 0) {
        const double d = request.scene->DistanceRobotWorld(state).distance();
        const double deficit =
            std::clamp(1 - d / params.min_clearance, 0.0, 1.0);
        add(collision, params.collision_penalty * deficit * deficit);
      }
    }
    if (!constraints::SatisfiesJointConstraints(request, state) ||
        !constraints::SatisfiesCartesianConstraints(request, state))
      add(violation, params.constraint_penalty);
  };
  const bool check_edges = request.scene ||
                           request.pb.joint_constraints_size() ||
                           request.pb.position_constraints_size() ||
                           request.pb.orientation_constraints_size();
  for (int i = 0; i < n; ++i) {
    if (request.StopRequested()) return {};
    const auto& here = path.points(i);
    if (here.positions_size() != joints) return {};
    auto state = MakeJointStateFromPoint(path, i);
    charge(state, i, 0);
    if (i + 1 == n) break;
    const auto& next = path.points(i + 1);
    if (next.positions_size() != joints) return {};
    if (i > 0) {
      for (int j = 0; j < joints; ++j) {
        const double acc = (path.points(i - 1).positions(j) -
                            2 * here.positions(j) + next.positions(j)) /
                           (params.delta_t * params.delta_t);
        effort(i, j) = params.control_cost_weight * acc * acc;
      }
    }
    if (!check_edges) continue;
    const int segments =
        JointEdgeSegments(here.positions(), next.positions(), 4);
    if (!segments) return {};
    for (int k = 1; k < segments; ++k) {
      if (request.StopRequested()) return {};
      const double t = static_cast<double>(k) / segments;
      for (int j = 0; j < joints; ++j) {
        state.set_position(j,
                           (1 - t) * here.positions(j) + t * next.positions(j));
      }
      charge(state, i, t);
    }
  }
  const Eigen::VectorXd shared =
      SpreadPenalties(collision) + SpreadPenalties(violation);
  if (joint_costs) *joint_costs = effort.colwise() + shared;
  return effort.rowwise().sum() + shared;
}

Eigen::MatrixXd WeightedUpdate(const Path& reference,
                               const std::vector<Rollout>& rollouts,
                               double sensitivity) {
  const int steps = reference.points_size();
  if (steps == 0) return {};
  const int joints = reference.points(0).positions_size();
  Eigen::MatrixXd update = Eigen::MatrixXd::Zero(steps, joints);
  if (rollouts.empty()) return update;
  for (const auto& point : reference.points())
    if (point.positions_size() != joints) return {};
  for (const auto& rollout : rollouts) {
    if (rollout.path.points_size() != steps || rollout.costs.size() != steps ||
        !rollout.costs.allFinite())
      return {};
    if (rollout.joint_costs.size() && (rollout.joint_costs.rows() != steps ||
                                       rollout.joint_costs.cols() != joints ||
                                       !rollout.joint_costs.allFinite()))
      return {};
    for (const auto& point : rollout.path.points())
      if (point.positions_size() != joints) return {};
  }
  for (int i = 1; i + 1 < steps; ++i) {
    for (int j = 0; j < joints; ++j) {
      const auto cost = [&](const Rollout& r) {
        return r.joint_costs.size() ? r.joint_costs(i, j) : r.costs[i];
      };
      double low = cost(rollouts.front()), high = low;
      for (const auto& r : rollouts) {
        low = std::min(low, cost(r));
        high = std::max(high, cost(r));
      }
      const double span = std::max(1e-9, high - low);
      double total = 0;
      for (const auto& r : rollouts) {
        const double weight = std::exp(-sensitivity * ((cost(r) - low) / span));
        total += weight;
        update(i, j) += weight * (r.path.points(i).positions(j) -
                                  reference.points(i).positions(j));
      }
      update(i, j) /= total;
    }
  }
  return update;
}

void RetainHistory(const StompParams& params, std::vector<Rollout>* rollouts) {
  if (params.max_rollouts <= params.num_rollouts) {
    rollouts->clear();
    return;
  }
  const auto count =
      static_cast<std::size_t>(params.max_rollouts - params.num_rollouts);
  if (rollouts->size() <= count) return;
  std::stable_sort(rollouts->begin(), rollouts->end(),
                   [](const Rollout& a, const Rollout& b) {
                     return a.costs.sum() < b.costs.sum();
                   });
  rollouts->resize(count);
}

}  // namespace stomp
}  // namespace planner
}  // namespace automanip
