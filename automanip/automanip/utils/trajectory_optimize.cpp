/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/utils/trajectory_optimize.hpp"
#include "automanip/model/continuous_joint_path.hpp"
#include "automanip/planner/stomp/stomp_rollout.hpp"

#include "automanip/model/joint_state_utilities.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <random>
#include <unordered_map>
#include <utility>
#include <vector>

#include "automanip/constraints/constraint_samplers.hpp"
#include "automanip/model/error_codes.hpp"
#include "automanip/model/link_forward_kinematics.hpp"
#include "automanip/common/kinematics_interface.hpp"
#include "automanip/planner/chomp/voxel_distance_field.hpp"
#include "automanip/motion/scene/collision_object_helpers.hpp"
#include "automanip/motion/scene/planning_scene.hpp"

namespace automanip {
namespace utils {

using planner::MotionPlanRequest;
using planner::ChompParams;
using planner::StompParams;
using planner::DefaultChompParams;
using planner::LoadChompParamsFromShare;
using planner::VoxelDistanceField;

namespace {


// Unit-step velocity, acceleration and jerk stencils used by CHOMP.
constexpr double kDerivativeRules[3][7] = {
    {0, 0, -2.0 / 6, -3.0 / 6, 1, -1.0 / 6, 0},
    {0, -1.0 / 12, 16.0 / 12, -30.0 / 12, 16.0 / 12, -1.0 / 12, 0},
    {0, 1.0 / 12, -17.0 / 12, 46.0 / 12, -46.0 / 12, 17.0 / 12, -1.0 / 12}};

// Thread-local active CHOMP clearance for potential (set in ChompOptimize).
thread_local double g_min_clearance = 0.05;

/** Randomize free waypoints for CHOMP failure recovery. */


bool StateCollides(const MotionPlanRequest& request,
                   const automsgs::msgs::sensor_msgs::JointState& state) {
  if (!request.scene) {
    return false;
  }
  return request.scene->CheckCollision(state) ||
         !request.scene->IsStateValid(state);
}

/** Signed distance to scene primitives (positive outside). Mesh → AABB. */
double PrimitiveSdf(const automsgs::msgs::moveit_msgs::CollisionObject& o, double x, double y,
                    double z) {
  using SP = automsgs::msgs::shape_msgs::SolidPrimitive;
  const auto pose = scene::GetObjectPose(o);
  const double dx = x - pose.position().x();
  const double dy = y - pose.position().y();
  const double dz = z - pose.position().z();
  double sx = 0.0;
  double sy = 0.0;
  double sz = 0.0;
  scene::GetPrimitiveSizes(o, &sx, &sy, &sz);
  if (scene::GetPrimitiveType(o) == SP::SPHERE) {
    return std::sqrt(dx * dx + dy * dy + dz * dz) - sx;
  }
  if (scene::GetPrimitiveType(o) == SP::CYLINDER) {
    const double radial = std::sqrt(dx * dx + dy * dy) - sx;
    const double axial = std::abs(dz) - 0.5 * sz;
    if (radial > 0.0 && axial > 0.0) {
      return std::sqrt(radial * radial + axial * axial);
    }
    return std::max(radial, axial);
  }
  // box / mesh AABB
  const double qx = std::abs(dx) - 0.5 * sx;
  const double qy = std::abs(dy) - 0.5 * sy;
  const double qz = std::abs(dz) - 0.5 * sz;
  const double outside = std::sqrt(std::max(qx, 0.0) * std::max(qx, 0.0) +
                                   std::max(qy, 0.0) * std::max(qy, 0.0) +
                                   std::max(qz, 0.0) * std::max(qz, 0.0));
  const double inside = std::min({qx, qy, qz});
  return outside + std::min(inside, 0.0);
}

double SceneSdf(const MotionPlanRequest& request, double x, double y,
                double z) {
  if (!request.scene) {
    return 1e3;
  }
  double d = 1e3;
  for (const auto& o : request.scene->GetCollisionObjects()) {
    d = std::min(d, PrimitiveSdf(o, x, y, z));
  }
  const double res = std::max(1e-3, request.scene->OccupancyResolution());
  for (const auto& p : request.scene->OccupiedPoints()) {
    const double dx = x - p.x;
    const double dy = y - p.y;
    const double dz = z - p.z;
    d = std::min(d, std::sqrt(dx * dx + dy * dy + dz * dz) - 0.5 * res);
  }
  return d;
}

/** Optional voxel DF override for CHOMP (set for duration of optimize). */
thread_local const VoxelDistanceField* g_voxel_df = nullptr;

void SceneSdfGradient(const MotionPlanRequest& request, double x, double y,
                      double z, double* gx, double* gy, double* gz);

double QuerySdf(const MotionPlanRequest& request, double x, double y,
                double z) {
  if (g_voxel_df && !g_voxel_df->empty()) {
    return g_voxel_df->Distance(x, y, z);
  }
  return SceneSdf(request, x, y, z);
}

void QuerySdfGradient(const MotionPlanRequest& request, double x, double y,
                      double z, double* gx, double* gy, double* gz) {
  if (g_voxel_df && !g_voxel_df->empty()) {
    g_voxel_df->Gradient(x, y, z, gx, gy, gz);
    return;
  }
  SceneSdfGradient(request, x, y, z, gx, gy, gz);
}

/** Tip / EE proxy from joint sum (planar) when no kinematics — else FK. */
bool EstimateTip(const MotionPlanRequest& request, const automsgs::msgs::sensor_msgs::JointState& state,
                 double* x, double* y, double* z) {
  if (request.kinematics) {
    automsgs::msgs::geometry_msgs::Pose tip;
    if (request.kinematics->GetPositionFK(state, &tip)) {
      *x = tip.position().x();
      *y = tip.position().y();
      *z = tip.position().z();
      return true;
    }
  }
  double yaw = 0.0;
  double px = 0.0;
  double py = 0.0;
  constexpr double kLink = 0.3;
  for (double q : state.position()) {
    yaw += q;
    px += kLink * std::cos(yaw);
    py += kLink * std::sin(yaw);
  }
  *x = px;
  *y = py;
  *z = 0.0;
  return true;
}

/** MoveIt CHOMP potential of signed distance d (ε = g_min_clearance). */
double DistancePotential(double d) {
  const double eps = g_min_clearance;
  if (d > eps) {
    return 0.0;
  }
  if (d >= 0.0) {
    return 0.5 * (d - eps) * (d - eps) / eps;
  }
  return -d + 0.5 * eps;
}

/** ∂V/∂d for DistancePotential. */
double DistancePotentialDeriv(double d) {
  const double eps = g_min_clearance;
  if (d > eps) {
    return 0.0;
  }
  if (d >= 0.0) {
    return (d - eps) / eps;
  }
  return -1.0;
}

/** Workspace gradient of SDF via central differences. */
void SceneSdfGradient(const MotionPlanRequest& request, double x, double y,
                      double z, double* gx, double* gy, double* gz) {
  constexpr double kH = 1e-3;
  *gx = (SceneSdf(request, x + kH, y, z) - SceneSdf(request, x - kH, y, z)) /
        (2.0 * kH);
  *gy = (SceneSdf(request, x, y + kH, z) - SceneSdf(request, x, y - kH, z)) /
        (2.0 * kH);
  *gz = (SceneSdf(request, x, y, z + kH) - SceneSdf(request, x, y, z - kH)) /
        (2.0 * kH);
}

/**
 * Full-chain obstacle cost: sum DistancePotential over all link tips
 * (or EE proxy when no LinkForwardKinematicsTree).
 */
double ObstacleCostWaypoint(const MotionPlanRequest& request,
                            const automsgs::msgs::sensor_msgs::JointState& state) {
  if (!request.scene) {
    return 0.0;
  }
  if (request.link_tree) {
    std::unordered_map<std::string, automsgs::msgs::geometry_msgs::Pose> poses;
    if (!request.link_tree->ComputeAllLinkPoses(state, &poses) || poses.empty()) {
      return StateCollides(request, state) ? 1.0 : 0.0;
    }
    double cost = 0.0;
    for (const auto& kv : poses) {
      const double d =
          QuerySdf(request, kv.second.position().x(), kv.second.position().y(),
                   kv.second.position().z());
      cost += DistancePotential(d);
    }
    return cost;
  }
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  if (!EstimateTip(request, state, &x, &y, &z)) {
    return StateCollides(request, state) ? 1.0 : 0.0;
  }
  return DistancePotential(QuerySdf(request, x, y, z));
}

/**
 * Joint-space obstacle gradient via full-chain Jacobian of the distance field:
 * g_q = Σ_links Jᵀ (∂V/∂d · ∇d).
 */
std::vector<double> ObstacleGradientJacobian(const MotionPlanRequest& request,
                                             const automsgs::msgs::sensor_msgs::JointState& state) {
  const std::size_t dof = static_cast<std::size_t>(state.position_size());
  std::vector<double> g(dof, 0.0);
  if (!request.scene || dof == 0) {
    return g;
  }
  constexpr double kQ = 1e-4;

  auto add_point = [&](double x, double y, double z,
                       const std::function<bool(std::size_t, double*, double*,
                                                double*)>& jac_col) {
    const double d = QuerySdf(request, x, y, z);
    const double dVdd = DistancePotentialDeriv(d);
    if (std::abs(dVdd) < 1e-12) {
      return;
    }
    double gx = 0.0, gy = 0.0, gz = 0.0;
    QuerySdfGradient(request, x, y, z, &gx, &gy, &gz);
    const double wx = dVdd * gx;
    const double wy = dVdd * gy;
    const double wz = dVdd * gz;
    for (std::size_t j = 0; j < dof; ++j) {
      double jx = 0.0, jy = 0.0, jz = 0.0;
      if (!jac_col(j, &jx, &jy, &jz)) {
        continue;
      }
      g[j] += jx * wx + jy * wy + jz * wz;
    }
  };

  if (request.link_tree) {
    std::unordered_map<std::string, automsgs::msgs::geometry_msgs::Pose> poses0;
    if (!request.link_tree->ComputeAllLinkPoses(state, &poses0)) {
      return g;
    }
    // A single perturbed FK computes every link. Reuse those poses across
    // all active obstacle gradients at this waypoint.
    using Poses = decltype(poses0);
    std::vector<std::pair<Poses, Poses>> columns(dof);
    for (const auto& kv : poses0) {
      add_point(kv.second.position().x(), kv.second.position().y(),
                kv.second.position().z(),
                [&](std::size_t j, double* jx, double* jy, double* jz) {
                  auto& [plus, minus] = columns[j];
                  if (plus.empty()) {
                    auto q = state;
                    q.set_position(j, state.position(j) + kQ);
                    if (!request.link_tree->ComputeAllLinkPoses(q, &plus))
                      return false;
                    q.set_position(j, state.position(j) - kQ);
                    if (!request.link_tree->ComputeAllLinkPoses(q, &minus))
                      return false;
                  }
                  const auto a = plus.find(kv.first);
                  const auto b = minus.find(kv.first);
                  if (a == plus.end() || b == minus.end()) return false;
                  const auto& high = a->second.position();
                  const auto& low = b->second.position();
                  *jx = (high.x() - low.x()) / (2.0 * kQ);
                  *jy = (high.y() - low.y()) / (2.0 * kQ);
                  *jz = (high.z() - low.z()) / (2.0 * kQ);
                  return true;
                });
    }
    return g;
  }

  double x = 0.0, y = 0.0, z = 0.0;
  if (!EstimateTip(request, state, &x, &y, &z)) {
    return g;
  }
  Eigen::MatrixXd jacobian;
  add_point(x, y, z, [&](std::size_t j, double* jx, double* jy, double* jz) {
    if (request.kinematics) {
      if (j == 0 &&
          (!request.kinematics->GetJacobian(state, &jacobian) ||
           jacobian.rows() != 6 || jacobian.cols() != state.position_size() ||
           !jacobian.allFinite()))
        jacobian.resize(0, 0);
      if (!jacobian.size()) return false;
      *jx = jacobian(0, j);
      *jy = jacobian(1, j);
      *jz = jacobian(2, j);
      return true;
    }
    automsgs::msgs::sensor_msgs::JointState plus = state;
    automsgs::msgs::sensor_msgs::JointState minus = state;
    plus.set_position(static_cast<int>(j), plus.position(static_cast<int>(j)) + kQ);
    minus.set_position(static_cast<int>(j), minus.position(static_cast<int>(j)) - kQ);
    double xp, yp, zp, xm, ym, zm;
    EstimateTip(request, plus, &xp, &yp, &zp);
    EstimateTip(request, minus, &xm, &ym, &zm);
    *jx = (xp - xm) / (2.0 * kQ);
    *jy = (yp - ym) / (2.0 * kQ);
    *jz = (zp - zm) / (2.0 * kQ);
    return true;
  });
  return g;
}

double SmoothnessCost(const automsgs::msgs::trajectory_msgs::JointTrajectory& traj) {
  if (traj.points_size() < 3) {
    return 0.0;
  }
  double cost = 0.0;
  const int dof = traj.points(0).positions_size();
  for (int i = 1; i + 1 < traj.points_size(); ++i) {
    for (int j = 0; j < dof; ++j) {
      const double acc = traj.points(i - 1).positions(j) -
                         2.0 * traj.points(i).positions(j) +
                         traj.points(i + 1).positions(j);
      cost += acc * acc;
    }
  }
  return cost;
}

double CollisionCost(const MotionPlanRequest& request,
                     const automsgs::msgs::trajectory_msgs::JointTrajectory& traj) {
  double cost = 0.0;
  for (int i = 0; i < traj.points_size(); ++i) {
    cost += ObstacleCostWaypoint(request, MakeJointStateFromPoint(traj, i));
  }
  // Midpoint interpolation checks (STOMP-style densification).
  for (int i = 0; i + 1 < traj.points_size(); ++i) {
    automsgs::msgs::sensor_msgs::JointState mid = MakeJointStateFromPoint(traj, i);
    for (int j = 0; j < mid.position_size(); ++j) {
      mid.set_position(
          j, 0.5 * (traj.points(i).positions(j) +
                    traj.points(i + 1).positions(j)));
    }
    cost += ObstacleCostWaypoint(request, mid);
  }
  return cost;
}

// Build Q = sum w_k D_k^T D_k. Repeated endpoints model rest before
// and after the motion without attracting the arm toward the zero posture.
Eigen::MatrixXd ChompMetric(int steps, const ChompParams& params) {
  const double weights[] = {params.smoothness_cost_velocity,
                            params.smoothness_cost_acceleration,
                            params.smoothness_cost_jerk};
  Eigen::MatrixXd metric = Eigen::MatrixXd::Zero(steps, steps);
  for (int k = 0; k < 3; ++k) {
    if (weights[k] == 0) continue;
    const auto& rule = kDerivativeRules[k];
    for (int i = -2; i < steps + 2; ++i) {
      for (int a = 0; a < 7; ++a) {
        const int row = std::clamp(i + a - 3, 0, steps - 1);
        for (int b = 0; b < 7; ++b) {
          const int col = std::clamp(i + b - 3, 0, steps - 1);
          metric(row, col) += weights[k] * rule[a] * rule[b];
        }
      }
    }
  }
  return metric;
}

std::vector<double> SmoothKernel(const std::vector<double>& x) {
  static const double kernel[5] = {1, 2, 3, 2, 1};
  static const double ksum = 9.0;
  std::vector<double> y(x.size(), 0.0);
  for (std::size_t i = 0; i < x.size(); ++i) {
    double acc = 0.0;
    for (int offset = -2; offset <= 2; ++offset) {
      const int j = static_cast<int>(i) + offset;
      if (j < 0 || j >= static_cast<int>(x.size())) {
        continue;
      }
      acc += kernel[offset + 2] * x[static_cast<std::size_t>(j)];
    }
    y[i] = acc / ksum;
  }
  return y;
}

}  // namespace

automsgs::msgs::trajectory_msgs::JointTrajectory InterpolateSeedTrajectory(const MotionPlanRequest& request,
                                      int waypoints,
                                      const std::string& method) {
  automsgs::msgs::trajectory_msgs::JointTrajectory traj;
  const int dof = GetJointStateDegreesOfFreedom(request.pb.start_state());
  std::vector<std::string> names;
  if (request.pb.goal_state().name_size() > 0) {
    names.assign(request.pb.goal_state().name().begin(),
                 request.pb.goal_state().name().end());
  } else {
    names.assign(request.pb.start_state().name().begin(),
                 request.pb.start_state().name().end());
  }
  const int n = std::max(2, waypoints);
  const bool cubic = (method == "cubic");
  const bool quintic = (method == "quintic");
  for (int i = 0; i < n; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(n - 1);
    double s = t;
    if (quintic) {
      // 10t³ − 15t⁴ + 6t⁵ (zero vel/acc at ends)
      s = t * t * t * (10.0 + t * (-15.0 + t * 6.0));
    } else if (cubic) {
      // 3t² − 2t³ (zero vel at ends)
      s = t * t * (3.0 - 2.0 * t);
    }
    std::vector<double> positions(static_cast<std::size_t>(dof));
    for (int j = 0; j < dof; ++j) {
      const double a = request.pb.start_state().position(j);
      const double b = request.pb.goal_state().position(j);
      positions[static_cast<std::size_t>(j)] = a + s * (b - a);
    }
    automsgs::msgs::sensor_msgs::JointState wp;
    SetJointState(&wp, names, positions);
    AddTrajectoryPoint(&traj, wp, t);
  }
  return traj;
}

automsgs::msgs::trajectory_msgs::JointTrajectory PerturbSeed(const automsgs::msgs::trajectory_msgs::JointTrajectory& seed,
                                  std::mt19937* rng, double scale) {
  automsgs::msgs::trajectory_msgs::JointTrajectory out = seed;
  if (!rng || out.points_size() < 3) {
    return out;
  }
  std::uniform_real_distribution<double> uni(-scale, scale);
  for (int i = 1; i + 1 < out.points_size(); ++i) {
    auto* pt = out.mutable_points(i);
    for (int j = 0; j < pt->positions_size(); ++j) {
      pt->set_positions(j, pt->positions(j) + uni(*rng));
    }
  }
  return out;
}

void ClampTrajectory(const MotionPlanRequest& request,
                     automsgs::msgs::trajectory_msgs::JointTrajectory* traj) {
  if (!traj || !request.model) {
    return;
  }
  for (int p = 0; p < traj->points_size(); ++p) {
    auto* pt = traj->mutable_points(p);
    for (int i = 0; i < pt->positions_size() && i < traj->joint_names_size();
         ++i) {
      const auto* lim = request.model->GetJointLimits(traj->joint_names(i));
      if (!lim || !lim->has_position_limits()) {
        continue;
      }
      pt->set_positions(
          i, std::clamp(pt->positions(i), lim->min_position(),
                        lim->max_position()));
    }
  }
}

namespace {

void CopyStatePositionsToPoint(const automsgs::msgs::sensor_msgs::JointState& state,
                               automsgs::msgs::trajectory_msgs::JointTrajectoryPoint* pt) {
  if (!pt) {
    return;
  }
  pt->clear_positions();
  for (double q : state.position()) {
    pt->add_positions(q);
  }
}

bool IsOptimizationPathValid(
    const MotionPlanRequest& request,
    const automsgs::msgs::trajectory_msgs::JointTrajectory& path) {
  if (path.points_size() < 2) return false;
  for (const auto& point : path.points()) {
    if (point.positions_size() != request.pb.start_state().position_size() ||
        !std::all_of(point.positions().begin(), point.positions().end(),
                     [](double q) { return std::isfinite(q); }))
      return false;
  }
  // Clamping an out-of-bounds endpoint must not silently change the task.
  for (int j = 0; j < request.pb.start_state().position_size(); ++j) {
    if (std::abs(path.points(0).positions(j) -
                 request.pb.start_state().position(j)) > 1e-10 ||
        std::abs(path.points(path.points_size() - 1).positions(j) -
                 request.pb.goal_state().position(j)) > 1e-10)
      return false;
  }
  if (!constraints::SatisfiesPathConstraints(request, path)) return false;
  return !request.scene || request.scene->IsPathValidDense(path, 4);
}

using OptimizerPath = automsgs::msgs::trajectory_msgs::JointTrajectory;

// Optimizer iterates can leave a feasible region even after convergence.
struct BestFeasiblePath {
  OptimizerPath path;
  double cost = std::numeric_limits<double>::infinity();

  bool Consider(const MotionPlanRequest& request,
                const OptimizerPath& candidate, double smoothness_cost,
                double obstacle) {
    if (!IsOptimizationPathValid(request, candidate)) return false;
    const double value = smoothness_cost + obstacle * CollisionCost(request, candidate);
    if (std::isfinite(value) && value < cost) {
      path = candidate;
      cost = value;
    }
    return true;
  }
};
template <typename Params, typename Optimize>
proto::MotionPlanResponse RunOptimizer(MotionPlanRequest request, Params params,
                                       const std::string& method,
                                       Optimize optimize) {
  proto::MotionPlanResponse response;
  if (!model::PrepareJointGoal(request.model.get(), request.pb.start_state(),
                          request.pb.mutable_goal_state())) {
    response.set_error_code(ErrorCode::INVALID_ROBOT_STATE);
    response.set_error("Invalid optimizer start or goal joints");
    return response;
  }
  const double requested = request.pb.planning_time();
  if (!std::isfinite(requested) || requested < 0 ||
      !std::isfinite(params.planning_time_limit) ||
      params.planning_time_limit < 0) {
    response.set_error_code(ErrorCode::INVALID_GOAL_CONSTRAINTS);
    response.set_error("Invalid planning time");
    return response;
  }
  const double budget = requested > 0 && params.planning_time_limit > 0
                            ? std::min(requested, params.planning_time_limit)
                            : std::max(requested, params.planning_time_limit);
  const auto started = std::chrono::steady_clock::now();
  std::mt19937 rng(42);
  const auto interrupted = [&] {
    if (!request.StopRequested()) return false;
    response.set_error_code(ErrorCode::PREEMPTED);
    response.set_error("Optimization interrupted");
    return true;
  };
  for (int recovery = 0;; ++recovery) {
    if (interrupted()) return response;
    auto seed =
        InterpolateSeedTrajectory(request, params.num_timesteps, method);
    if (recovery > 0) seed = PerturbSeed(seed, &rng);
    if (budget > 0) {
      params.planning_time_limit =
          budget - std::chrono::duration<double>(
                       std::chrono::steady_clock::now() - started)
                       .count();
      if (params.planning_time_limit <= 0) {
        response.set_error_code(ErrorCode::TIMED_OUT);
        response.set_error("Optimization deadline exceeded");
        return response;
      }
    }
    auto path = optimize(request, std::move(seed), params);
    if (interrupted()) return response;
    if (IsOptimizationPathValid(request, path)) {
      response.mutable_trajectory()->Swap(&path);
      response.set_success(true);
      response.set_error_code(ErrorCode::SUCCESS);
      return response;
    }
    if (!params.enable_failure_recovery ||
        recovery >= params.max_recovery_attempts) {
      response.set_error_code(ErrorCode::PLANNING_FAILED);
      response.set_error("Optimizer found no feasible trajectory");
      return response;
    }
  }
}
}  // namespace

proto::MotionPlanResponse PlanOptimized(const MotionPlanRequest& request,
                                        ChompParams params) {
  const auto nonnegative = [](double value) {
    return std::isfinite(value) && value >= 0;
  };
  if (params.num_timesteps < 3 || params.max_iterations < 1 ||
      !nonnegative(params.smoothness_cost_velocity) ||
      !nonnegative(params.smoothness_cost_acceleration) ||
      !nonnegative(params.smoothness_cost_jerk) ||
      !nonnegative(params.smoothness_cost_weight) ||
      !nonnegative(params.obstacle_cost_weight) ||
      !nonnegative(params.ridge_factor) || !nonnegative(params.learning_rate) ||
      !nonnegative(params.joint_update_limit)) {
    proto::MotionPlanResponse response;
    response.set_error_code(ErrorCode::INVALID_GOAL_CONSTRAINTS);
    response.set_error("Invalid CHOMP iteration or cost parameters");
    return response;
  }
  return RunOptimizer(request, params, params.trajectory_initialization_method,
                      ChompOptimize);
}

proto::MotionPlanResponse PlanOptimized(const MotionPlanRequest& request,
                                        StompParams params) {
  if (params.num_rollouts < 1 || params.max_rollouts < params.num_rollouts ||
      params.num_timesteps < 3 || params.num_iterations < 1 ||
      !std::isfinite(params.noise_stddev) || params.noise_stddev < 0 ||
      !std::isfinite(params.exponentiated_cost_sensitivity) ||
      params.exponentiated_cost_sensitivity < 0 ||
      !std::isfinite(params.collision_penalty) ||
      params.collision_penalty < 0 ||
      !std::isfinite(params.control_cost_weight) ||
      params.control_cost_weight < 0) {
    proto::MotionPlanResponse response;
    response.set_error_code(ErrorCode::INVALID_GOAL_CONSTRAINTS);
    response.set_error("Invalid STOMP rollout or cost parameters");
    return response;
  }
  return RunOptimizer(request, params, "linear", StompOptimize);
}

automsgs::msgs::trajectory_msgs::JointTrajectory ChompOptimize(
    const MotionPlanRequest& request,
    automsgs::msgs::trajectory_msgs::JointTrajectory traj,
    const ChompParams& params) {
  const auto t0 = std::chrono::steady_clock::now();
  if (traj.points_size() < 3) {
    return traj;
  }
  ClampTrajectory(request, &traj);
  const int T = traj.points_size();
  const int dof = traj.points(0).positions_size();
  const int free = T - 2;
  const Eigen::MatrixXd metric = ChompMetric(T, params);
  Eigen::MatrixXd interior = metric.block(1, 1, free, free);
  interior.diagonal().array() += params.ridge_factor;
  Eigen::LDLT<Eigen::MatrixXd> solver(interior);
  if (solver.info() != Eigen::Success || !solver.isPositive() ||
      solver.vectorD().minCoeff() <= 0)
    return {};
  Eigen::MatrixXd positions(T, dof);
  Eigen::MatrixXd gradient(free, dof);
  Eigen::MatrixXd previous = Eigen::MatrixXd::Zero(free, dof);

  VoxelDistanceField voxel_df;
  voxel_df.Build(request.scene.get(), params.voxel_resolution,
                 params.voxel_padding, params.voxel_margin);
  struct RestoreField {
    const VoxelDistanceField* field = g_voxel_df;
    double clearance = g_min_clearance;
    ~RestoreField() {
      g_voxel_df = field;
      g_min_clearance = clearance;
    }
  } restore;
  g_voxel_df = voxel_df.empty() ? nullptr : &voxel_df;
  g_min_clearance = params.min_clearance > 1e-6 ? params.min_clearance : 0.05;

  BestFeasiblePath feasible;
  const auto consider = [&] {
    for (int i = 0; i < T; ++i) {
      for (int j = 0; j < dof; ++j)
        positions(i, j) = traj.points(i).positions(j);
    }
    const Eigen::MatrixXd product = metric * positions;
    gradient = 2 * params.smoothness_cost_weight * product.middleRows(1, free);
    const double energy = (positions.array() * product.array()).sum();
    return feasible.Consider(request, traj,
                             params.smoothness_cost_weight * energy,
                             params.obstacle_cost_weight);
  };
  consider();
  int valid_streak = 0;
  for (int iter = 0; iter < params.max_iterations; ++iter) {
    if (request.StopRequested()) break;
    if (params.planning_time_limit > 0.0) {
      const double elapsed =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
              .count();
      if (elapsed >= params.planning_time_limit) {
        break;
      }
    }
    for (int i = 0; i < free; ++i) {
      const auto obstacle = ObstacleGradientJacobian(
          request, MakeJointStateFromPoint(traj, i + 1));
      for (int j = 0; j < dof; ++j) {
        gradient(i, j) += params.obstacle_cost_weight * obstacle[j];
      }
    }
    Eigen::MatrixXd update = -params.learning_rate * solver.solve(gradient);
    if (!update.allFinite()) break;
    for (int j = 0; j < dof; ++j) {
      if (params.filter_update && free >= 3) {
        const auto col = update.col(j);
        const auto filtered =
            SmoothKernel(std::vector<double>(col.data(), col.data() + free));
        for (int i = 0; i < free; ++i) update(i, j) = filtered[i];
      }
      update.col(j) = 0.85 * update.col(j) + 0.15 * previous.col(j);
      // Bound the whole joint update without distorting its temporal shape.
      const double peak = update.col(j).cwiseAbs().maxCoeff();
      if (peak > params.joint_update_limit)
        update.col(j) *= params.joint_update_limit / peak;
      for (int i = 0; i < free; ++i)
        traj.mutable_points(i + 1)->set_positions(
            j, positions(i + 1, j) + update(i, j));
    }
    previous = std::move(update);

    CopyStatePositionsToPoint(request.pb.goal_state(),
                              traj.mutable_points(traj.points_size() - 1));
    CopyStatePositionsToPoint(request.pb.start_state(), traj.mutable_points(0));
    ClampTrajectory(request, &traj);

    if (consider()) {
      ++valid_streak;
      if (valid_streak >= params.max_iterations_after_collision_free) {
        break;
      }
    } else {
      valid_streak = 0;
    }
  }
  if (feasible.path.points_size()) traj.Swap(&feasible.path);
  return traj;
}

automsgs::msgs::trajectory_msgs::JointTrajectory ChompPolish(const MotionPlanRequest& request,
                                 automsgs::msgs::trajectory_msgs::JointTrajectory traj, int iters) {
  ChompParams params = DefaultChompParams();
  LoadChompParamsFromShare(&params);
  params.max_iterations = std::max(1, iters);
  return ChompOptimize(request, std::move(traj), params);
}

automsgs::msgs::trajectory_msgs::JointTrajectory StompOptimize(
    const MotionPlanRequest& request,
    automsgs::msgs::trajectory_msgs::JointTrajectory seed,
    const StompParams& params) {
  const auto t0 = std::chrono::steady_clock::now();
  ClampTrajectory(request, &seed);
  if (seed.points_size() < 3) {
    return seed;
  }
  automsgs::msgs::trajectory_msgs::JointTrajectory best = seed;
  BestFeasiblePath feasible;
  const auto consider = [&] {
    return feasible.Consider(request, best,
                             params.control_cost_weight * SmoothnessCost(best),
                             params.collision_penalty);
  };
  consider();
  int valid_streak = 0;
  std::mt19937 rng(42);
  std::normal_distribution<double> gauss(0.0, 1.0);

  const auto expired = [&] {
    if (request.StopRequested()) return true;
    return params.planning_time_limit > 0 &&
           std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
                   .count() >= params.planning_time_limit;
  };
  if (expired() || params.noise_stddev == 0) return best;
  const auto transform = planner::stomp::NoiseTransform(best.points_size());
  if (!transform.size()) return {};
  if (expired()) return best;
  const auto smoothing = planner::stomp::SmoothingMatrix(best.points_size());
  if (!smoothing.size()) return {};
  std::vector<planner::stomp::Rollout> rollouts;
  Eigen::VectorXd white(best.points_size());
  for (int it = 0; it < params.num_iterations && !expired(); ++it) {
    // Re-evaluate retained paths because the planning scene may have changed.
    for (auto& rollout : rollouts) {
      if (expired()) break;
      rollout.costs = planner::stomp::LocalCosts(request, rollout.path, params);
    }
    for (int r = 0; r < params.num_rollouts && !expired(); ++r) {
      auto candidate = best;
      for (int j = 0; j < candidate.points(0).positions_size(); ++j) {
        for (int i = 0; i < white.size(); ++i) white[i] = gauss(rng);
        const Eigen::VectorXd noise = params.noise_stddev * (transform * white);
        for (int i = 1; i + 1 < candidate.points_size(); ++i) {
          auto* point = candidate.mutable_points(i);
          point->set_positions(j, point->positions(j) + noise[i]);
        }
      }
      ClampTrajectory(request, &candidate);
      auto costs = planner::stomp::LocalCosts(request, candidate, params);
      if (costs.allFinite())
        rollouts.push_back({std::move(candidate), std::move(costs)});
    }
    if (rollouts.empty() || expired()) break;
    const auto update = planner::stomp::WeightedUpdate(
        best, rollouts, params.exponentiated_cost_sensitivity);
    if (!update.allFinite()) break;
    planner::stomp::RetainHistory(params, &rollouts);
    const Eigen::MatrixXd filtered = smoothing * update;
    if (!filtered.allFinite()) break;
    // Projection can produce nonzero endpoint rows. Only move free joints.
    for (int i = 1; i + 1 < best.points_size(); ++i) {
      auto* point = best.mutable_points(i);
      for (int j = 0; j < point->positions_size(); ++j) {
        point->set_positions(j, point->positions(j) + filtered(i, j));
      }
    }
    CopyStatePositionsToPoint(request.pb.start_state(), best.mutable_points(0));
    CopyStatePositionsToPoint(request.pb.goal_state(),
                              best.mutable_points(best.points_size() - 1));
    ClampTrajectory(request, &best);

    if (consider()) {
      ++valid_streak;
      if (valid_streak >= params.num_iterations_after_valid) {
        break;
      }
    } else {
      valid_streak = 0;
    }
  }
  if (feasible.path.points_size()) best.Swap(&feasible.path);
  return best;
}

}  // namespace utils
}  // namespace automanip
