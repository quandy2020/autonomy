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
#include "automanip/constraints/joint_goals.hpp"
#include "automanip/model/error_codes.hpp"
#include "automanip/model/link_forward_kinematics.hpp"
#include "automanip/common/kinematics_interface.hpp"
#include "automanip/planner/chomp/voxel_distance_field.hpp"
#include "automanip/model/pose_math.hpp"
#include "automanip/motion/collision/link_collision_geometry.hpp"
#include "automanip/motion/scene/planning_scene.hpp"

namespace automanip {
namespace utils {

using planner::MotionPlanRequest;
using planner::ChompParams;
using planner::StompParams;
using planner::DefaultChompParams;
using planner::LoadChompParamsFromShare;
using planner::VoxelDistanceField;

Eigen::Vector3d ChompObstacleGradient(
    const Eigen::Vector3d& velocity, const Eigen::Vector3d& acceleration,
    double potential, const Eigen::Vector3d& potential_gradient) {
  const double speed = velocity.norm();
  // At a repeated point the unit tangent is undefined. Use local repulsion.
  if (speed < 1e-8) return potential_gradient;
  const Eigen::Vector3d tangent = velocity / speed;
  const Eigen::Vector3d variation =
      speed * potential_gradient - (potential / speed) * acceleration;
  return variation - tangent * tangent.dot(variation);
}

namespace {


// Unit-step velocity, acceleration and jerk stencils used by CHOMP.
constexpr double kDerivativeRules[3][7] = {
    {0, 0, -2.0 / 6, -3.0 / 6, 1, -1.0 / 6, 0},
    {0, -1.0 / 12, 16.0 / 12, -30.0 / 12, 16.0 / 12, -1.0 / 12, 0},
    {0, 1.0 / 12, -17.0 / 12, 46.0 / 12, -46.0 / 12, 17.0 / 12, -1.0 / 12}};

/** MoveIt CHOMP potential of signed distance d (ε = clearance). */
double DistancePotential(double d, double eps) {
  if (d > eps) {
    return 0.0;
  }
  if (d >= 0.0) {
    return 0.5 * (d - eps) * (d - eps) / eps;
  }
  return -d + 0.5 * eps;
}

/** ∂V/∂d for DistancePotential. */
double DistancePotentialDeriv(double d, double eps) {
  if (d > eps) {
    return 0.0;
  }
  if (d >= 0.0) {
    return (d - eps) / eps;
  }
  return -1.0;
}

using Pose = automsgs::msgs::geometry_msgs::Pose;
struct LinkSphere {
  std::string link;
  Pose origin;
  double radius;
};

// Cover elongated collision bodies with overlapping spheres along their long
// axis. The bounding box of a mesh is computed once per solve, outside FK.
std::vector<LinkSphere> LinkSpheres(const MotionPlanRequest& request) {
  std::vector<LinkSphere> spheres;
  if (!request.link_tree) return {{"", model::IdentityPose(), 0}};
  if (!request.link_shapes || request.link_shapes->empty()) {
    for (const auto& link : request.link_tree->LinkNames())
      spheres.push_back({link, model::IdentityPose(), 0});
    return spheres;
  }
  using Kind = collision::LinkShapeKind;
  for (const auto& shape : request.link_shapes->Shapes()) {
    if (shape.kind == Kind::kSphere) {
      spheres.push_back({shape.link_name, shape.origin, shape.size_x});
      continue;
    }
    Eigen::Vector3d half(shape.size_x / 2, shape.size_y / 2, shape.size_z / 2);
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    if (shape.kind == Kind::kCylinder) {
      half.x() = half.y() = shape.size_x;
    } else if (shape.kind == Kind::kMesh || shape.kind == Kind::kConvex) {
      const auto& vertices = shape.kind == Kind::kMesh ? shape.mesh_vertices
                                                       : shape.convex_vertices;
      Eigen::AlignedBox3d bounds;
      for (const auto& v : vertices)
        bounds.extend(Eigen::Vector3d(v.x, v.y, v.z));
      if (bounds.isEmpty()) continue;
      center = bounds.center();
      half = bounds.sizes() / 2;
    }
    Eigen::Index axis = 2;
    if (shape.kind != Kind::kCylinder) half.maxCoeff(&axis);
    const double length = half[axis];
    half[axis] = 0;
    const double width =
        shape.kind == Kind::kCylinder ? shape.size_x : half.norm();
    const int count = static_cast<int>(
        std::clamp(std::ceil(length / std::max(0.001, width)), 1.0, 32.0));
    for (int i = 0; i < count; ++i) {
      Eigen::Vector3d offset = center;
      offset[axis] += length * ((2 * i + 1.0) / count - 1);
      const auto local = model::PoseFromRollPitchYawXyz(0, 0, 0, offset.x(),
                                                        offset.y(), offset.z());
      spheres.push_back({shape.link_name,
                         model::ComposePoses(shape.origin, local),
                         std::hypot(width, length / count)});
    }
  }
  return spheres;
}

using Points = std::vector<Eigen::Vector3d>;
using SpherePairs = std::vector<std::pair<std::size_t, std::size_t>>;

SpherePairs SelfCollisionPairs(const MotionPlanRequest& request,
                               const std::vector<LinkSphere>& spheres) {
  SpherePairs pairs;
  if (!request.scene || !request.link_tree || !request.link_shapes)
    return pairs;
  const auto& joints = request.link_tree->Joints();
  for (std::size_t i = 0; i < spheres.size(); ++i) {
    for (std::size_t j = i + 1; j < spheres.size(); ++j) {
      const auto& a = spheres[i].link;
      const auto& b = spheres[j].link;
      if (a == b || request.scene->IsCollisionAllowed(a, b)) continue;
      const bool adjacent =
          std::any_of(joints.begin(), joints.end(), [&](const auto& joint) {
            return (joint.parent_link() == a && joint.child_link() == b) ||
                   (joint.parent_link() == b && joint.child_link() == a);
          });
      if (!adjacent) pairs.emplace_back(i, j);
    }
  }
  return pairs;
}

using State = automsgs::msgs::sensor_msgs::JointState;

bool CollisionPoints(const MotionPlanRequest& request, const State& state,
                     const std::vector<LinkSphere>& spheres, Points* points) {
  if (request.link_tree) {
    std::unordered_map<std::string, automsgs::msgs::geometry_msgs::Pose> poses;
    if (!request.link_tree->ComputeAllLinkPoses(state, &poses)) return false;
    points->reserve(spheres.size());
    for (const auto& sphere : spheres) {
      const auto link = poses.find(sphere.link);
      if (link == poses.end()) return false;
      const auto pose = model::ComposePoses(link->second, sphere.origin);
      const auto& p = pose.position();
      points->emplace_back(p.x(), p.y(), p.z());
      if (!points->back().allFinite()) return false;
    }
    return !points->empty();
  }
  Pose pose;
  if (!request.kinematics || !request.kinematics->GetPositionFK(state, &pose))
    return false;
  const auto& p = pose.position();
  points->emplace_back(p.x(), p.y(), p.z());
  return points->back().allFinite();
}

// Evaluate the whole path even in stochastic mode. Only the selected gradient
// row is sampled, so costs remain comparable across iterations.
double ChompObstacles(
    const MotionPlanRequest& request,
    const automsgs::msgs::trajectory_msgs::JointTrajectory& path,
    const ChompParams& params, const VoxelDistanceField& field,
    const std::vector<LinkSphere>& spheres, const SpherePairs& pairs,
    int selected, Eigen::MatrixXd* gradient) {
  if (!request.scene || (field.empty() && pairs.empty()) ||
      params.obstacle_cost_weight == 0)
    return 0;
  const int n = path.points_size();
  const int dof = gradient->cols();
  const auto reference = request.scene->GetCurrentState();
  std::vector<State> states(n);
  std::vector<Points> points(n);
  constexpr double invalid = std::numeric_limits<double>::infinity();
  for (int i = 0; i < n; ++i) {
    if (request.StopRequested()) return invalid;
    states[i] = MakeJointStateFromPoint(path, i);
    if (request.link_tree)
      states[i] = WithOtherJointPositions(states[i], reference);
    if (!CollisionPoints(request, states[i], spheres, &points[i]))
      return invalid;
  }
  double cost = 0;
  for (int i = 1; i + 1 < n; ++i) {
    if (request.StopRequested()) return invalid;
    // Reuse each perturbed full-chain FK across all active links.
    std::vector<std::pair<Points, Points>> columns(dof);
    // Self-collision uses the relative center and relative Jacobian. A world
    // obstacle is the same calculation with the second center fixed at zero.
    const auto accumulate = [&](std::size_t a, std::size_t b) {
      const bool self = b < spheres.size();
      const auto relative = [&](const Points& sample) -> Eigen::Vector3d {
        if (self) return sample[a] - sample[b];
        return sample[a];
      };
      const Eigen::Vector3d p = relative(points[i]);
      const auto& link = spheres[a].link;
      const double d = (self ? p.norm() - spheres[b].radius
                             : field.Distance(p.x(), p.y(), p.z(),
                                              request.scene.get(), link)) -
                       spheres[a].radius;
      const double potential = DistancePotential(d, params.min_clearance);
      if (potential == 0) return true;
      Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
      Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();
      for (int k = 0; k < 7; ++k) {
        const auto& sample = points[std::clamp(i + k - 3, 0, n - 1)];
        velocity += kDerivativeRules[0][k] * relative(sample);
        acceleration += kDerivativeRules[1][k] * relative(sample);
      }
      cost += potential * velocity.norm();
      if (selected >= 0 && selected != i) return true;
      Eigen::Vector3d normal;
      if (self)
        normal = p.normalized();
      else
        field.Gradient(p.x(), p.y(), p.z(), &normal.x(), &normal.y(),
                       &normal.z(), request.scene.get(), link);
      Eigen::Vector3d force = ChompObstacleGradient(
          velocity, acceleration, potential,
          DistancePotentialDeriv(d, params.min_clearance) * normal);
      Eigen::MatrixXd jacobian;
      if (!request.link_tree && request.kinematics &&
          request.kinematics->GetJacobian(states[i], &jacobian) &&
          jacobian.rows() == 6 && jacobian.cols() == dof &&
          jacobian.allFinite()) {
        jacobian.conservativeResize(3, dof);
      } else {
        jacobian.resize(3, dof);
        constexpr double h = 1e-4;
        for (int j = 0; j < dof; ++j) {
          auto& [plus, minus] = columns[j];
          if (plus.empty()) {
            auto q = states[i];
            q.set_position(j, states[i].position(j) + h);
            if (!CollisionPoints(request, q, spheres, &plus)) return false;
            q.set_position(j, states[i].position(j) - h);
            if (!CollisionPoints(request, q, spheres, &minus)) return false;
          }
          jacobian.col(j) = (relative(plus) - relative(minus)) / (2 * h);
        }
      }
      if (params.use_pseudo_inverse) {
        Eigen::Matrix3d gram = jacobian * jacobian.transpose();
        gram.diagonal().array() += params.pseudo_inverse_ridge_factor;
        force = gram.ldlt().solve(force).eval();
      }
      gradient->row(i - 1) +=
          params.obstacle_cost_weight * force.transpose() * jacobian;
      return true;
    };
    if (!field.empty())
      for (std::size_t a = 0; a < spheres.size(); ++a)
        if (!accumulate(a, spheres.size())) return invalid;
    for (const auto& [a, b] : pairs)
      if (!accumulate(a, b)) return invalid;
  }
  return params.obstacle_cost_weight * cost;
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
  const bool cubic = (method == "cubic" || method == "cubic-spline");
  const bool quintic = (method == "quintic" || method == "quintic-spline");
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
  if (request.StopRequested() || path.points_size() < 2 ||
      request.pb.start_state().position_size() !=
          request.pb.goal_state().position_size())
    return false;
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
  if (!constraints::SatisfiesPathConstraints(request, path) ||
      request.StopRequested())
    return false;
  return (!request.scene || request.scene->IsPathValidDense(path, 4)) &&
         !request.StopRequested();
}

using OptimizerPath = automsgs::msgs::trajectory_msgs::JointTrajectory;

// Both solvers factor dense timestep matrices. Bound externally supplied sizes
// before allocating any of the quadratic workspaces.
constexpr int kMaxOptimizerSteps = 2048;

OptimizerPath ReferenceSeed(const MotionPlanRequest& request, int steps) {
  const auto& input = request.pb.reference_trajectory();
  const auto& start = request.pb.start_state();
  const auto& goal = request.pb.goal_state();
  const auto& names = start.name_size() ? start.name() : goal.name();
  const int n = input.points_size();
  if (n < 2 || n > kMaxOptimizerSteps ||
      names.size() != start.position_size() ||
      input.joint_names_size() != names.size())
    return {};
  const std::vector<std::string> order(names.begin(), names.end());
  OptimizerPath path;
  for (int i = 0; i < n; ++i) {
    if (input.points(i).positions_size() != names.size()) return {};
    auto state = GroupPositions(MakeJointStateFromPoint(input, i), order);
    if (state.position_size() != names.size()) return {};
    if (i == 0) {
      for (int j = 0; j < names.size(); ++j) {
        if (model::IsContinuousJoint(request.model.get(), names.Get(j)))
          state.set_position(
              j, model::NearestAngle(start.position(j), state.position(j)));
      }
    }
    AddTrajectoryPoint(&path, state, static_cast<double>(i) / (n - 1));
  }
  if (!model::UnwindPath(request.model.get(), &path)) return {};
  for (int j = 0; j < names.size(); ++j) {
    if (std::abs(path.points(0).positions(j) - start.position(j)) > 1e-10 ||
        std::abs(path.points(n - 1).positions(j) - goal.position(j)) > 1e-10)
      return {};
  }
  CopyStatePositionsToPoint(start, path.mutable_points(0));
  CopyStatePositionsToPoint(goal, path.mutable_points(n - 1));
  // A two-point reference has no free variables. Preserve all knots otherwise.
  if (n == 2) return InterpolateSeedTrajectory(request, steps);
  return path;
}

// Optimizer iterates can leave a feasible region even after convergence.
struct BestFeasiblePath {
  OptimizerPath path;
  double cost = std::numeric_limits<double>::infinity();

  bool Consider(const MotionPlanRequest& request,
                const OptimizerPath& candidate, double value) {
    if (!std::isfinite(value) || !IsOptimizationPathValid(request, candidate))
      return false;
    if (value < cost) {
      path = candidate;
      cost = value;
    }
    return true;
  }
};

OptimizerPath ChompAttempt(const MotionPlanRequest& request,
                           OptimizerPath& path, const ChompParams& params,
                           std::mt19937& rng);
OptimizerPath StompAttempt(const MotionPlanRequest& request, OptimizerPath seed,
                           const StompParams& params, std::mt19937& rng);

template <typename Params, typename Optimize>
proto::MotionPlanResponse RunOptimizer(MotionPlanRequest request, Params params,
                                       const std::string& method,
                                       Optimize optimize) {
  proto::MotionPlanResponse response;
  const int attempts = request.pb.max_attempts();
  if (attempts < 0) {
    response.set_error_code(ErrorCode::INVALID_GOAL_CONSTRAINTS);
    response.set_error("Invalid optimizer attempt count");
    return response;
  }
  // max_attempts includes the first solve. A zero value leaves the configured
  // recovery policy in charge.
  int retries =
      params.enable_failure_recovery ? params.max_recovery_attempts : 0;
  if (attempts > 0) retries = std::min(retries, attempts - 1);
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
  if (request.pb.goal_constraints_size()) {
    request.pb.set_planning_time(budget);
    return constraints::PlanJointGoals(
        request, [&](const MotionPlanRequest& candidate) {
          return RunOptimizer(candidate, params, method, optimize);
        });
  }
  if (!model::PrepareJointGoal(request.model.get(), request.pb.start_state(),
                               request.pb.mutable_goal_state())) {
    response.set_error_code(ErrorCode::INVALID_ROBOT_STATE);
    response.set_error("Invalid optimizer start or goal joints");
    return response;
  }
  const auto started = std::chrono::steady_clock::now();
  std::mt19937 rng(42);
  // All solver callbacks run synchronously. Latch the first stop reason so
  // a transient cancellation cannot be lost between a rollout and publication.
  auto cancel = std::move(request.stop_requested);
  request.stop_requested = [&] {
    if (response.error_code() == ErrorCode::PREEMPTED ||
        response.error_code() == ErrorCode::TIMED_OUT)
      return true;
    if (cancel && cancel()) {
      response.set_error_code(ErrorCode::PREEMPTED);
      response.set_error("Optimization interrupted");
      return true;
    }
    if (budget > 0 && std::chrono::duration<double>(
                          std::chrono::steady_clock::now() - started)
                              .count() >= budget) {
      response.set_error_code(ErrorCode::TIMED_OUT);
      response.set_error("Optimization deadline exceeded");
      return true;
    }
    return false;
  };
  if (request.StopRequested()) return response;
  auto seed =
      request.pb.has_reference_trajectory()
          ? ReferenceSeed(request, params.num_timesteps)
          : InterpolateSeedTrajectory(request, params.num_timesteps, method);
  if (request.StopRequested()) return response;
  if (!seed.points_size()) {
    response.set_error_code(ErrorCode::INVALID_MOTION_PLAN);
    response.set_error(
        "Invalid optimizer reference trajectory or mismatched endpoints");
    return response;
  }
  for (int recovery = 0;; ++recovery) {
    if (request.StopRequested()) return response;
    auto path = optimize(request, seed, params, rng, recovery);
    if (request.StopRequested()) return response;
    const bool valid = IsOptimizationPathValid(request, path);
    if (request.StopRequested()) return response;
    if (valid) {
      response.mutable_trajectory()->Swap(&path);
      response.set_success(true);
      response.set_error_code(ErrorCode::SUCCESS);
      return response;
    }
    if (recovery >= retries) {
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
  const auto& method = params.trajectory_initialization_method;
  const bool known_method =
      method == "linear" || method == "linear-interpolation" ||
      method == "cubic" || method == "cubic-spline" || method == "quintic" ||
      method == "quintic-spline" ||
      (method == "fillTrajectory" && request.pb.has_reference_trajectory());
  if (!known_method || params.num_timesteps > kMaxOptimizerSteps ||
      params.max_iterations_after_collision_free < 0 ||
      params.max_recovery_attempts < 0 || !nonnegative(params.min_clearance) ||
      params.min_clearance == 0 || !nonnegative(params.voxel_resolution) ||
      params.voxel_resolution == 0 || !nonnegative(params.voxel_padding) ||
      !nonnegative(params.voxel_margin) ||
      !nonnegative(params.collision_threshold) ||
      !nonnegative(params.pseudo_inverse_ridge_factor) ||
      (params.use_pseudo_inverse && params.pseudo_inverse_ridge_factor == 0) ||
      params.num_timesteps < 3 || params.max_iterations < 1 ||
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
  return RunOptimizer(request, params, method,
                      [](const MotionPlanRequest& req, OptimizerPath& seed,
                         ChompParams attempt, std::mt19937& rng, int recovery) {
                        // Continue from the last iterate with MoveIt's recovery
                        // increments. The caller's deadline remains a hard
                        // upper bound across all attempts.
                        attempt.learning_rate += 0.02 * recovery;
                        attempt.ridge_factor += 0.002 * recovery;
                        attempt.max_iterations +=
                            50 * std::min(recovery,
                                          (std::numeric_limits<int>::max() -
                                           attempt.max_iterations) /
                                              50);
                        return ChompAttempt(req, seed, attempt, rng);
                      });
}

proto::MotionPlanResponse PlanOptimized(const MotionPlanRequest& request,
                                        StompParams params) {
  const auto& deviations = params.noise_stddev_per_joint;
  if ((!deviations.empty() &&
       deviations.size() != static_cast<std::size_t>(
                                request.pb.start_state().position_size())) ||
      !std::all_of(deviations.begin(), deviations.end(),
                   [](double d) { return std::isfinite(d) && d >= 0; }) ||
      params.num_timesteps > kMaxOptimizerSteps ||
      params.num_iterations_after_valid < 0 ||
      params.max_recovery_attempts < 0 || !std::isfinite(params.delta_t) ||
      params.delta_t <= 0 || !std::isfinite(params.constraint_penalty) ||
      params.constraint_penalty < 0 || !std::isfinite(params.min_clearance) ||
      params.min_clearance < 0 || params.num_rollouts < 1 ||
      params.max_rollouts < params.num_rollouts || params.num_timesteps < 3 ||
      params.num_iterations < 1 || !std::isfinite(params.noise_stddev) ||
      params.noise_stddev < 0 ||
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
  // Retrying a deterministic seed with no exploration cannot improve it.
  if (deviations.empty() ? params.noise_stddev == 0
                         : std::all_of(deviations.begin(), deviations.end(),
                                       [](double d) { return d == 0; }))
    params.enable_failure_recovery = false;
  return RunOptimizer(
      request, params, "linear",
      [](const MotionPlanRequest& req, const OptimizerPath& seed,
         const StompParams& attempt, std::mt19937& rng, int) {
        // Restart from the original geometry with fresh correlated samples.
        // Reuse the random stream, not the sampled paths or their costs.
        return StompAttempt(req, seed, attempt, rng);
      });
}

namespace {
OptimizerPath ChompAttempt(const MotionPlanRequest& request,
                           OptimizerPath& traj, const ChompParams& params,
                           std::mt19937& random) {
  const auto t0 = std::chrono::steady_clock::now();
  if (request.StopRequested() || traj.points_size() > kMaxOptimizerSteps)
    return {};
  if (traj.points_size() < 3)
    return IsOptimizationPathValid(request, traj) ? traj : OptimizerPath{};
  for (const auto& point : traj.points())
    if (point.positions_size() != request.pb.start_state().position_size())
      return {};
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

  const auto spheres = LinkSpheres(request);
  const auto pairs = SelfCollisionPairs(request, spheres);
  double margin = std::max(params.voxel_margin, params.min_clearance);
  for (const auto& sphere : spheres)
    margin = std::max(
        margin, sphere.radius + params.min_clearance + params.voxel_resolution);
  VoxelDistanceField voxel_df;
  voxel_df.Build(request.scene.get(), params.voxel_resolution,
                 std::max(params.voxel_padding, margin), margin);

  std::uniform_int_distribution<int> sample(1, free);
  BestFeasiblePath feasible;
  bool evaluation_failed = false;
  bool below_threshold = false;
  const auto consider = [&] {
    for (int i = 0; i < T; ++i) {
      for (int j = 0; j < dof; ++j)
        positions(i, j) = traj.points(i).positions(j);
    }
    const Eigen::MatrixXd product = metric * positions;
    gradient = 2 * params.smoothness_cost_weight * product.middleRows(1, free);
    const double energy = (positions.array() * product.array()).sum();
    const double obstacle = ChompObstacles(
        request, traj, params, voxel_df, spheres, pairs,
        params.use_stochastic_descent ? sample(random) : -1, &gradient);
    below_threshold =
        !params.filter_mode && obstacle < params.collision_threshold;
    evaluation_failed = !std::isfinite(obstacle) || !gradient.allFinite();
    return feasible.Consider(request, traj,
                             params.smoothness_cost_weight * energy + obstacle);
  };
  consider();
  int valid_streak = 0;
  for (int iter = 0; iter < params.max_iterations; ++iter) {
    if (evaluation_failed || request.StopRequested()) break;
    if (params.planning_time_limit > 0.0) {
      const double elapsed =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
              .count();
      if (elapsed >= params.planning_time_limit) {
        break;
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
      if (params.filter_update)
        update.col(j) = 0.85 * update.col(j) + 0.15 * previous.col(j);
      // Correct the largest violation along the minimum-metric-cost direction.
      const auto* limit =
          request.model && j < traj.joint_names_size()
              ? request.model->GetJointLimits(traj.joint_names(j))
              : nullptr;
      if (limit && limit->has_position_limits()) {
        for (int pass = 0; pass < 10; ++pass) {
          int worst = 0;
          double correction = 0;
          for (int i = 0; i < free; ++i) {
            const double q = positions(i + 1, j) + update(i, j);
            const double delta =
                std::clamp(q, limit->min_position(), limit->max_position()) - q;
            if (std::abs(delta) > std::abs(correction)) {
              worst = i;
              correction = delta;
            }
          }
          if (std::abs(correction) < 1e-10) break;
          const Eigen::VectorXd direction =
              solver.solve(Eigen::VectorXd::Unit(free, worst));
          if (!direction.allFinite() || direction[worst] <= 0) return {};
          update.col(j) += direction * (correction / direction[worst]);
        }
      }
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
      if (below_threshold ||
          valid_streak >= params.max_iterations_after_collision_free) {
        break;
      }
    } else {
      valid_streak = 0;
    }
  }
  return std::move(feasible.path);
}

OptimizerPath StompAttempt(const MotionPlanRequest& request, OptimizerPath seed,
                           const StompParams& params, std::mt19937& rng) {
  const auto t0 = std::chrono::steady_clock::now();
  if (request.StopRequested() || seed.points_size() > kMaxOptimizerSteps)
    return {};
  ClampTrajectory(request, &seed);
  if (seed.points_size() < 3)
    return IsOptimizationPathValid(request, seed) ? seed : OptimizerPath{};
  for (const auto& point : seed.points())
    if (point.positions_size() != request.pb.start_state().position_size())
      return {};
  auto& best = seed;
  BestFeasiblePath feasible;
  const auto consider = [&] {
    const auto costs = planner::stomp::LocalCosts(request, best, params);
    return costs.size() == best.points_size() &&
           feasible.Consider(request, best, costs.sum());
  };
  consider();
  int valid_streak = 0;
  std::normal_distribution<double> gauss(0.0, 1.0);

  const auto expired = [&] {
    if (request.StopRequested()) return true;
    return params.planning_time_limit > 0 &&
           std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
                   .count() >= params.planning_time_limit;
  };
  const auto& deviations = params.noise_stddev_per_joint;
  if (!deviations.empty() &&
      deviations.size() !=
          static_cast<std::size_t>(best.points(0).positions_size()))
    return {};
  if (expired() ||
      (deviations.empty() ? params.noise_stddev == 0
                          : std::all_of(deviations.begin(), deviations.end(),
                                        [](double x) { return x == 0; })))
    return std::move(feasible.path);
  const auto transform = planner::stomp::NoiseTransform(best.points_size());
  if (!transform.size()) return {};
  if (expired()) return std::move(feasible.path);
  const auto smoothing = planner::stomp::SmoothingMatrix(best.points_size());
  if (!smoothing.size()) return {};
  std::vector<planner::stomp::Rollout> rollouts;
  Eigen::VectorXd white(best.points_size());
  for (int it = 0; it < params.num_iterations && !expired(); ++it) {
    // Re-evaluate retained paths because the planning scene may have changed.
    for (auto& rollout : rollouts) {
      if (expired()) break;
      rollout.costs = planner::stomp::LocalCosts(request, rollout.path, params,
                                                 &rollout.joint_costs);
      if (rollout.costs.size() != best.points_size() ||
          !rollout.costs.allFinite())
        return std::move(feasible.path);
    }
    for (int r = 0; r < params.num_rollouts && !expired(); ++r) {
      auto candidate = best;
      for (int j = 0; j < candidate.points(0).positions_size(); ++j) {
        for (int i = 0; i < white.size(); ++i) white[i] = gauss(rng);
        const double scale =
            deviations.empty() ? params.noise_stddev : deviations[j];
        const Eigen::VectorXd noise = scale * (transform * white);
        for (int i = 1; i + 1 < candidate.points_size(); ++i) {
          auto* point = candidate.mutable_points(i);
          point->set_positions(j, point->positions(j) + noise[i]);
        }
      }
      ClampTrajectory(request, &candidate);
      Eigen::MatrixXd joint_costs;
      auto costs =
          planner::stomp::LocalCosts(request, candidate, params, &joint_costs);
      if (costs.size() == best.points_size() && costs.allFinite()) {
        // A feasible sample may be lost when averaging across obstacle sides.
        if (costs.sum() < feasible.cost)
          feasible.Consider(request, candidate, costs.sum());
        rollouts.push_back(
            {std::move(candidate), std::move(costs), std::move(joint_costs)});
      }
    }
    if (rollouts.empty() || expired()) break;
    const auto update = planner::stomp::WeightedUpdate(
        best, rollouts, params.exponentiated_cost_sensitivity);
    if (!update.size() || !update.allFinite()) break;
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
  return std::move(feasible.path);
}

}  // namespace

OptimizerPath ChompOptimize(const MotionPlanRequest& request,
                            OptimizerPath traj, const ChompParams& params) {
  std::mt19937 rng(42);
  auto path = ChompAttempt(request, traj, params, rng);
  if (request.StopRequested()) return {};
  return path;
}

automsgs::msgs::trajectory_msgs::JointTrajectory ChompPolish(
    const MotionPlanRequest& request,
    automsgs::msgs::trajectory_msgs::JointTrajectory traj, int iters) {
  ChompParams params = DefaultChompParams();
  std::string error;
  if (!LoadChompParamsFromShare(&params, &error) && !error.empty()) return {};
  params.max_iterations = std::max(1, iters);
  return ChompOptimize(request, std::move(traj), params);
}

OptimizerPath StompOptimize(const MotionPlanRequest& request,
                            OptimizerPath seed, const StompParams& params) {
  std::mt19937 rng(42);
  auto path = StompAttempt(request, std::move(seed), params, rng);
  if (request.StopRequested()) return {};
  return path;
}

}  // namespace utils
}  // namespace automanip
