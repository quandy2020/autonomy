/*
 * Copyright 2026 The Openbot Authors
 *
 * Constraint checkers for MotionPlanRequest (MoveIt kinematic_constraints).
 */

#pragma once

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <string>
#include <vector>

#include "automanip/model/error_codes.hpp"
#include "automanip/model/continuous_joint_path.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/common/kinematics_interface.hpp"
#include "automanip/common/planner_interface.hpp"
#include "automanip/motion/scene/planning_scene.hpp"
#include "automanip/motion/kinematics/validated_ik.hpp"
#include "automanip/pipeline/start_state_prefix.hpp"

namespace automanip {
namespace constraints {

// Numerical slack for Cartesian tolerance checks (metres / radians). Mirrors
// the 2 * epsilon slack MoveIt applies in JointConstraint::decide, sized for
// double round-off from FK/IK and quaternion normalization.
constexpr double kCartesianToleranceEpsilon = 1e-9;

// Fraction of the tolerance used when projecting a pose onto a Cartesian
// constraint. Leaving 2% headroom keeps the projected target strictly inside
// the tolerance region so IK/FK round-off cannot push the result back out.
constexpr double kCartesianProjectionHeadroom = 0.98;

/**
 * @brief Normalize @p angle into [-pi, pi] (MoveIt normalizeAngle).
 *
 * Mirrors the helper used by moveit::core::JointConstraint::configure and
 * decide so continuous-joint comparisons match MoveIt exactly.
 */
inline double NormalizeAngle(double angle) {
  const double pi = std::acos(-1.0);
  double v = std::fmod(angle, 2.0 * pi);
  if (v < -pi) {
    v += 2.0 * pi;
  } else if (v > pi) {
    v -= 2.0 * pi;
  }
  return v;
}

/**
 * @brief Evaluate one MoveIt JointConstraint against joint position @p q.
 *
 * Mirrors moveit::core::JointConstraint::configure + decide:
 * - continuous joints normalize the constraint position and compare the
 *   shortest angular distance (MoveIt's signed wrap adjustment);
 * - bounded joints snap a constraint band that lies completely outside the
 *   model limits onto the nearest limit with epsilon tolerance;
 * - the tolerance check carries MoveIt's 2 * epsilon slack.
 *
 * @param[in] c Joint constraint to evaluate.
 * @param[in] robot_model Optional model used for joint type and limits.
 * @param[in] q Joint position to test.
 * @return true when @p q satisfies @p c.
 */
inline bool SatisfiesJointConstraint(
    const automsgs::msgs::moveit_msgs::JointConstraint& c,
    const model::RobotModel* robot_model, double q) {
  if (!std::isfinite(q) || !std::isfinite(c.position()) ||
      !std::isfinite(c.tolerance_above()) ||
      !std::isfinite(c.tolerance_below())) {
    return false;
  }
  if (c.tolerance_above() < 0.0 || c.tolerance_below() < 0.0) {
    return false;
  }
  const double eps = std::numeric_limits<double>::epsilon();
  double target = c.position();
  double tol_above = c.tolerance_above();
  double tol_below = c.tolerance_below();
  double dif = 0.0;
  if (model::IsContinuousJoint(robot_model, c.joint_name())) {
    target = NormalizeAngle(target);
    dif = NormalizeAngle(q) - target;
    const double pi = std::acos(-1.0);
    if (dif > pi) {
      dif = 2.0 * pi - dif;
    } else if (dif < -pi) {
      dif += 2.0 * pi;  // MoveIt includes a sign change so dif > 0.
    }
  } else {
    const auto* limits =
        robot_model ? robot_model->GetJointLimits(c.joint_name()) : nullptr;
    if (limits && limits->has_position_limits()) {
      if (limits->min_position() > target + tol_above) {
        target = limits->min_position();
        tol_above = eps;
      } else if (limits->max_position() < target - tol_below) {
        target = limits->max_position();
        tol_below = eps;
      }
    }
    dif = q - target;
  }
  return dif <= tol_above + 2.0 * eps && dif >= -tol_below - 2.0 * eps;
}

/**
 * @brief Resolve the joint order of @p state for constraint checks.
 *
 * Named states keep their own order. A nameless state (positions only, as
 * accepted by MotionPlanRequest) is interpreted positionally in planning-group
 * order, falling back to the model's non-fixed joints (the same convention
 * FixStartStateBounds uses). Returns an empty vector when the state cannot be
 * matched to a joint set.
 */
inline std::vector<std::string> ResolveStateJointNames(
    const planner::MotionPlanRequest& req,
    const automsgs::msgs::sensor_msgs::JointState& state) {
  if (state.name_size() == state.position_size() && state.name_size() > 0) {
    return std::vector<std::string>(state.name().begin(), state.name().end());
  }
  if (state.name_size() > 0 || state.position_size() == 0) {
    return {};
  }
  if (!req.model) {
    return {};
  }
  std::vector<std::string> names;
  if (!req.pb.group().empty()) {
    names = req.model->GetJointNames(req.pb.group());
  }
  if (names.size() != static_cast<std::size_t>(state.position_size())) {
    names.clear();
    for (const auto& joint : req.model->Joints()) {
      if (joint.type() != "fixed") names.push_back(joint.name());
    }
  }
  if (names.size() != static_cast<std::size_t>(state.position_size())) {
    return {};
  }
  return names;
}

/**
 * @brief Return a named copy of @p state for name-based constraint lookups.
 *
 * Named states are returned unchanged; nameless states are mapped through
 * ResolveStateJointNames. Returns an empty state when the joint order cannot
 * be resolved.
 */
inline automsgs::msgs::sensor_msgs::JointState NamedStateForConstraints(
    const planner::MotionPlanRequest& req,
    const automsgs::msgs::sensor_msgs::JointState& state) {
  if (state.name_size() == state.position_size() && state.name_size() > 0) {
    return state;
  }
  const auto names = ResolveStateJointNames(req, state);
  if (names.empty()) return {};
  automsgs::msgs::sensor_msgs::JointState named;
  for (std::size_t i = 0; i < names.size(); ++i) {
    named.add_name(names[i]);
    named.add_position(state.position(static_cast<int>(i)));
  }
  return named;
}

/**
 * @brief Check whether @p state satisfies all joint constraints in @p req.
 * @param[in] req Request carrying joint constraints.
 * @param[in] state Joint state to test.
 * @return true if every constraint is met (or no constraints).
 */
inline bool SatisfiesJointConstraints(const planner::MotionPlanRequest& req,
                                      const automsgs::msgs::sensor_msgs::JointState& state) {
  if (req.pb.joint_constraints_size() == 0) {
    return true;
  }
  // Nameless request states are positional in planning-group order; materialize
  // names so constraints match by joint name like MoveIt's RobotState.
  automsgs::msgs::sensor_msgs::JointState named_storage;
  const automsgs::msgs::sensor_msgs::JointState* named = &state;
  if (state.name_size() != state.position_size() || state.name_size() == 0) {
    named_storage = NamedStateForConstraints(req, state);
    if (named_storage.position_size() == 0) {
      return false;
    }
    named = &named_storage;
  }
  for (const auto& c : req.pb.joint_constraints()) {
    bool found = false;
    for (int i = 0; i < named->name_size(); ++i) {
      if (named->name(i) != c.joint_name() || i >= named->position_size()) {
        continue;
      }
      found = true;
      if (!SatisfiesJointConstraint(c, req.model.get(), named->position(i))) {
        return false;
      }
    }
    if (!found) {
      return false;
    }
  }
  return true;
}

/**
 * @brief Check a tip pose against a position constraint.
 * @param[in] c Position constraint.
 * @param[in] pose Tip pose to test.
 * @return true if Euclidean distance to target ≤ tolerance.
 */
inline bool SatisfiesPositionConstraint(const automsgs::msgs::moveit_msgs::PositionConstraint& c,
                                        const automsgs::msgs::geometry_msgs::Pose& pose) {
  if (!std::isfinite(c.tolerance()) || c.tolerance() < 0.0) {
    return false;
  }
  const double dx = pose.position().x() - c.target().pose().position().x();
  const double dy = pose.position().y() - c.target().pose().position().y();
  const double dz = pose.position().z() - c.target().pose().position().z();
  const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
  return std::isfinite(dist) &&
         dist <= c.tolerance() + kCartesianToleranceEpsilon;
}

/**
 * @brief Check a tip pose against an orientation constraint.
 * @param[in] c Orientation constraint (tolerance in radians).
 * @param[in] pose Tip pose to test.
 * @return true if quaternion angle to target ≤ tolerance.
 */
inline bool SatisfiesOrientationConstraint(
    const automsgs::msgs::moveit_msgs::OrientationConstraint& c, const automsgs::msgs::geometry_msgs::Pose& pose) {
  if (!std::isfinite(c.tolerance()) || c.tolerance() < 0.0) {
    return false;
  }
  const auto& q = pose.orientation();
  const auto& t = c.target().pose().orientation();
  Eigen::Quaterniond actual(q.w(), q.x(), q.y(), q.z());
  Eigen::Quaterniond target(t.w(), t.x(), t.y(), t.z());
  const double actual_norm = actual.norm();
  const double target_norm = target.norm();
  if (!std::isfinite(actual_norm) || !std::isfinite(target_norm) ||
      actual_norm <= 1e-12 || target_norm <= 1e-12) {
    return false;
  }
  actual.normalize();
  target.normalize();
  return actual.angularDistance(target) <=
         c.tolerance() + kCartesianToleranceEpsilon;
}

/**
 * @brief Whether FK tip of @p state satisfies all Cartesian path constraints.
 */
inline bool SatisfiesCartesianConstraints(const planner::MotionPlanRequest& req,
                                          const automsgs::msgs::sensor_msgs::JointState& state) {
  if ((req.pb.position_constraints_size() == 0) && (req.pb.orientation_constraints_size() == 0)) {
    return true;
  }
  if (!req.kinematics) {
    return false;
  }
  automsgs::msgs::geometry_msgs::Pose tip;
  if (!req.kinematics->GetPositionFK(state, &tip)) {
    return false;
  }
  for (const auto& c : req.pb.position_constraints()) {
    if (!SatisfiesPositionConstraint(c, tip)) {
      return false;
    }
  }
  for (const auto& c : req.pb.orientation_constraints()) {
    if (!SatisfiesOrientationConstraint(c, tip)) {
      return false;
    }
  }
  return true;
}

/**
 * @brief Check joint constraints and sample Cartesian constraints along edges.
 * @param[in] req Request carrying joint / position / orientation constraints.
 * @param[in] traj Trajectory to validate.
 * @return true if all waypoints are valid.
 */
inline bool SatisfiesPathConstraints(
    const planner::MotionPlanRequest& req,
    const automsgs::msgs::trajectory_msgs::JointTrajectory& traj) {
  // FixStartStateBounds / FixStartStateCollision record the start states they
  // replaced as leading prefix waypoints. They are intentionally not checked
  // against path constraints.
  automsgs::msgs::trajectory_msgs::JointTrajectory trimmed;
  const automsgs::msgs::trajectory_msgs::JointTrajectory* path = &traj;
  if (IsStartStatePrefixPoint(req, traj)) {
    trimmed = WithoutStartStatePrefix(req, traj);
    path = &trimmed;
  }
  const bool cartesian = req.pb.position_constraints_size() ||
                         req.pb.orientation_constraints_size();
  if (path->points_size() == 0) return false;
  const int n = path->points(0).positions_size();
  if (n == 0 || (path->joint_names_size() && path->joint_names_size() != n))
    return false;
  for (const auto& point : path->points()) {
    if (point.positions_size() != n ||
        !std::all_of(point.positions().begin(), point.positions().end(),
                     [](double q) { return std::isfinite(q); }))
      return false;
  }
  if (!cartesian && !req.pb.joint_constraints_size()) return true;
  for (int i = 0; i < path->points_size(); ++i) {
    auto state = MakeJointStateFromPoint(*path, i);
    if (!SatisfiesJointConstraints(req, state) ||
        !SatisfiesCartesianConstraints(req, state))
      return false;
    // Joint constraint intervals are convex. FK can leave a Cartesian
    // tolerance region between two valid endpoints.
    if (!cartesian || i + 1 == path->points_size()) continue;
    const int steps = JointEdgeSegments(path->points(i).positions(),
                                        path->points(i + 1).positions(), 4);
    if (!steps) return false;
    for (int k = 1; k < steps; ++k) {
      const double t = static_cast<double>(k) / steps;
      for (int j = 0; j < n; ++j) {
        state.set_position(j, (1 - t) * path->points(i).positions(j) +
                                  t * path->points(i + 1).positions(j));
      }
      if (!SatisfiesCartesianConstraints(req, state)) return false;
    }
  }
  return true;
}

/**
 * @brief Clamp @p state into joint constraint bands ∩ model limits.
 *
 * Mirrors MoveIt JointConstraint::configure / projection for a start state:
 * only constrained joints are touched (FixStartStateBounds owns model limits
 * for unconstrained joints). Continuous joints shift each constraint center to
 * the equivalent angle nearest the current value before intersecting bands.
 * Bounded joints intersect the constraint bands with the model limits,
 * snapping a band that lies completely outside the limits onto the nearest
 * limit with epsilon tolerance.
 *
 * @return true if every constrained DOF could be clamped into a non-empty
 * band and the resulting state satisfies all joint constraints.
 */
inline bool ClampToJointConstraints(const planner::MotionPlanRequest& req,
                                    automsgs::msgs::sensor_msgs::JointState* state) {
  if (!state || state->position_size() == 0) {
    return false;
  }
  // Nameless states are positional in planning-group order; resolve names so
  // joint constraints can be matched by joint name.
  const auto names = ResolveStateJointNames(req, *state);
  if (names.empty()) {
    return false;
  }
  const double eps = std::numeric_limits<double>::epsilon();
  for (int i = 0; i < state->position_size(); ++i) {
    const std::string& name = names[static_cast<std::size_t>(i)];
    if (name.empty()) {
      continue;
    }
    const bool continuous = model::IsContinuousJoint(req.model.get(), name);
    const double current = state->position(i);
    if (!std::isfinite(current)) {
      return false;
    }
    bool constrained = false;
    double lo = -std::numeric_limits<double>::infinity();
    double hi = std::numeric_limits<double>::infinity();
    if (!continuous && req.model) {
      if (const auto* lim = req.model->GetJointLimits(name)) {
        if (lim->has_position_limits()) {
          lo = lim->min_position();
          hi = lim->max_position();
        }
      }
    }
    for (const auto& c : req.pb.joint_constraints()) {
      if (c.joint_name() != name) {
        continue;
      }
      if (!std::isfinite(c.position()) ||
          !std::isfinite(c.tolerance_above()) ||
          !std::isfinite(c.tolerance_below()) ||
          c.tolerance_above() < 0.0 || c.tolerance_below() < 0.0) {
        return false;
      }
      double center = c.position();
      double tol_above = c.tolerance_above();
      double tol_below = c.tolerance_below();
      if (continuous) {
        // Shift to the equivalent angle nearest @p current so the band is
        // intersected in the same 2*pi branch as the current position.
        center = model::NearestAngle(current, NormalizeAngle(center));
      } else if (std::isfinite(lo) && std::isfinite(hi)) {
        if (lo > center + tol_above) {
          center = lo;
          tol_above = eps;
        } else if (hi < center - tol_below) {
          center = hi;
          tol_below = eps;
        }
      }
      lo = std::max(lo, center - tol_below);
      hi = std::min(hi, center + tol_above);
      constrained = true;
    }
    if (!constrained) {
      continue;
    }
    if (!(lo <= hi)) {
      return false;
    }
    state->set_position(i, std::clamp(current, lo, hi));
  }
  return SatisfiesJointConstraints(req, *state);
}

/**
 * @brief Project @p state onto Cartesian path constraints via IK (MoveIt lite).
 *
 * Blends the FK tip toward position/orientation targets when outside tolerance,
 * then solves IK from @p state as seed. Returns false if kinematics missing or
 * IK fails; leaves @p state unchanged on failure.
 */
inline bool ProjectOntoCartesianConstraints(
    const planner::MotionPlanRequest& req, automsgs::msgs::sensor_msgs::JointState* state) {
  if (!state || !req.kinematics) {
    return false;
  }
  if ((req.pb.position_constraints_size() == 0) && (req.pb.orientation_constraints_size() == 0)) {
    return true;
  }
  automsgs::msgs::geometry_msgs::Pose tip;
  if (!req.kinematics->GetPositionFK(*state, &tip)) {
    return false;
  }
  automsgs::msgs::geometry_msgs::Pose target = tip;
  bool need_ik = false;

  for (const auto& c : req.pb.position_constraints()) {
    if (!std::isfinite(c.tolerance()) || c.tolerance() < 0.0) {
      return false;
    }
    if (SatisfiesPositionConstraint(c, tip)) {
      continue;
    }
    const double dx = tip.position().x() - c.target().pose().position().x();
    const double dy = tip.position().y() - c.target().pose().position().y();
    const double dz = tip.position().z() - c.target().pose().position().z();
    const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (!std::isfinite(dist)) {
      return false;
    }
    need_ik = true;
    // Pull onto the constraint ball, leaving headroom inside the tolerance.
    const double radius = c.tolerance() * kCartesianProjectionHeadroom;
    const double scale = dist > 1e-12 ? radius / dist : 0.0;
    target.mutable_position()->set_x(c.target().pose().position().x() + dx * scale);
    target.mutable_position()->set_y(c.target().pose().position().y() + dy * scale);
    target.mutable_position()->set_z(c.target().pose().position().z() + dz * scale);
  }

  for (const auto& c : req.pb.orientation_constraints()) {
    if (!std::isfinite(c.tolerance()) || c.tolerance() < 0.0) {
      return false;
    }
    if (SatisfiesOrientationConstraint(c, tip)) {
      continue;
    }
    const auto& q = tip.orientation();
    const auto& t = c.target().pose().orientation();
    Eigen::Quaterniond actual(q.w(), q.x(), q.y(), q.z());
    Eigen::Quaterniond target_q(t.w(), t.x(), t.y(), t.z());
    const double actual_norm = actual.norm();
    const double target_norm = target_q.norm();
    if (!std::isfinite(actual_norm) || !std::isfinite(target_norm) ||
        actual_norm <= 1e-12 || target_norm <= 1e-12) {
      return false;
    }
    actual.normalize();
    target_q.normalize();
    const double angle = actual.angularDistance(target_q);
    if (!std::isfinite(angle)) {
      return false;
    }
    need_ik = true;
    // Slerp toward the target orientation, leaving headroom inside the
    // tolerance so IK/FK round-off cannot push the result back out.
    const double remaining = c.tolerance() * kCartesianProjectionHeadroom;
    const double frac =
        angle > 1e-12 ? std::clamp(1.0 - remaining / angle, 0.0, 1.0) : 1.0;
    const Eigen::Quaterniond projected =
        actual.slerp(frac, target_q).normalized();
    target.mutable_orientation()->set_w(projected.w());
    target.mutable_orientation()->set_x(projected.x());
    target.mutable_orientation()->set_y(projected.y());
    target.mutable_orientation()->set_z(projected.z());
  }

  if (!need_ik) {
    return true;
  }

  common::InverseKinematicsOptions opts;
  opts.set_timeout(0.05);
  opts.set_max_attempts(8);
  opts.set_position_only((req.pb.orientation_constraints_size() == 0));
  return req.kinematics->SearchPositionIK(
             target, *state, opts, state,
             [&](const auto* candidate) {
               return kinematics::CheckIKState(req, *candidate);
             }) == ErrorCode::SUCCESS;
}

/**
 * @brief Joint-space sample within joint constraints ∩ model limits (MoveIt
 * JointConstraintSampler lite).
 *
 * Unconstrained DOFs are drawn uniformly in model limits (or ±π fallback).
 * When @p near_seed is set, samples are biased toward the current @p state
 * (MoveIt near-seed sampling lite).
 */
inline bool SampleJointConstrainedState(const planner::MotionPlanRequest& req,
                                        automsgs::msgs::sensor_msgs::JointState* state,
                                        std::mt19937* rng,
                                        bool near_seed = false) {
  if (!state || !rng || state->position_size() == 0) {
    return false;
  }
  const auto names = ResolveStateJointNames(req, *state);
  if (names.empty()) {
    return false;
  }
  for (int i = 0; i < state->position_size(); ++i) {
    double lo = -3.141592653589793;
    double hi = 3.141592653589793;
    const std::string& name = names[static_cast<std::size_t>(i)];
    const bool continuous = model::IsContinuousJoint(req.model.get(), name);
    const double seed = state->position(i);
    if (!continuous && req.model && !name.empty()) {
      if (const auto* lim = req.model->GetJointLimits(name)) {
        if (lim->has_position_limits()) {
          lo = lim->min_position();
          hi = lim->max_position();
        } else {
          lo = -1e3;
          hi = 1e3;
        }
      }
    }
    for (const auto& c : req.pb.joint_constraints()) {
      if (c.joint_name() != name) {
        continue;
      }
      double center = c.position();
      if (continuous) {
        center = model::NearestAngle(seed, NormalizeAngle(center));
      }
      lo = std::max(lo, center - c.tolerance_below());
      hi = std::min(hi, center + c.tolerance_above());
    }
    if (hi < lo) {
      return false;
    }
    if (near_seed) {
      const double center = seed;
      const double span = 0.25 * (hi - lo);
      const double nlo = std::max(lo, center - span);
      const double nhi = std::min(hi, center + span);
      if (nhi >= nlo) {
        lo = nlo;
        hi = nhi;
      }
    }
    std::uniform_real_distribution<double> dist(lo, hi);
    state->set_position(i, dist(*rng));
  }
  return SatisfiesJointConstraints(req, *state);
}

/**
 * @brief Sample a tip pose inside position/orientation constraint regions.
 */
inline bool SampleConstrainedTipPose(const planner::MotionPlanRequest& req,
                                     automsgs::msgs::geometry_msgs::Pose* pose, std::mt19937* rng) {
  if (!pose || !rng) {
    return false;
  }
  *pose = MakeIdentityPose();
  if (!(req.pb.position_constraints_size() == 0)) {
    const auto& c = req.pb.position_constraints(0);
    std::uniform_real_distribution<double> u(-1.0, 1.0);
    // Rejection sample in ball of radius tolerance.
    for (int k = 0; k < 32; ++k) {
      const double dx = u(*rng);
      const double dy = u(*rng);
      const double dz = u(*rng);
      const double n2 = dx * dx + dy * dy + dz * dz;
      if (n2 > 1.0 || n2 < 1e-12) {
        continue;
      }
      const double n = std::sqrt(n2);
      std::uniform_real_distribution<double> rdist(0.0, c.tolerance());
      const double r = rdist(*rng);
      pose->mutable_position()->set_x(c.target().pose().position().x() + r * dx / n);
      pose->mutable_position()->set_y(c.target().pose().position().y() + r * dy / n);
      pose->mutable_position()->set_z(c.target().pose().position().z() + r * dz / n);
      break;
    }
  }
  if (!(req.pb.orientation_constraints_size() == 0)) {
    const auto& c = req.pb.orientation_constraints(0);
    double qw = c.target().pose().orientation().w();
    double qx = c.target().pose().orientation().x();
    double qy = c.target().pose().orientation().y();
    double qz = c.target().pose().orientation().z();
    // Small random tilt within tolerance (axis-angle approx).
    std::uniform_real_distribution<double> ud(-1.0, 1.0);
    std::uniform_real_distribution<double> ad(0.0, c.tolerance());
    const double ax = ud(*rng);
    const double ay = ud(*rng);
    const double az = ud(*rng);
    const double an = std::sqrt(ax * ax + ay * ay + az * az);
    if (an > 1e-9) {
      const double ang = ad(*rng);
      const double s = std::sin(ang * 0.5);
      const double w = std::cos(ang * 0.5);
      const double x = s * ax / an;
      const double y = s * ay / an;
      const double z = s * az / an;
      // q = dq ⊗ target
      const double tw = c.target().pose().orientation().w();
      const double tx = c.target().pose().orientation().x();
      const double ty = c.target().pose().orientation().y();
      const double tz = c.target().pose().orientation().z();
      qw = w * tw - x * tx - y * ty - z * tz;
      qx = w * tx + x * tw + y * tz - z * ty;
      qy = w * ty - x * tz + y * tw + z * tx;
      qz = w * tz + x * ty - y * tx + z * tw;
    }
    pose->mutable_orientation()->set_w(qw);
    pose->mutable_orientation()->set_x(qx);
    pose->mutable_orientation()->set_y(qy);
    pose->mutable_orientation()->set_z(qz);
  } else if ((req.pb.position_constraints_size() == 0)) {
    return false;
  }
  return true;
}

/**
 * @brief IKConstraintSampler lite: sample tip in constraint region → IK.
 *
 * @param[in] seed Seed / template joint state (names + DOF).
 * @param[in] max_attempts Number of tip/IK attempts.
 */
inline bool SampleIkConstrainedState(const planner::MotionPlanRequest& req,
                                     const automsgs::msgs::sensor_msgs::JointState& seed,
                                     automsgs::msgs::sensor_msgs::JointState* state, std::mt19937* rng,
                                     int max_attempts = 16) {
  if (!state || !rng || !req.kinematics || seed.position_size() == 0) {
    return false;
  }
  if ((req.pb.position_constraints_size() == 0) && (req.pb.orientation_constraints_size() == 0)) {
    *state = seed;
    return SampleJointConstrainedState(req, state, rng);
  }
  common::InverseKinematicsOptions opts;
  opts.set_max_attempts(8);
  opts.set_timeout(0.05);
  opts.set_position_only((req.pb.orientation_constraints_size() == 0));
  for (int a = 0; a < max_attempts; ++a) {
    automsgs::msgs::geometry_msgs::Pose tip;
    if (!SampleConstrainedTipPose(req, &tip, rng)) {
      return false;
    }
    if (req.kinematics->SearchPositionIK(
            tip, seed, opts, state,
            [&](const auto* candidate) {
              return kinematics::CheckIKState(req, *candidate);
            }) == ErrorCode::SUCCESS) {
      return true;
    }
  }
  return false;
}

/**
 * @brief Pre-plan check: start / goal joint constraints (+ optional FK pose).
 * @param[in] req Planning request.
 * @param[out] error Optional human-readable failure reason.
 * @return ErrorCode::SUCCESS or a constraint-violation code.
 */
inline ErrorCode EvaluateRequestConstraints(
    const planner::MotionPlanRequest& req, std::string* error) {
  if (!SatisfiesJointConstraints(req, req.pb.start_state())) {
    if (error) {
      *error = "start state violates joint constraints";
    }
    return ErrorCode::START_STATE_VIOLATES_PATH_CONSTRAINTS;
  }
  if (req.pb.goal_state().position_size() > 0 &&
      !SatisfiesJointConstraints(req, req.pb.goal_state())) {
    if (error) {
      *error = "goal state violates joint constraints";
    }
    return ErrorCode::GOAL_VIOLATES_PATH_CONSTRAINTS;
  }
  if (!(req.pb.position_constraints_size() == 0) ||
      !(req.pb.orientation_constraints_size() == 0)) {
    if (!req.kinematics) {
      if (error) {
        *error = "Cartesian constraints require kinematics";
      }
      return ErrorCode::FAILURE;
    }
    if (!SatisfiesCartesianConstraints(req, req.pb.start_state())) {
      if (error) {
        *error = "start state violates Cartesian path constraints";
      }
      return ErrorCode::START_STATE_VIOLATES_PATH_CONSTRAINTS;
    }
    if (req.pb.goal_state().position_size() > 0 &&
        !SatisfiesCartesianConstraints(req, req.pb.goal_state())) {
      if (error) {
        *error = "goal state violates Cartesian path constraints";
      }
      return ErrorCode::GOAL_VIOLATES_PATH_CONSTRAINTS;
    }
  }
  return ErrorCode::SUCCESS;
}

}  // namespace constraints
}  // namespace automanip
