/*
 * Copyright 2026 The Openbot Authors
 */

/**
 * @file start_state_utils.hpp
 * @brief Shared start-state helpers for pre-plan request adapters.
 *
 * Mirrors MoveIt's getStartState / robotStateToRobotStateMsg conventions: the
 * effective start state is the scene's current state overlaid with the request
 * start state, and repairs are written back preserving the caller's joint set
 * and order.
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "automanip/model/error_codes.hpp"
#include "automanip/model/robot_model.hpp"
#include "automanip/motion/scene/planning_scene.hpp"
#include "automanip/pipeline/motion_plan_request.hpp"

namespace automanip {
namespace planner {

/**
 * @brief Build the full start state: request start_state overlaid on the
 * scene's current state (MoveIt getStartState: scene state + request
 * overrides).
 */
inline automsgs::msgs::sensor_msgs::JointState OverlayStartState(
    const MotionPlanRequest& request) {
  automsgs::msgs::sensor_msgs::JointState start;
  if (request.scene) start = request.scene->GetCurrentState();
  const auto& requested = request.pb.start_state();
  if (requested.position_size() == 0) return start;
  if (start.position_size() == 0) return requested;
  // Named request joints override the scene state by name.
  if (requested.name_size() == requested.position_size()) {
    for (int i = 0; i < requested.name_size(); ++i) {
      const double q = requested.position(i);
      if (!std::isfinite(q)) continue;
      bool replaced = false;
      for (int j = 0; j < start.name_size(); ++j) {
        if (start.name(j) == requested.name(i)) {
          start.set_position(j, q);
          replaced = true;
          break;
        }
      }
      if (!replaced) {
        start.add_name(requested.name(i));
        start.add_position(q);
      }
    }
    return start;
  }
  // Nameless request state: map through the planning group when possible.
  if (request.model && !request.pb.group().empty()) {
    const auto group_joints = request.model->GetJointNames(request.pb.group());
    if (group_joints.size() ==
        static_cast<std::size_t>(requested.position_size())) {
      for (std::size_t i = 0; i < group_joints.size(); ++i) {
        const double q = requested.position(static_cast<int>(i));
        if (!std::isfinite(q)) continue;
        bool replaced = false;
        for (int j = 0; j < start.name_size(); ++j) {
          if (start.name(j) == group_joints[i]) {
            start.set_position(j, q);
            replaced = true;
            break;
          }
        }
        if (!replaced) {
          start.add_name(group_joints[i]);
          start.add_position(q);
        }
      }
      return start;
    }
  }
  // Positional fallback for matching-size nameless states.
  if (!start.name_size() && start.position_size() == requested.position_size()) {
    for (int i = 0; i < requested.position_size(); ++i) {
      if (std::isfinite(requested.position(i)))
        start.set_position(i, requested.position(i));
    }
  }
  return start;
}

/**
 * @brief Write @p repaired positions back into the request start state while
 * preserving the caller's joint set and order.
 *
 * @param[in] repaired Full repaired state (named).
 * @param[in] original Request start state before repair.
 * @param[in] request Request used to resolve nameless group positions.
 * @param[out] out Request start state to update.
 * @param[in] include_missing When true, also write repaired joints that the
 * caller did not list (for example a constrained joint supplied only by the
 * scene state), so a repair is not lost when the request is evaluated.
 */
inline void WriteBackStartState(
    const automsgs::msgs::sensor_msgs::JointState& repaired,
    const automsgs::msgs::sensor_msgs::JointState& original,
    const MotionPlanRequest& request,
    automsgs::msgs::sensor_msgs::JointState* out,
    bool include_missing = false) {
  if (!out) return;
  if (original.name_size() && original.name_size() == original.position_size()) {
    for (int i = 0; i < original.name_size(); ++i) {
      for (int j = 0; j < repaired.name_size(); ++j) {
        if (repaired.name(j) == original.name(i)) {
          out->set_position(i, repaired.position(j));
          break;
        }
      }
    }
    if (include_missing) {
      for (int j = 0; j < repaired.name_size(); ++j) {
        bool present = false;
        for (int i = 0; i < original.name_size(); ++i) {
          if (original.name(i) == repaired.name(j)) {
            present = true;
            break;
          }
        }
        if (present) continue;
        out->add_name(repaired.name(j));
        out->add_position(repaired.position(j));
      }
    }
  } else if (original.position_size()) {
    // Nameless start: map through the planning group when possible.
    const auto group_joints =
        request.model && !request.pb.group().empty()
            ? request.model->GetJointNames(request.pb.group())
            : std::vector<std::string>{};
    if (repaired.name_size() == 0 &&
        repaired.position_size() == original.position_size()) {
      // Repaired state stayed nameless (joint-constraint projection only):
      // both states share the same positional order.
      for (int i = 0; i < original.position_size(); ++i) {
        out->set_position(i, repaired.position(i));
      }
    } else if (group_joints.size() ==
        static_cast<std::size_t>(original.position_size())) {
      for (std::size_t i = 0; i < group_joints.size(); ++i) {
        for (int j = 0; j < repaired.name_size(); ++j) {
          if (repaired.name(j) == group_joints[i]) {
            out->set_position(static_cast<int>(i), repaired.position(j));
            break;
          }
        }
      }
      if (include_missing) {
        // A nameless request cannot carry joints outside the group; promote
        // it to named positions so repaired joints survive.
        bool has_missing = false;
        for (int j = 0; j < repaired.name_size(); ++j) {
          if (std::find(group_joints.begin(), group_joints.end(),
                        repaired.name(j)) == group_joints.end()) {
            has_missing = true;
            break;
          }
        }
        if (has_missing) {
          automsgs::msgs::sensor_msgs::JointState named;
          for (std::size_t i = 0; i < group_joints.size(); ++i) {
            named.add_name(group_joints[i]);
            named.add_position(out->position(static_cast<int>(i)));
          }
          for (int j = 0; j < repaired.name_size(); ++j) {
            if (std::find(group_joints.begin(), group_joints.end(),
                          repaired.name(j)) == group_joints.end()) {
              named.add_name(repaired.name(j));
              named.add_position(repaired.position(j));
            }
          }
          *out = named;
          out->clear_velocity();
          out->clear_effort();
          return;
        }
      }
    } else if (original.position_size() == repaired.position_size()) {
      for (int i = 0; i < original.position_size(); ++i)
        out->set_position(i, repaired.position(i));
    }
  } else {
    // Empty request start: write the full repaired state.
    *out = repaired;
  }
  out->clear_velocity();
  out->clear_effort();
}

/**
 * @brief Resolve position limits for @p joint.
 *
 * Prefers the model's joint limit table and falls back to the joint model's
 * embedded limits.
 * @return Pointer to limits, or null when the joint has none.
 */
inline const model::JointLimits* ResolveJointLimits(
    const MotionPlanRequest& request, const model::JointModel& joint) {
  const auto* limits =
      request.model ? request.model->GetJointLimits(joint.name()) : nullptr;
  if ((!limits || !limits->has_position_limits()) && joint.has_limits() &&
      joint.limits().has_position_limits()) {
    limits = &joint.limits();
  }
  return limits;
}

/**
 * @brief Normalize @p angle into [-pi, pi], matching ROS angles and MoveIt
 * RevoluteJointModel::enforceBounds for continuous joints.
 *
 * Uses the same fmod formulation as angles::normalize_angle so the boundary
 * behavior at odd multiples of pi matches MoveIt exactly.
 */
inline double WrapToPi(double angle) {
  const double pi = std::acos(-1.0);
  const double result = std::fmod(angle + pi, 2.0 * pi);
  if (result <= 0.0) return result + pi;
  return result - pi;
}

/** @brief Abort a pre-plan adapter without mutating the request. */
inline bool FailPre(::automanip::proto::MotionPlanResponse* response,
                    ErrorCode code, const char* message) {
  if (response) {
    response->set_success(false);
    response->set_error_code(code);
    response->set_error(message);
  }
  return false;
}

}  // namespace planner
}  // namespace automanip
