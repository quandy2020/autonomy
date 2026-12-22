/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/pipeline/start_bounds_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "autolink/plugin_manager/plugin_manager.hpp"
#include "autonomy/common/logging.hpp"
#include "automanip/model/robot_model.hpp"
#include "automanip/pipeline/start_state_utils.hpp"

namespace automanip {
namespace planner {
namespace {

// Finds the joint model with @p name, or null when the model has none.
const model::JointModel* FindJoint(const model::RobotModel& model,
                                   const std::string& name) {
  for (const auto& joint : model.Joints()) {
    if (joint.name() == name) return &joint;
  }
  return nullptr;
}

// Index of @p name in @p state, or -1 when absent.
int FindJointIndex(const automsgs::msgs::sensor_msgs::JointState& state,
                   const std::string& name) {
  for (int i = 0; i < state.name_size(); ++i) {
    if (state.name(i) == name) return i;
  }
  return -1;
}

}  // namespace

bool FixStartStateBoundsAdapter::Adapt(
    MotionPlanRequest* request,
    ::automanip::proto::MotionPlanResponse* /*response*/) const {
  if (!request || !request->model) return true;

  // MoveIt getStartState: scene current state overlaid with request start.
  const auto original = OverlayStartState(*request);
  if (original.position_size() == 0) return true;

  // MoveIt jmodels: planning group joints, or all non-fixed joints.
  std::vector<std::string> names;
  if (!request->pb.group().empty()) {
    names = request->model->GetJointNames(request->pb.group());
  }
  if (names.empty()) {
    for (const auto& joint : request->model->Joints()) {
      if (joint.type() != "fixed") names.push_back(joint.name());
    }
  }

  auto start = original;
  bool changed = false;

  // Pass 1 (MoveIt): wrap continuous joints into [-pi, pi]. Continuous joints
  // have no position bounds, so wrapping never records a prefix.
  for (const auto& name : names) {
    const auto* joint = FindJoint(*request->model, name);
    if (!joint || joint->type() != "continuous") continue;
    const int index = FindJointIndex(start, name);
    if (index < 0 || index >= start.position_size()) continue;
    const double initial = start.position(index);
    if (!std::isfinite(initial)) continue;
    const double after = WrapToPi(initial);
    if (std::abs(initial - after) > std::numeric_limits<double>::epsilon()) {
      start.set_position(index, after);
      changed = true;
    }
  }

  // Pass 2 (MoveIt): clamp bounded joints that are just outside their limits.
  // The prefix is captured once, before the first clamp, so it holds the
  // post-wrap pre-clamp state. Joints outside by more than the tolerance are
  // left untouched so planning fails on the invalid start state.
  double bounds_dist = request->start_state_max_bounds_error;
  if (!std::isfinite(bounds_dist) || bounds_dist < 0.0) bounds_dist = 0.0;
  std::optional<automsgs::msgs::sensor_msgs::JointState> prefix_state;
  for (const auto& name : names) {
    const auto* joint = FindJoint(*request->model, name);
    if (!joint || joint->type() == "fixed" || joint->type() == "continuous")
      continue;
    const auto* limits = ResolveJointLimits(*request, *joint);
    if (!limits || !limits->has_position_limits()) continue;
    const double lo = limits->min_position();
    const double hi = limits->max_position();
    if (!std::isfinite(lo) || !std::isfinite(hi) || hi <= lo) continue;
    const int index = FindJointIndex(start, name);
    if (index < 0 || index >= start.position_size()) continue;
    const double q = start.position(index);
    if (!std::isfinite(q)) continue;
    if (q >= lo && q <= hi) continue;
    if (q >= lo - bounds_dist && q <= hi + bounds_dist) {
      if (!prefix_state) prefix_state = start;
      start.set_position(index, std::clamp(q, lo, hi));
      changed = true;
      AINFO << "FixStartStateBounds: start state is just outside bounds "
               "(joint '"
            << name << "'); clamping into range";
    } else {
      AWARN << "FixStartStateBounds: joint '" << name
            << "' from the starting state is outside bounds by a significant "
               "margin: "
            << q << " should be in [" << lo << ", " << hi
            << "] but the error exceeds start_state_max_bounds_error ("
            << bounds_dist << ")";
    }
  }

  if (!changed) return true;

  // Write the modified state back into the request (preserving the caller's
  // joint set and order) and remember the pre-clamp state as a prefix.
  const auto original_requested = request->pb.start_state();
  WriteBackStartState(start, original_requested, *request,
                      request->pb.mutable_start_state());
  if (prefix_state) {
    prefix_state->clear_velocity();
    prefix_state->clear_effort();
    request->start_state_prefixes.push_back(std::move(*prefix_state));
  }
  return true;
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(FixStartStateBoundsAdapter,
                                        PlanningRequestAdapter);

bool CheckStartStateBoundsAdapter::Adapt(
    MotionPlanRequest* request,
    ::automanip::proto::MotionPlanResponse* response) const {
  if (!request || !request->model) return true;
  const auto start = OverlayStartState(*request);
  if (start.position_size() == 0) return true;
  std::vector<std::string> names;
  if (!request->pb.group().empty()) {
    names = request->model->GetJointNames(request->pb.group());
  }
  if (names.empty()) {
    for (const auto& joint : request->model->Joints()) {
      if (joint.type() != "fixed") names.push_back(joint.name());
    }
  }
  for (const auto& name : names) {
    const auto* joint = FindJoint(*request->model, name);
    const int index = FindJointIndex(start, name);
    if (!joint || index < 0 || index >= start.position_size()) continue;
    const double q = start.position(index);
    if (!std::isfinite(q)) {
      return FailPre(response, ErrorCode::INVALID_ROBOT_STATE,
                     "Start state has a non-finite joint");
    }
    if (joint->type() == "continuous") {
      if (std::abs(q - WrapToPi(q)) > std::numeric_limits<double>::epsilon()) {
        return FailPre(response, ErrorCode::INVALID_ROBOT_STATE,
                       "Start state continuous joint is outside [-pi, pi]");
      }
      continue;
    }
    const auto* limits = ResolveJointLimits(*request, *joint);
    if (!limits || !limits->has_position_limits()) continue;
    const double lo = limits->min_position();
    const double hi = limits->max_position();
    if (!std::isfinite(lo) || !std::isfinite(hi) || hi <= lo) continue;
    if (q < lo || q > hi) {
      return FailPre(response, ErrorCode::INVALID_ROBOT_STATE,
                     "Start state is outside joint bounds");
    }
  }
  return true;
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(CheckStartStateBoundsAdapter,
                                        PlanningRequestAdapter);

}  // namespace planner
}  // namespace automanip
