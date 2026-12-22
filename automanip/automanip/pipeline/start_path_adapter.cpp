/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/pipeline/start_path_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "autolink/plugin_manager/plugin_manager.hpp"
#include "autonomy/common/logging.hpp"
#include "automanip/constraints/constraint_samplers.hpp"
#include "automanip/model/continuous_joint_path.hpp"
#include "automanip/pipeline/start_state_utils.hpp"

namespace automanip {
namespace planner {
namespace {

// Dense joint-space sampling resolution for the connecting edge, matching
// SimplePlanningScene::IsPathValidDense (0.005 m or rad per sample).
constexpr double kEdgeSampleResolution = 0.005;
constexpr int kMinEdgeSegments = 4;
constexpr int kMaxEdgeSegments = 100000;

// Whether @p state satisfies every joint and Cartesian path constraint.
bool SatisfiesStartStateConstraints(
    const MotionPlanRequest& request,
    const automsgs::msgs::sensor_msgs::JointState& state) {
  return constraints::SatisfiesJointConstraints(request, state) &&
         constraints::SatisfiesCartesianConstraints(request, state);
}

// Validate the straight joint-space edge from @p original to @p repaired.
//
// Projection can move a start state across a collision obstacle even when both
// endpoints are valid (for example, from one side of a table to the other).
// The pipeline intentionally skips prefix edges during downstream validation,
// so the adapter must prove that the connecting edge is collision free before
// recording the original state as a prefix. Continuous joints follow the
// shortest angular delta and are wrapped per sample; bounded joints use linear
// interpolation. Returns true when there is no scene to check.
bool IsStartStateTransitionValid(
    const MotionPlanRequest& request,
    const automsgs::msgs::sensor_msgs::JointState& original,
    const automsgs::msgs::sensor_msgs::JointState& repaired) {
  if (!request.scene) return true;
  const int dof = original.position_size();
  if (dof <= 0 || repaired.position_size() <= 0) return false;

  const auto from_names = constraints::ResolveStateJointNames(request, original);
  const auto to_names = constraints::ResolveStateJointNames(request, repaired);
  std::vector<double> from(static_cast<std::size_t>(dof));
  std::vector<double> to(static_cast<std::size_t>(dof));
  std::vector<bool> continuous(static_cast<std::size_t>(dof), false);

  if (!from_names.empty() && !to_names.empty()) {
    if (from_names.size() != static_cast<std::size_t>(dof) ||
        to_names.size() !=
            static_cast<std::size_t>(repaired.position_size())) {
      return false;
    }
    for (int i = 0; i < dof; ++i) {
      int match = -1;
      for (int j = 0; j < repaired.position_size(); ++j) {
        if (to_names[static_cast<std::size_t>(j)] ==
            from_names[static_cast<std::size_t>(i)]) {
          match = j;
          break;
        }
      }
      if (match < 0) return false;
      const auto index = static_cast<std::size_t>(i);
      from[index] = original.position(i);
      to[index] = repaired.position(match);
      continuous[index] = model::IsContinuousJoint(
          request.model.get(), from_names[index]);
    }
  } else {
    // Without resolvable joint names, both states must share positional order.
    if (repaired.position_size() != dof) return false;
    for (int i = 0; i < dof; ++i) {
      const auto index = static_cast<std::size_t>(i);
      from[index] = original.position(i);
      to[index] = repaired.position(i);
    }
  }

  const double two_pi = 2.0 * std::acos(-1.0);
  std::vector<double> delta(static_cast<std::size_t>(dof), 0.0);
  double travel = 0.0;
  for (int i = 0; i < dof; ++i) {
    const auto index = static_cast<std::size_t>(i);
    if (!std::isfinite(from[index]) || !std::isfinite(to[index])) return false;
    double d = to[index] - from[index];
    if (continuous[index]) d = std::remainder(d, two_pi);
    if (!std::isfinite(d)) return false;
    delta[index] = d;
    travel = std::max(travel, std::abs(d));
  }

  const double multiple = std::max(
      1.0, std::ceil(travel / (kEdgeSampleResolution * kMinEdgeSegments)));
  if (multiple > kMaxEdgeSegments / kMinEdgeSegments) return false;
  const int segments = kMinEdgeSegments * static_cast<int>(multiple);

  for (int s = 1; s < segments; ++s) {
    const double t = static_cast<double>(s) / static_cast<double>(segments);
    auto sample = original;
    sample.clear_velocity();
    sample.clear_effort();
    for (int i = 0; i < dof; ++i) {
      const auto index = static_cast<std::size_t>(i);
      double q = from[index] + t * delta[index];
      if (continuous[index]) q = std::remainder(q, two_pi);
      sample.set_position(i, q);
    }
    if (!request.scene->IsStateValid(sample)) return false;
  }
  return true;
}

}  // namespace

bool FixStartStatePathConstraintsAdapter::Adapt(
    MotionPlanRequest* request,
    ::automanip::proto::MotionPlanResponse* /*response*/) const {
  if (!request) {
    return true;
  }

  const bool has_joint = request->pb.joint_constraints_size() > 0;
  const bool has_cartesian = request->pb.position_constraints_size() > 0 ||
                             request->pb.orientation_constraints_size() > 0;
  if (!has_joint && !has_cartesian) {
    return true;
  }

  // MoveIt getStartState: scene current state overlaid with request start.
  const auto original = OverlayStartState(*request);
  if (original.position_size() == 0) {
    return true;
  }

  // MoveIt only repairs a start state that is otherwise valid (collision
  // free) but does not meet the path constraints. A colliding start state is
  // FixStartStateCollision's responsibility.
  if (request->scene && !request->scene->IsStateValid(original)) {
    return true;
  }

  // Path constraints are already satisfied: run the usual motion plan. The
  // request start state may omit joints that only the scene state provides
  // (or be empty); materialize the overlay so the pipeline's constraint
  // evaluation sees the same state this adapter just checked.
  if (SatisfiesStartStateConstraints(*request, original)) {
    if (!SatisfiesStartStateConstraints(*request, request->pb.start_state())) {
      const auto original_requested = request->pb.start_state();
      WriteBackStartState(original, original_requested, *request,
                          request->pb.mutable_start_state(),
                          /*include_missing=*/true);
    }
    return true;
  }

  // MoveIt plans a prefix to the constraint manifold; project the start state
  // onto the same manifold instead: joint constraints first, then Cartesian.
  auto repaired = original;
  if (has_joint &&
      !constraints::ClampToJointConstraints(*request, &repaired)) {
    AWARN << "FixStartStatePathConstraints: unable to project start state "
             "onto joint path constraints; running usual motion plan";
    return true;
  }
  if (has_cartesian &&
      !constraints::ProjectOntoCartesianConstraints(*request, &repaired)) {
    AWARN << "FixStartStatePathConstraints: unable to project start state "
             "onto Cartesian path constraints; running usual motion plan";
    return true;
  }
  // Projection must end on the full constraint manifold and stay collision
  // free; otherwise fall back to the original request like MoveIt does when
  // planning to the path constraints fails.
  if (!SatisfiesStartStateConstraints(*request, repaired) ||
      (request->scene && !request->scene->IsStateValid(repaired))) {
    AWARN << "FixStartStatePathConstraints: projected start state does not "
             "satisfy the path constraints; running usual motion plan";
    return true;
  }
  if (!IsStartStateTransitionValid(*request, original, repaired)) {
    AWARN << "FixStartStatePathConstraints: joint-space path from measured "
             "start state to projected state is in collision; running usual "
             "motion plan";
    return true;
  }

  // Record the measured start state as a prefix, matching FixStartStateBounds
  // and FixStartStateCollision, so execution begins at the measured state.
  auto prefix = original;
  prefix.clear_velocity();
  prefix.clear_effort();
  request->start_state_prefixes.push_back(std::move(prefix));

  const auto original_requested = request->pb.start_state();
  WriteBackStartState(repaired, original_requested, *request,
                      request->pb.mutable_start_state(),
                      /*include_missing=*/true);
  AINFO << "FixStartStatePathConstraints: projected start state onto path "
           "constraints";
  return true;
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(FixStartStatePathConstraintsAdapter,
                                        PlanningRequestAdapter);

bool CheckStartStatePathConstraintsAdapter::Adapt(
    MotionPlanRequest* request,
    ::automanip::proto::MotionPlanResponse* response) const {
  if (!request) return true;
  const auto start = OverlayStartState(*request);
  if (start.position_size() == 0) return true;
  if (SatisfiesStartStateConstraints(*request, start)) return true;
  return FailPre(response, ErrorCode::START_STATE_VIOLATES_PATH_CONSTRAINTS,
                 "Start state violates path constraints");
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(CheckStartStatePathConstraintsAdapter,
                                        PlanningRequestAdapter);

}  // namespace planner
}  // namespace automanip
