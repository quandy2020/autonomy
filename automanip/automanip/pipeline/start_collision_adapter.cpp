/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/pipeline/start_collision_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <string>
#include <vector>

#include "autolink/plugin_manager/plugin_manager.hpp"
#include "autonomy/common/logging.hpp"
#include "automanip/model/continuous_joint_path.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/motion/scene/planning_scene.hpp"
#include "automanip/pipeline/start_state_prefix.hpp"
#include "automanip/pipeline/start_state_utils.hpp"

namespace automanip {
namespace planner {
namespace {

// MoveIt FixStartStateCollision defaults.
constexpr double kDefaultJiggleFraction = 0.02;
constexpr int kDefaultSamplingAttempts = 100;

// One joint that may be perturbed around its original position.
struct JiggleJoint {
  int index = -1;  // Index in the full start state.
  double min = 0.0;
  double max = 0.0;
  bool continuous = false;
  double extent = 0.0;
};

// Collects movable joints that can be jiggled, with their jiggle bounds.
std::vector<JiggleJoint> CollectJiggleJoints(
    const MotionPlanRequest& request,
    const automsgs::msgs::sensor_msgs::JointState& start) {
  std::vector<JiggleJoint> joints;
  if (!request.model) return joints;
  std::vector<std::string> names;
  if (!request.pb.group().empty()) {
    names = request.model->GetJointNames(request.pb.group());
  }
  if (names.empty()) {
    for (const auto& joint : request.model->Joints()) {
      if (joint.type() != "fixed") names.push_back(joint.name());
    }
  }
  for (const auto& name : names) {
    int index = -1;
    for (int i = 0; i < start.name_size(); ++i) {
      if (start.name(i) == name) {
        index = i;
        break;
      }
    }
    if (index < 0 || index >= start.position_size()) continue;
    const model::JointModel* joint = nullptr;
    for (const auto& candidate : request.model->Joints()) {
      if (candidate.name() == name) {
        joint = &candidate;
        break;
      }
    }
    if (!joint) continue;
    JiggleJoint out;
    out.index = index;
    if (joint->type() == "continuous") {
      out.continuous = true;
      out.extent = 2.0 * std::acos(-1.0);
    } else {
      const auto* limits = ResolveJointLimits(request, *joint);
      if (!limits || !limits->has_position_limits()) continue;
      const double lo = limits->min_position();
      const double hi = limits->max_position();
      if (!std::isfinite(lo) || !std::isfinite(hi) || hi <= lo) continue;
      out.min = lo;
      out.max = hi;
      out.extent = hi - lo;
    }
    if (!std::isfinite(out.extent) || out.extent <= 0.0) continue;
    joints.push_back(out);
  }
  return joints;
}

}  // namespace

bool FixStartStateCollisionAdapter::Adapt(
    MotionPlanRequest* request,
    ::automanip::proto::MotionPlanResponse* /*response*/) const {
  if (!request) return true;
  if (!request->scene) return true;

  const auto original = OverlayStartState(*request);
  if (original.position_size() == 0) return true;
  if (request->scene->IsStateValid(original)) return true;

  const auto jiggle_joints = CollectJiggleJoints(*request, original);
  if (jiggle_joints.empty()) {
    AWARN << "FixStartStateCollision: start state is in collision but no "
             "jiggleable joints are available; passing through";
    return true;
  }
  double fraction = request->jiggle_fraction;
  if (!std::isfinite(fraction) || fraction <= 0.0)
    fraction = kDefaultJiggleFraction;
  const int attempts =
      std::max(1, request->max_sampling_attempts > 0
                      ? request->max_sampling_attempts
                      : kDefaultSamplingAttempts);

  auto repaired = original;
  std::mt19937 rng(0x5EEDu);
  // MoveIt scales each joint's jiggle range by that joint's own extent, so a
  // small joint is not perturbed by the full range of a much larger joint.
  std::uniform_real_distribution<double> unit_offset(-1.0, 1.0);
  const double pi = std::acos(-1.0);
  bool found = false;
  int used_attempts = 0;
  for (int attempt = 0; attempt < attempts && !found; ++attempt) {
    used_attempts = attempt + 1;
    for (const auto& joint : jiggle_joints) {
      const double center = original.position(joint.index);
      const double radius = joint.extent * fraction;
      double q = center + unit_offset(rng) * radius;
      if (joint.continuous) {
        // Continuous joints wrap into [-pi, pi] like MoveIt enforceBounds.
        q = std::remainder(q, 2.0 * pi);
      } else {
        q = std::clamp(q, joint.min, joint.max);
      }
      repaired.set_position(joint.index, q);
    }
    found = request->scene->IsStateValid(repaired);
  }
  if (!found) {
    AWARN << "FixStartStateCollision: could not repair colliding start state "
             "after "
          << attempts << " attempt(s); passing through";
    return true;
  }

  auto prefix = original;
  prefix.clear_velocity();
  prefix.clear_effort();
  request->start_state_prefixes.push_back(std::move(prefix));
  const auto original_requested = request->pb.start_state();
  WriteBackStartState(repaired, original_requested, *request,
                      request->pb.mutable_start_state());
  AINFO << "FixStartStateCollision: repaired colliding start state after "
        << used_attempts << " attempt(s)";
  return true;
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(FixStartStateCollisionAdapter,
                                        PlanningRequestAdapter);

bool CheckStartStateCollisionAdapter::Adapt(
    MotionPlanRequest* request,
    ::automanip::proto::MotionPlanResponse* response) const {
  if (!request || !request->scene) return true;
  const auto start = OverlayStartState(*request);
  if (start.position_size() == 0) return true;
  if (request->scene->IsStateValid(start)) return true;
  return FailPre(response, ErrorCode::START_STATE_IN_COLLISION,
                 "Start state is in collision");
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(CheckStartStateCollisionAdapter,
                                        PlanningRequestAdapter);

}  // namespace planner
}  // namespace automanip
