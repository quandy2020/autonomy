/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/pipeline/stacked_constraints_adapter.hpp"

#include <string>
#include <unordered_map>

#include "autolink/plugin_manager/plugin_manager.hpp"
#include "autonomy/common/logging.hpp"
#include <automsgs/msgs/moveit_msgs/constraints.pb.h>
#include <google/protobuf/repeated_ptr_field.h>

namespace automanip {
namespace planner {
namespace {

void WarnStacked(const std::string& kind, const std::string& link, int count) {
  if (count < 2) return;
  AWARN << "CheckForStackedConstraints: " << count << " " << kind
        << " constraints on link '" << link
        << "'; later constraints may be ignored by the sampler";
}

template <typename List>
void CountLinks(const List& list, const char* kind) {
  std::unordered_map<std::string, int> counts;
  for (const auto& item : list) {
    if (!item.link_name().empty()) ++counts[item.link_name()];
  }
  for (const auto& [link, count] : counts) WarnStacked(kind, link, count);
}

void Inspect(const google::protobuf::RepeatedPtrField<
                 automsgs::msgs::moveit_msgs::PositionConstraint>& pos,
             const google::protobuf::RepeatedPtrField<
                 automsgs::msgs::moveit_msgs::OrientationConstraint>& ori) {
  CountLinks(pos, "position");
  CountLinks(ori, "orientation");
}

}  // namespace

bool CheckForStackedConstraintsAdapter::Adapt(
    MotionPlanRequest* request,
    ::automanip::proto::MotionPlanResponse* /*response*/) const {
  if (!request) return true;
  Inspect(request->pb.position_constraints(),
          request->pb.orientation_constraints());
  for (const auto& goal : request->pb.goal_constraints()) {
    Inspect(goal.position_constraints(), goal.orientation_constraints());
  }
  return true;
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(CheckForStackedConstraintsAdapter,
                                        PlanningRequestAdapter);

}  // namespace planner
}  // namespace automanip
