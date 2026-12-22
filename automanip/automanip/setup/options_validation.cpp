/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/setup/options_validation.hpp"

#include <algorithm>
#include <filesystem>

#include "automanip/constants.hpp"

namespace automanip {
namespace setup {
namespace {

bool HasLink(const model::SimpleRobotModel& model, const std::string& link) {
  if (link.empty()) return true;
  const auto& names = model.GetLinkForwardKinematicsTree().LinkNames();
  return std::find(names.begin(), names.end(), link) != names.end();
}

}  // namespace

std::string ValidateManipulationOptions(const ManipulationOptions& options,
                                        const model::SimpleRobotModel* model) {
  if (options.robot_description().empty()) {
    return "robot_description is empty (path to URDF)";
  }
  if (!model && !std::filesystem::exists(options.robot_description())) {
    return "robot_description file not found: " + options.robot_description();
  }
  const std::string group = options.planning_group().empty()
                                ? "arm"
                                : options.planning_group();
  if (model) {
    if (!model->HasGroup(group) && model->GetJointNames(group).empty() &&
        model->AllJoints().empty() && options.default_joints().empty()) {
      return "planning_group '" + group +
             "' is missing from SRDF and default_joints is empty";
    }
    const auto& links = model->GetLinkForwardKinematicsTree().LinkNames();
    if (!links.empty() && !options.base_frame().empty() &&
        !HasLink(*model, options.base_frame())) {
      return "base_frame '" + options.base_frame() + "' is not in the URDF";
    }
    if (!links.empty() && !options.tip_frame().empty() &&
        !HasLink(*model, options.tip_frame())) {
      return "tip_frame '" + options.tip_frame() + "' is not in the URDF";
    }
  }
  if (options.use_joint_trajectory_controller()) {
    if (options.controller_id().empty()) {
      return "hardware mode requires controller_id";
    }
    if (options.trajectory_topic().empty()) {
      return "hardware mode requires trajectory_topic";
    }
    if (options.joint_states_topic().empty()) {
      return "hardware mode requires joint_states_topic";
    }
  }
  if (options.enable_servo() && options.use_joint_trajectory_controller() &&
      options.joint_states_topic().empty()) {
    return "servo requires joint_states_topic";
  }
  if (options.protocol_version() != 0 &&
      options.protocol_version() != kProtocolVersion) {
    return "unsupported protocol_version " +
           std::to_string(options.protocol_version()) + " (expected " +
           std::to_string(kProtocolVersion) + ")";
  }
  return {};
}

std::vector<std::string> DescribeRobotSetup(
    const ManipulationOptions& options, const model::SimpleRobotModel& model) {
  std::vector<std::string> lines;
  const auto conf = ValidateManipulationOptions(options, &model);
  lines.push_back(conf.empty() ? "conf: ok" : "conf: FAIL " + conf);
  const std::string group = options.planning_group().empty()
                                ? "arm"
                                : options.planning_group();
  const auto joints = model.GetJointNames(group);
  std::string joint_line = "group " + group + " joints=";
  for (std::size_t i = 0; i < joints.size(); ++i) {
    if (i) joint_line += ",";
    joint_line += joints[i];
  }
  if (joints.empty()) joint_line += "(none)";
  lines.push_back(joint_line);
  lines.push_back(std::string("base=") + options.base_frame() +
                  " tip=" + options.tip_frame());
  std::string named = "named_states=";
  int count = 0;
  for (const auto& state : model.GroupStates()) {
    if (state.group != group) continue;
    if (count) named += ",";
    named += state.name;
    ++count;
  }
  if (!count) named += "(none)";
  lines.push_back(named);
  if (options.enable_loopback()) {
    lines.push_back("loopback: on (fake hardware; set false on a real arm)");
  }
  return lines;
}

}  // namespace setup
}  // namespace automanip
