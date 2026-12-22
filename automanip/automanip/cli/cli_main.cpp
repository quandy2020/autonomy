/*
 * Copyright 2026 The Openbot Authors
 *
 * Out-of-process client: status, named poses, scene, stop, checklist.
 */

#include <chrono>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>

#include <CLI/CLI.hpp>
#include <glog/logging.h>

#include "autolink/action/client.hpp"
#include "autolink/autolink.hpp"
#include "autonomy/common/cli_options.hpp"
#include "autonomy/common/logging.hpp"
#include "automanip/constants.hpp"
#include "automanip/model/simple_robot_model.hpp"
#include "automanip/motion/scene/collision_object_helpers.hpp"
#include "automanip/proto/manipulation_options.pb.h"
#include "automanip/setup/options_validation.hpp"

#include <automsgs/task/manipulation.pb.h>

namespace {

using ActionT = ::autonomy::task::proto::ManipulationAction;
using ClientT = autolink::action::Client<ActionT>;

void PrintStatus(const ActionT::Result& result) {
  std::cout << "ready=" << (result.ready() ? "true" : "false")
            << " executing=" << (result.executing() ? "true" : "false")
            << " loopback=" << (result.loopback() ? "true" : "false")
            << " motion_stopped="
            << (result.motion_stopped() ? "true" : "false") << "\n";
  std::cout << "group=" << result.group() << " planner=" << result.planner_id()
            << "\n";
  std::cout << "joints";
  const int n = std::min(result.joints().name_size(), result.joints().position_size());
  if (n == 0) std::cout << " (none)";
  for (int i = 0; i < n; ++i) {
    std::cout << " " << result.joints().name(i) << "=" << std::fixed
              << std::setprecision(3) << result.joints().position(i);
  }
  std::cout << "\nnamed";
  if (result.named_states_size() == 0) std::cout << " (none)";
  for (const auto& name : result.named_states()) std::cout << " " << name;
  std::cout << "\nobjects";
  if (result.object_ids_size() == 0) std::cout << " (none)";
  for (const auto& id : result.object_ids()) std::cout << " " << id;
  std::cout << "\n";
  if (!result.detail().empty()) std::cout << "detail " << result.detail() << "\n";
}

int Send(const ActionT::Goal& goal, double timeout_s) {
  auto node = autolink::CreateNode("automanip_cli");
  if (!node) {
    AERROR << "CreateNode failed";
    return EXIT_FAILURE;
  }
  ClientT client(node, automanip::kManipulationAction);
  if (!client.WaitForActionServer(std::chrono::seconds(5))) {
    AERROR << "no action server on " << automanip::kManipulationAction;
    return EXIT_FAILURE;
  }
  auto handle = client.AsyncSendGoal(goal).get();
  if (!handle) {
    AERROR << "goal rejected";
    return EXIT_FAILURE;
  }
  auto pending = client.AsyncGetResult(handle);
  if (pending.wait_for(std::chrono::duration<double>(timeout_s)) !=
      std::future_status::ready) {
    AERROR << "no result (timeout " << timeout_s << "s)";
    (void)client.AsyncCancelGoal(handle);
    return EXIT_FAILURE;
  }
  const auto wrapped = pending.get();
  if (!wrapped.result) {
    AERROR << "empty result";
    return EXIT_FAILURE;
  }
  const auto& result = *wrapped.result;
  const bool query = goal.capability() == "query_status" ||
                     goal.capability() == "query_ready";
  if (query) {
    if (goal.capability() == "query_status") PrintStatus(result);
    else {
      std::cout << (result.ready() ? "ready" : "not-ready");
      if (!result.detail().empty()) std::cout << " " << result.detail();
      std::cout << "\n";
    }
    return EXIT_SUCCESS;
  }
  if (result.status() == ::autonomy::task::proto::FAILED) {
    AERROR << result.error() << " " << result.detail();
    return EXIT_FAILURE;
  }
  if (goal.cmd() == ::autonomy::task::proto::CANCEL) {
    std::cout << result.detail() << "\n";
    return result.motion_stopped() ? EXIT_SUCCESS : EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}

int RunChecklist(const std::string& urdf, const std::string& srdf,
                 const std::string& group, const std::string& base,
                 const std::string& tip) {
  automanip::model::SimpleRobotModel model;
  if (!model.Load(urdf, srdf)) {
    AERROR << "failed to load URDF/SRDF";
    return EXIT_FAILURE;
  }
  automanip::ManipulationOptions options;
  options.set_robot_description(urdf);
  options.set_robot_description_semantic(srdf);
  options.set_planning_group(group);
  options.set_base_frame(base);
  options.set_tip_frame(tip);
  options.set_protocol_version(automanip::kProtocolVersion);
  const auto lines = automanip::setup::DescribeRobotSetup(options, model);
  for (const auto& line : lines) std::cout << line << "\n";
  return lines.empty() || lines.front().find("FAIL") != std::string::npos
             ? EXIT_FAILURE
             : EXIT_SUCCESS;
}

}  // namespace

int main(int argc, char** argv) {
  CLI::App app{"automanip.cli"};
  app.require_subcommand(1);
  autonomy::common::BindCommonOptions(app);
  auto* status = app.add_subcommand("status", "Ready, joints, named poses, objects");
  auto* poses = app.add_subcommand("list-poses", "List SRDF named states");
  auto* objects = app.add_subcommand("list-objects", "List world collision objects");
  auto* named = app.add_subcommand("move-named", "Plan/execute SRDF group_state");
  std::string pose_name = "ready";
  std::string planner;
  bool plan_only = false;
  named->add_option("name", pose_name, "Named state")->capture_default_str();
  named->add_option("--planner", planner, "Planner id (pilz_ptp, ompl, ...)");
  named->add_flag("--plan-only", plan_only, "Plan without execute");
  auto* stop = app.add_subcommand("stop", "Cancel execution (not e-stop)");
  auto* add_box = app.add_subcommand("add-box", "Add a box obstacle");
  std::string box_id = "box";
  double x = 0.4, y = 0.0, z = 0.1, sx = 0.05, sy = 0.3, sz = 0.3;
  add_box->add_option("id", box_id)->capture_default_str();
  add_box->add_option("--x", x)->capture_default_str();
  add_box->add_option("--y", y)->capture_default_str();
  add_box->add_option("--z", z)->capture_default_str();
  add_box->add_option("--sx", sx)->capture_default_str();
  add_box->add_option("--sy", sy)->capture_default_str();
  add_box->add_option("--sz", sz)->capture_default_str();
  auto* rm = app.add_subcommand("remove-object", "Remove a world object");
  std::string remove_id;
  rm->add_option("id", remove_id)->required();
  auto* check = app.add_subcommand("checklist", "Validate URDF/SRDF without a server");
  std::string urdf, srdf, group = "arm", base = "base_link", tip = "tool0";
  check->add_option("--urdf", urdf)->required();
  check->add_option("--srdf", srdf);
  check->add_option("--group", group)->capture_default_str();
  check->add_option("--base", base)->capture_default_str();
  check->add_option("--tip", tip)->capture_default_str();
  autonomy::common::ParseOrExit(app, argc, argv);
  FLAGS_alsologtostderr = true;
  autolink::Init(argv[0]);

  if (check->parsed()) {
    return RunChecklist(urdf, srdf, group, base, tip);
  }

  ActionT::Goal goal;
  goal.set_group("arm");
  if (status->parsed()) {
    goal.set_capability("query_status");
    return Send(goal, 5.0);
  }
  if (poses->parsed() || objects->parsed()) {
    goal.set_capability("query_status");
    auto node = autolink::CreateNode("automanip_cli");
    if (!node) return EXIT_FAILURE;
    ClientT client(node, automanip::kManipulationAction);
    if (!client.WaitForActionServer(std::chrono::seconds(5))) return EXIT_FAILURE;
    auto handle = client.AsyncSendGoal(goal).get();
    if (!handle) return EXIT_FAILURE;
    auto pending = client.AsyncGetResult(handle);
    if (pending.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      return EXIT_FAILURE;
    }
    const auto wrapped = pending.get();
    if (!wrapped.result) return EXIT_FAILURE;
    if (poses->parsed()) {
      for (const auto& name : wrapped.result->named_states()) {
        std::cout << name << "\n";
      }
    } else {
      for (const auto& id : wrapped.result->object_ids()) std::cout << id << "\n";
    }
    return EXIT_SUCCESS;
  }
  if (stop->parsed()) {
    goal.set_cmd(::autonomy::task::proto::CANCEL);
    return Send(goal, 5.0);
  }
  if (add_box->parsed()) {
    *goal.mutable_collision_object() =
        automanip::scene::MakeBoxObject(box_id, x, y, z, sx, sy, sz);
    return Send(goal, 5.0);
  }
  if (rm->parsed()) {
    auto* object = goal.mutable_collision_object();
    object->set_id(remove_id);
    object->set_operation(automsgs::msgs::moveit_msgs::CollisionObject::REMOVE);
    return Send(goal, 5.0);
  }
  goal.set_named_state(pose_name);
  if (!planner.empty()) goal.set_planner(planner);
  goal.set_execute(!plan_only);
  return Send(goal, 45.0);
}
