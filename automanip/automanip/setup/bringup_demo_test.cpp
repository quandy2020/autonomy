/*
 * Copyright 2026 The Openbot Authors
 *
 * Golden software bring-up: conf checks, joint plan, named pipelines, pick stages.
 */

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <thread>

#include "autolink/init.hpp"
#include "automanip/common/planner_interface.hpp"
#include "automanip/constants.hpp"
#include "automanip/dispatch/move_group_interface.hpp"
#include "automanip/manipulation_server.hpp"
#include "automanip/model/error_codes.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/pose_math.hpp"
#include "automanip/model/simple_robot_model.hpp"
#include "automanip/motion/scene/collision_object_helpers.hpp"
#include "automanip/motion/scene/simple_planning_scene.hpp"
#include "automanip/pipeline/pick_place.hpp"
#include "automanip/pipeline/planning_pipeline.hpp"
#include "automanip/plugin_ids.hpp"
#include "automanip/proto/manipulation_options.pb.h"
#include "automanip/setup/options_validation.hpp"
#include "gtest/gtest.h"

namespace automanip {
namespace setup {
namespace {

std::filesystem::path TestData() {
  return std::filesystem::path(__FILE__).parent_path().parent_path() /
         "test_data";
}

TEST(Bringup, RejectsEmptyUrdf) {
  ManipulationOptions options;
  EXPECT_FALSE(ValidateManipulationOptions(options, nullptr).empty());
}

TEST(Bringup, DescribesTestArmNamedStates) {
  model::SimpleRobotModel model;
  const auto urdf = (TestData() / "test_arm.urdf").string();
  const auto srdf = (TestData() / "test_arm.srdf").string();
  ASSERT_TRUE(model.Load(urdf, srdf));
  ManipulationOptions options;
  options.set_robot_description(urdf);
  options.set_robot_description_semantic(srdf);
  options.set_planning_group("arm");
  options.set_base_frame("base_link");
  options.set_tip_frame("tool0");
  options.set_protocol_version(kProtocolVersion);
  const auto lines = DescribeRobotSetup(options, model);
  ASSERT_FALSE(lines.empty());
  EXPECT_EQ(lines.front().find("FAIL"), std::string::npos);
  bool named = false;
  for (const auto& line : lines) {
    named = named || line.find("home") != std::string::npos;
  }
  EXPECT_TRUE(named);
}

TEST(Bringup, AcceptsTestArmConf) {
  model::SimpleRobotModel model;
  const auto urdf = (TestData() / "test_arm.urdf").string();
  const auto srdf = (TestData() / "test_arm.srdf").string();
  ASSERT_TRUE(model.Load(urdf, srdf));
  ManipulationOptions options;
  options.set_robot_description(urdf);
  options.set_robot_description_semantic(srdf);
  options.set_planning_group("arm");
  options.set_base_frame("base_link");
  options.set_tip_frame("tool0");
  options.set_protocol_version(kProtocolVersion);
  EXPECT_TRUE(ValidateManipulationOptions(options, &model).empty());
  options.set_base_frame("not_a_link");
  EXPECT_NE(ValidateManipulationOptions(options, &model).find("base_frame"),
            std::string::npos);
}

TEST(Bringup, NamedPipelinesInit) {
  RegisterManipulationPlugins();
  proto::ManipulationOptions options;
  options.set_pipeline_id("pilz");
  auto* ompl = options.add_pipelines();
  ompl->set_id("ompl");
  ompl->set_planner_id("ompl");
  ompl->add_adapters("validate_path");
  planner::PlanningPipeline pilz;
  ASSERT_TRUE(pilz.Init(options));
  EXPECT_EQ(pilz.Id(), "pilz");
  proto::ManipulationOptions extra = options;
  extra.set_pipeline_id("ompl");
  extra.set_planner_id("ompl");
  extra.clear_adapters();
  extra.add_adapters("validate_path");
  planner::PlanningPipeline ompl_pipe;
  ASSERT_TRUE(ompl_pipe.Init(extra));
  EXPECT_EQ(ompl_pipe.Id(), "ompl");
}

TEST(Bringup, PlansHomeToReadyOnTestArm) {
  RegisterManipulationPlugins();
  auto planner = CreatePlugin<common::PlannerInterface>("pilz_ptp");
  ASSERT_TRUE(planner);
  ASSERT_TRUE(planner->Init("pilz_ptp"));
  planner::MotionPlanRequest request;
  request.scene = std::make_shared<scene::SimplePlanningScene>();
  request.pb.set_group("arm");
  SetJointState(request.pb.mutable_start_state(), {"joint1", "joint2"},
                {0.0, 0.0});
  SetJointState(request.pb.mutable_goal_state(), {"joint1", "joint2"},
                {0.5, -0.25});
  const auto result = planner->Plan(request);
  ASSERT_TRUE(result.success()) << result.error();
  EXPECT_GE(result.trajectory().points_size(), 2);
}

#ifdef AUTOMANIP_HAS_KDL
proto::ManipulationOptions TestArmOptions(bool loopback) {
  proto::ManipulationOptions options;
  options.set_robot_description((TestData() / "test_arm.urdf").string());
  options.set_robot_description_semantic((TestData() / "test_arm.srdf").string());
  options.set_planning_group("arm");
  options.set_planner_id("pilz_ptp");
  options.set_kinematics_solver("kdl");
  options.set_controller_id("arm_controller");
  options.set_base_frame("base_link");
  options.set_tip_frame("tool0");
  options.set_use_joint_trajectory_controller(true);
  options.set_trajectory_topic(kJointTrajectoryTopic);
  options.set_joint_states_topic(kJointStatesTopic);
  options.set_protocol_version(kProtocolVersion);
  options.set_enable_loopback(loopback);
  options.set_pipeline_id("pilz");
  return options;
}

TEST(Bringup, ExecuteRefusesStaleJoints) {
  autolink::Init("bringup_demo_test");
  ManipulationServer server;
  ASSERT_TRUE(server.Init(TestArmOptions(false)));
  ASSERT_TRUE(server.Start());
  EXPECT_FALSE(server.IsHardwareReady());
  automsgs::msgs::trajectory_msgs::JointTrajectory traj;
  traj.add_joint_names("joint1");
  traj.add_joint_names("joint2");
  automsgs::msgs::sensor_msgs::JointState q;
  SetJointState(&q, {"joint1", "joint2"}, {0, 0});
  AddTrajectoryPoint(&traj, q, 0);
  SetJointState(&q, {"joint1", "joint2"}, {0.1, 0});
  AddTrajectoryPoint(&traj, q, 0.2);
  EXPECT_EQ(server.ExecuteTrajectory(traj), ErrorCode::ROBOT_STATE_STALE);
  server.Stop();
}

TEST(Bringup, LoopbackNamedReady) {
  autolink::Init("bringup_demo_test");
  ManipulationServer server;
  ASSERT_TRUE(server.Init(TestArmOptions(true)));
  ASSERT_TRUE(server.Start());
  bool ready = false;
  for (int i = 0; i < 50; ++i) {
    if (server.IsHardwareReady()) {
      ready = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_TRUE(ready) << server.HardwareReadinessError();
  const auto snap = server.GetOperatorStatus();
  EXPECT_TRUE(snap.ready);
  EXPECT_TRUE(snap.loopback);
  EXPECT_TRUE(snap.motion_stopped);
  EXPECT_FALSE(snap.executing);
  EXPECT_NE(std::find(snap.named_states.begin(), snap.named_states.end(),
                      "ready"),
            snap.named_states.end());
  EXPECT_GE(snap.joints.name_size(), 2);
  server.scene()->AddCollisionObject(
      scene::MakeBoxObject("wall", 0.5, 0, 0.1, 0.05, 0.2, 0.2));
  const auto with_box = server.GetOperatorStatus();
  EXPECT_NE(std::find(with_box.object_ids.begin(), with_box.object_ids.end(),
                      "wall"),
            with_box.object_ids.end());
  server.CancelExecution();
  EXPECT_TRUE(server.WaitUntilMotionStopped(std::chrono::milliseconds(200)));
  dispatch::MoveGroupInterface group(&server);
  group.SetGroup("arm");
  ASSERT_TRUE(group.SetNamedTarget("ready"));
  const auto plan = group.Plan();
  ASSERT_TRUE(plan.success()) << plan.error() << " " << plan.detail();
  const auto exec = group.Execute(plan);
  EXPECT_TRUE(exec.success()) << exec.error() << " " << exec.detail();
  server.Stop();
}
#endif

TEST(Bringup, PickPlaceStagesOnGantry) {
  scene::SimplePlanningScene live;
  auto tree = std::make_shared<model::LinkForwardKinematicsTree>();
  const auto urdf = (TestData() / "pick_place_gantry.urdf").string();
  ASSERT_TRUE(tree->LoadFromUrdfFile(urdf));
  live.SetLinkTree(tree);
  automsgs::msgs::sensor_msgs::JointState state;
  SetJointState(&state, {"travel", "height", "yaw"}, {0, 0.4, 0});
  live.SetCurrentState(state);
  live.AddCollisionObject(scene::MakeSphereObject("part", 0.3, 0, 0.2, 0.02));
  live.SetAllowedCollision("carriage", "base", true);
  planner::PickPlaceRequest request;
  request.object_id = "part";
  request.object_to_tip = model::PoseFromRollPitchYawXyz(0, 0, 0, 0.03, 0, 0);
  request.place_pose = model::PoseFromRollPitchYawXyz(0, 0, 0, 0.7, 0, 0.2);
  std::vector<planner::TaskStage> stages;
  ASSERT_EQ(BuildPickPlaceStages(request, live, "tool", &stages),
            ErrorCode::SUCCESS);
  EXPECT_GE(stages.size(), 6u);
}

}  // namespace
}  // namespace setup
}  // namespace automanip
