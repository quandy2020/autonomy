// Copyright 2026 The Openbot Authors
#include "automanip/motion/scene/simple_planning_scene.hpp"

#include <atomic>
#include <thread>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/motion/scene/scene_monitor.hpp"
#include "gtest/gtest.h"

namespace automanip {
namespace scene {
namespace {

TEST(PlanningSceneSampling, RejectsInteriorCollisionAndMalformedEdges) {
  class Barrier : public SimplePlanningScene {
   public:
    bool IsStateValid(
        const automsgs::msgs::sensor_msgs::JointState& q) const override {
      return q.position(0) < 0.033 || q.position(0) > 0.042;
    }
  } scene;
  automsgs::msgs::trajectory_msgs::JointTrajectory path;
  automsgs::msgs::sensor_msgs::JointState q;
  SetJointState(&q, {"slide"}, {0});
  AddTrajectoryPoint(&path, q, 0);
  q.set_position(0, 0.1);
  AddTrajectoryPoint(&path, q, 1);
  EXPECT_TRUE(scene.IsPathValid(path));
  EXPECT_FALSE(scene.IsPathValidDense(path, 4));
  path.mutable_points(1)->set_positions(0, 0.025);
  EXPECT_TRUE(scene.IsPathValidDense(path, 4));
  path.mutable_points(1)->add_positions(0);
  EXPECT_FALSE(scene.IsPathValidDense(path, 4));
}

TEST(PlanningSceneSnapshot, PlanningStartAndEnvironmentAreIsolated) {
  SimplePlanningScene live;
  automsgs::msgs::sensor_msgs::JointState q;
  SetJointState(&q, {"j"}, {1});
  live.SetCurrentState(q);
  live.SetAllowedCollision("tool", "part", true);
  live.SetOccupiedPoints({{1, 2, 3}}, 0.2);
  auto plan = live.Snapshot();
  q.set_position(0, 2);
  plan->SetCurrentState(q);
  EXPECT_EQ(live.GetCurrentState().position(0), 1);
  EXPECT_EQ(plan->CollisionRevision(), live.CollisionRevision());
  live.ClearOccupiedPoints();
  live.SetAllowedCollision("tool", "part", false);
  EXPECT_NE(plan->CollisionRevision(), live.CollisionRevision());
  EXPECT_TRUE(plan->IsCollisionAllowed("tool", "part"));
  EXPECT_EQ(plan->OccupiedPoints().size(), 1u);
  EXPECT_EQ(plan->OccupancyResolution(), 0.2);
}

TEST(PlanningSceneSnapshot, HardwareDiffCannotOverrideMeasuredState) {
  auto live = std::make_shared<SimplePlanningScene>();
  SceneMonitor monitor;
  monitor.SetScene(live);
  auto feedback = std::make_shared<execution::JointStateSubscriber>();
  monitor.SetJointStateSubscriber(feedback, true);
  SceneDiff diff;
  SetJointState(&diff.robot_state, {"arm", "finger"}, {1, 0.02});
  feedback->Update(diff.robot_state);
  diff.has_robot_state = true;
  diff.robot_state.set_position(0, 2);
  EXPECT_FALSE(monitor.ApplySceneDiff(diff));
  EXPECT_EQ(live->GetCurrentState().position(0), 1);
  auto arm = GroupPositions(diff.robot_state, {"arm"});
  auto state = WithOtherJointPositions(arm, live->GetCurrentState());
  ASSERT_EQ(state.position_size(), 2);
  EXPECT_EQ(state.position(0), 2);
  EXPECT_EQ(state.position(1), 0.02);
}

TEST(PlanningSceneSnapshot, ReaderNeverSeesHalfAppliedWorldReplacement) {
  auto live = std::make_shared<SimplePlanningScene>();
  SceneMonitor monitor;
  monitor.SetScene(live);
  SceneDiff diff;
  diff.clear_world = true;
  diff.has_occupancy = true;
  diff.add.resize(1);
  diff.add[0].set_id("a");
  diff.occupied = {{1, 0, 0}};
  ASSERT_TRUE(monitor.ApplySceneDiff(diff));
  std::atomic<bool> started{false};
  std::thread writer([&] {
    while (!started.load()) std::this_thread::yield();
    for (int i = 0; i < 500; ++i) {
      diff.add[0].set_id(i % 2 ? "a" : "b");
      diff.occupied[0].x = i % 2 ? 1 : 2;
      monitor.ApplySceneDiff(diff);
    }
  });
  started = true;
  for (int i = 0; i < 500; ++i) {
    const auto snapshot = live->Snapshot();
    const auto objects = snapshot->GetCollisionObjects();
    const auto points = snapshot->OccupiedPoints();
    EXPECT_EQ(objects.size(), 1u);
    EXPECT_EQ(points.size(), 1u);
    if (!objects.empty() && !points.empty()) {
      EXPECT_EQ(points.front().x, objects.front().id() == "a" ? 1 : 2);
    }
  }
  writer.join();
}

}  // namespace
}  // namespace scene
}  // namespace automanip
