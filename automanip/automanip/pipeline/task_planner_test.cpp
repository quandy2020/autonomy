// Copyright 2026 The Openbot Authors
#include "automanip/pipeline/task_planner.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <filesystem>
#include <mutex>
#include <stdexcept>
#include <thread>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/motion/scene/collision_object_helpers.hpp"
#include "gtest/gtest.h"

namespace automanip {
namespace planner {
namespace {

MotionPlanRequest Goal(double position) {
  MotionPlanRequest request;
  SetJointState(request.pb.mutable_goal_state(), {"axis"}, {position});
  return request;
}

proto::MotionPlanResponse Path(const MotionPlanRequest& request,
                               double seconds) {
  proto::MotionPlanResponse response;
  response.set_success(true);
  response.set_error_code(ErrorCode::SUCCESS);
  AddTrajectoryPoint(response.mutable_trajectory(),
                     GroupPositions(request.pb.start_state(), {"axis"}), 0);
  AddTrajectoryPoint(response.mutable_trajectory(), request.pb.goal_state(),
                     seconds);
  return response;
}

TEST(TaskAttachments, IdOnlyGraspKeepsOffsetThroughRotationAndRelease) {
  scene::SimplePlanningScene live;
  auto tree = std::make_shared<model::LinkForwardKinematicsTree>();
  const auto urdf =
      std::filesystem::path(__FILE__).parent_path().parent_path() /
      "test_data" / "test_arm.urdf";
  ASSERT_TRUE(tree->LoadFromUrdfFile(urdf.string()));
  live.SetLinkTree(tree);
  constexpr double turn = 1.5707963267948966;
  auto goal = [](double angle) {
    MotionPlanRequest req;
    SetJointState(req.pb.mutable_goal_state(), {"joint1", "joint2"},
                  {angle, 0});
    return req;
  };
  live.SetCurrentState(goal(0).pb.goal_state());
  live.AddCollisionObject(scene::MakeSphereObject("part", 0, 0.35, 0.1, 0.01));
  TaskStage grasp, release, retreat;
  grasp.alternatives = {goal(turn)};
  auto& part = grasp.attach.emplace_back();
  part.set_link_name("tool0");
  part.mutable_object()->set_id("part");
  release.alternatives = {goal(0)};
  release.detach = {"part"};
  retreat.alternatives = {goal(-turn)};
  auto solve = [](const MotionPlanRequest& req, const auto& branch) {
    if (req.pb.goal_state().position(0) == 0) {
      const auto attached = branch->GetAttachedObjects();
      EXPECT_EQ(attached.size(), 1u);
      EXPECT_TRUE(branch->GetCollisionObjects().empty());
      if (attached.size() == 1)
        EXPECT_NEAR(
            scene::GetObjectPose(attached.front().object()).position().x(),
            0.05, 1e-8);
    } else if (req.pb.goal_state().position(0) < 0) {
      const auto world = branch->GetCollisionObjects();
      EXPECT_TRUE(branch->GetAttachedObjects().empty());
      EXPECT_EQ(world.size(), 1u);
      if (world.size() == 1)
        EXPECT_NEAR(scene::GetObjectPose(world.front()).position().x(), 0.35,
                    1e-8);
    }
    proto::MotionPlanResponse response;
    response.set_success(true);
    response.set_error_code(ErrorCode::SUCCESS);
    AddTrajectoryPoint(response.mutable_trajectory(), req.pb.start_state(), 0);
    AddTrajectoryPoint(response.mutable_trajectory(), req.pb.goal_state(), 3);
    return response;
  };
  const auto plan = PlanStages({grasp, release, retreat}, live, solve, 5);
  EXPECT_EQ(plan.code, ErrorCode::SUCCESS) << plan.error;
  ASSERT_EQ(live.GetCollisionObjects().size(), 1u);
  EXPECT_DOUBLE_EQ(
      scene::GetObjectPose(live.GetCollisionObjects().front()).position().y(),
      0.35);
}

class TaskSearch : public ::testing::Test {
 protected:
  void SetUp() override {
    automsgs::msgs::sensor_msgs::JointState state;
    SetJointState(&state, {"axis", "finger"}, {0, 0.03});
    live.SetCurrentState(state);
  }
  scene::SimplePlanningScene live;
};

TEST_F(TaskSearch, ParallelCandidatesOverlapWithoutSharingSceneEdits) {
  std::mutex mutex;
  std::condition_variable ready;
  int arrived = 0;
  auto solve = [&](const MotionPlanRequest& req, const auto& branch) {
    const bool slow = req.pb.planner_id() == "slow";
    if (slow) branch->SetAllowedCollision("tool", "table", true);
    std::unique_lock<std::mutex> lock(mutex);
    ++arrived;
    ready.notify_all();
    EXPECT_TRUE(ready.wait_for(lock, std::chrono::seconds(2),
                               [&] { return arrived == 2; }));
    EXPECT_EQ(branch->IsCollisionAllowed("tool", "table"), slow);
    EXPECT_EQ(req.pb.start_state().position(0), 0);
    return Path(req, slow ? 3 : 1);
  };
  const auto result = PlanParallel(Goal(1), {"slow", "fast"}, live, solve, 5);
  ASSERT_EQ(result.code, ErrorCode::SUCCESS) << result.error;
  EXPECT_EQ(result.choices, (std::vector<std::size_t>{1}));
  EXPECT_EQ(result.attempts, 2u);
  EXPECT_EQ(result.duration, 1);
  EXPECT_FALSE(live.IsCollisionAllowed("tool", "table"));
  EXPECT_EQ(live.GetCurrentState().position(0), 0);
}

TEST_F(TaskSearch,
       ParallelRankingRejectsDisconnectedPathsAndBreaksTiesByIndex) {
  auto solve = [](const MotionPlanRequest& req, const auto&) {
    const auto& id = req.pb.planner_id();
    if (id == "exception") throw std::runtime_error("planner failed");
    auto result = Path(req, id == "invalid" ? 0.1 : 1);
    auto* path = result.mutable_trajectory();
    if (id == "invalid") path->mutable_points(0)->set_positions(0, 0.5);
    if (id == "detour") {
      path->mutable_points(1)->set_positions(0, 2);
      SetDurationSeconds(0.5,
                         path->mutable_points(1)->mutable_time_from_start());
      AddTrajectoryPoint(path, req.pb.goal_state(), 1);
    }
    return result;
  };
  const auto result =
      PlanParallel(Goal(1), {"invalid", "detour", "first", "exception", "tie"},
                   live, solve, 5);
  ASSERT_EQ(result.code, ErrorCode::SUCCESS) << result.error;
  EXPECT_EQ(result.attempts, 5u);
  EXPECT_EQ(result.choices, (std::vector<std::size_t>{2}));
  EXPECT_EQ(result.joint_length, 1);
}

TEST_F(TaskSearch, FirstSuccessSignalsAndJoinsOtherPipelines) {
  std::atomic<bool> started{false};
  std::atomic<bool> stopped{false};
  auto solve = [&](const MotionPlanRequest& req, const auto&) {
    if (req.pb.planner_id() == "wait") {
      started = true;
      while (!req.StopRequested())
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      stopped = true;
    } else {
      while (!started && !req.StopRequested())
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return Path(req, 1);
  };
  const auto result =
      PlanParallel(Goal(1), {"wait", "winner"}, live, solve, 3, {}, true);
  ASSERT_EQ(result.code, ErrorCode::SUCCESS) << result.error;
  EXPECT_TRUE(stopped);
  EXPECT_EQ(result.choices, (std::vector<std::size_t>{1}));
}

TEST_F(TaskSearch, ParallelCancellationAndTimeoutDiscardLateSuccess) {
  const auto owner = std::this_thread::get_id();
  std::atomic<bool> started{false};
  auto solve = [&](const MotionPlanRequest& req, const auto&) {
    started = true;
    while (!req.StopRequested())
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    return Path(req, 1);
  };
  auto result = PlanParallel(Goal(1), {"one", "two"}, live, solve, 2, [&] {
    EXPECT_EQ(std::this_thread::get_id(), owner);
    return started.load();
  });
  EXPECT_EQ(result.code, ErrorCode::PREEMPTED);
  EXPECT_TRUE(result.stages.empty());
  EXPECT_TRUE(result.choices.empty());
  result = PlanParallel(Goal(1), {"late"}, live, solve, 0.02);
  EXPECT_EQ(result.code, ErrorCode::TIMED_OUT);
  EXPECT_TRUE(result.stages.empty());
  EXPECT_TRUE(result.choices.empty());
}

TEST_F(TaskSearch, BacktracksWithoutLeakingStateOrCollisionPermissions) {
  TaskStage approach, lift;
  approach.alternatives = {Goal(1), Goal(2)};
  lift.alternatives = {Goal(3)};
  auto solve = [](const MotionPlanRequest& request, const auto& branch) {
    EXPECT_FALSE(branch->IsCollisionAllowed("tool", "table"));
    EXPECT_DOUBLE_EQ(request.pb.start_state().position(1), 0.03);
    if (request.pb.start_state().position(0) == 1) {
      branch->SetAllowedCollision("tool", "table", true);
      return proto::MotionPlanResponse{};
    }
    return Path(request, 1);
  };
  const auto result = PlanStages({approach, lift}, live, solve, 5);
  ASSERT_EQ(result.code, ErrorCode::SUCCESS) << result.error;
  EXPECT_EQ(result.attempts, 4u);
  EXPECT_EQ(result.choices, (std::vector<std::size_t>{1, 0}));
  ASSERT_EQ(result.stages.size(), 2u);
  EXPECT_EQ(result.stages[1].trajectory().points(0).positions(0), 2);
  EXPECT_EQ(live.GetCurrentState().position(0), 0);
  EXPECT_FALSE(live.IsCollisionAllowed("tool", "table"));
}

TEST_F(TaskSearch, ScoresCompleteSequencesByDurationThenJointTravel) {
  TaskStage via, finish;
  via.alternatives = {Goal(1), Goal(4), Goal(2)};
  finish.alternatives = {Goal(3)};
  auto solve = [](const MotionPlanRequest& r, const auto&) {
    return Path(r, r.pb.start_state().position(0) == 1 ? 5 : 1);
  };
  const auto result = PlanStages({via, finish}, live, solve, 5);
  ASSERT_EQ(result.code, ErrorCode::SUCCESS) << result.error;
  EXPECT_EQ(result.choices, (std::vector<std::size_t>{2, 0}));
  EXPECT_DOUBLE_EQ(result.duration, 2);
  EXPECT_DOUBLE_EQ(result.joint_length, 3);
}

TEST_F(TaskSearch, CancellationDiscardsPreviouslyFoundCandidate) {
  TaskStage stage;
  stage.alternatives = {Goal(1), Goal(2)};
  bool canceled = false;
  auto solve = [&](const MotionPlanRequest& r, const auto&) {
    canceled = r.pb.goal_state().position(0) == 2;
    return Path(r, 1);
  };
  const auto result =
      PlanStages({stage}, live, solve, 5, [&] { return canceled; });
  EXPECT_EQ(result.code, ErrorCode::PREEMPTED);
  EXPECT_TRUE(result.stages.empty());
  EXPECT_TRUE(result.choices.empty());
}

TEST_F(TaskSearch, RejectsDisconnectedMotionAndMissingPayload) {
  TaskStage stage;
  stage.alternatives = {Goal(1)};
  auto solve = [](const MotionPlanRequest& r, const auto&) {
    auto response = Path(r, 1);
    response.mutable_trajectory()->mutable_points(0)->set_positions(0, 0.5);
    return response;
  };
  EXPECT_EQ(PlanStages({stage}, live, solve, 5).code,
            ErrorCode::INVALID_MOTION_PLAN);
  stage.detach = {"absent"};
  auto valid = [](const MotionPlanRequest& r, const auto&) {
    return Path(r, 1);
  };
  EXPECT_EQ(PlanStages({stage}, live, valid, 5).code,
            ErrorCode::INVALID_PLANNING_SCENE);
}

}  // namespace
}  // namespace planner
}  // namespace automanip
