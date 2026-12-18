// Copyright 2026 The Openbot Authors

#include "automanip/motion/execution/trajectory_execution_manager.hpp"

#include <cmath>
#include <future>
#include <limits>
#include <thread>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/motion/execution/joint_state_subscriber.hpp"
#include "automanip/motion/scene/simple_planning_scene.hpp"
#include "gtest/gtest.h"

namespace automanip {
namespace execution {
namespace {
using namespace std::chrono_literals;
using Clock = TrajectoryExecutionManager::Clock;
using Trajectory = automsgs::msgs::trajectory_msgs::JointTrajectory;
using State = automsgs::msgs::sensor_msgs::JointState;

class RecordingController : public common::ControllerInterface {
 public:
  bool Init(const std::string&) override { return true; }
  bool FollowJointTrajectory(const Trajectory& goal) override {
    sent.push_back(goal);
    if (sent.size() == 1) first.set_value();
    return true;
  }
  void Cancel() override { canceled = true; }
  bool CancelForReplan() override {
    Cancel();
    return stop_sent;
  }
  bool stop_sent = true;
  bool IsActive() const override { return false; }
  std::vector<Trajectory> sent;
  std::promise<void> first;
  bool canceled = false;
};

class ExecutionTest : public testing::Test {
 protected:
  void SetUp() override {
    manager.RegisterController("arm", controller);
    manager.SetTimeout(0.5);
    SetJointState(&actual, {"b", "a"}, {2, 1});
    State start;
    SetJointState(&start, {"a", "b"}, {1, 2});
    AddTrajectoryPoint(&path, start, 0);
    start.set_position(0, 3);
    AddTrajectoryPoint(&path, start, 0.02);
    manager.SetFeedback([this](Clock::time_point) { return actual; }, 0.01,
                        250ms);
  }
  void BlockMidpointAfterDispatch() {
    manager.SetSceneValidityChecker(
        [this](const State& q) {
          return controller->sent.empty() || q.position(0) != 2 ||
                 q.position(1) != 2;
        },
        [this] { return controller->sent.empty() ? 0u : 1u; });
  }
  State actual;
  Trajectory path;
  TrajectoryExecutionManager manager;
  std::shared_ptr<RecordingController> controller =
      std::make_shared<RecordingController>();
};

TEST_F(ExecutionTest, RejectsOverspeedBeforePreemptingController) {
  manager.SetTimingContext([] { return planner::MotionPlanRequest{}; });
  EXPECT_EQ(manager.Execute(path, true), ErrorCode::INVALID_MOTION_PLAN);
  EXPECT_TRUE(controller->sent.empty());
  EXPECT_FALSE(controller->canceled);
}

TEST_F(ExecutionTest, ReplacementUsesLimitsUpdatedDuringReplanning) {
  BlockMidpointAfterDispatch();
  actual.add_velocity(0);
  actual.add_velocity(0);
  double speed = 200;
  manager.SetTimingContext([&] {
    planner::MotionPlanRequest request;
    request.pb.set_max_velocity(speed);
    return request;
  });
  auto retry = [&](const State&, Trajectory* replacement) {
    speed = 1;
    *replacement = path;
    return ErrorCode::SUCCESS;
  };
  EXPECT_EQ(manager.Execute(path, false, {}, 1, retry),
            ErrorCode::INVALID_MOTION_PLAN);
  EXPECT_EQ(speed, 1);
  EXPECT_EQ(controller->sent.size(), 1u);
  EXPECT_TRUE(controller->canceled);
}

TEST_F(ExecutionTest, DelayedFirstPointIncludesTravelFromMeasuredState) {
  manager.SetTimingContext([] { return planner::MotionPlanRequest{}; });
  path.mutable_points()->RemoveLast();
  auto* first = path.mutable_points(0);
  first->set_positions(0, 1.1);
  SetDurationSeconds(0.02, first->mutable_time_from_start());
  EXPECT_EQ(manager.Execute(path), ErrorCode::INVALID_MOTION_PLAN);
  EXPECT_TRUE(controller->sent.empty());
}

TEST_F(ExecutionTest, RejectsInvalidTailBeforeSendingFirstPoint) {
  path.mutable_points(1)->set_positions(
      0, std::numeric_limits<double>::quiet_NaN());
  EXPECT_EQ(manager.Execute(path), ErrorCode::INVALID_MOTION_PLAN);
  path.mutable_points(1)->set_positions(0, 3);
  path.mutable_points(1)->clear_time_from_start();
  EXPECT_EQ(manager.Execute(path), ErrorCode::INVALID_MOTION_PLAN);
  EXPECT_TRUE(controller->sent.empty());
}

TEST_F(ExecutionTest, RejectsMissingJointAndStaleStart) {
  actual.set_name(1, "b");
  EXPECT_EQ(manager.Execute(path), ErrorCode::INVALID_ROBOT_STATE);
  actual.Clear();
  EXPECT_EQ(manager.Execute(path), ErrorCode::ROBOT_STATE_STALE);
  EXPECT_TRUE(controller->sent.empty());
}

TEST_F(ExecutionTest, RequiresNewFeedbackInJointNameOrder) {
  const auto begin = Clock::now();
  manager.SetFeedback(
      [&](Clock::time_point since) {
        State sample = actual;
        if (since > begin) sample.set_position(1, 3);
        return sample;
      },
      0.01, 250ms);
  EXPECT_EQ(manager.Execute(path), ErrorCode::SUCCESS);
  EXPECT_GE(Clock::now() - begin, 20ms);
  EXPECT_EQ(controller->sent.size(), 2u);
}

TEST_F(ExecutionTest, PublishingWithoutArrivalCannotSucceed) {
  manager.SetTimeout(0.06);
  EXPECT_EQ(manager.Execute(path), ErrorCode::TIMED_OUT);
  EXPECT_TRUE(controller->canceled);
}

TEST_F(ExecutionTest, CancelInterruptsWaitAndDoesNotSendNextPoint) {
  SetDurationSeconds(0.35, path.mutable_points(0)->mutable_time_from_start());
  SetDurationSeconds(0.4, path.mutable_points(1)->mutable_time_from_start());
  auto sent = controller->first.get_future();
  auto result =
      std::async(std::launch::async, [&] { return manager.Execute(path); });
  ASSERT_EQ(sent.wait_for(1s), std::future_status::ready);
  manager.Cancel();
  EXPECT_EQ(result.get(), ErrorCode::PREEMPTED);
  EXPECT_TRUE(controller->canceled);
  EXPECT_EQ(controller->sent.size(), 1u);
  EXPECT_FALSE(manager.IsExecuting());
}

TEST_F(ExecutionTest, ActionCancellationStopsDuringWait) {
  EXPECT_EQ(
      manager.Execute(path, false, [&] { return !controller->sent.empty(); }),
      ErrorCode::PREEMPTED);
  EXPECT_EQ(controller->sent.size(), 1u);
  EXPECT_TRUE(controller->canceled);
}

TEST_F(ExecutionTest, AdaptivePreflightDetectsBarrierBetweenQuarterPoints) {
  manager.SetSceneValidityChecker(
      [](const State& q) { return std::abs(q.position(0) - 1.125) > 0.004; },
      [] { return 0u; });
  EXPECT_EQ(manager.Execute(path),
            ErrorCode::MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE);
  EXPECT_TRUE(controller->sent.empty());
}

TEST_F(ExecutionTest, ChecksFutureEdgesBeforeDispatch) {
  manager.SetSceneValidityChecker(
      [](const State& q) { return q.position(0) != 2; }, [] { return 0u; });
  EXPECT_EQ(manager.Execute(path),
            ErrorCode::MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE);
  EXPECT_TRUE(controller->sent.empty());
}

TEST_F(ExecutionTest, StopsBeforeNextWaypointWhenObstacleAppears) {
  BlockMidpointAfterDispatch();
  EXPECT_EQ(manager.Execute(path),
            ErrorCode::MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE);
  EXPECT_EQ(controller->sent.size(), 1u);
  EXPECT_TRUE(controller->canceled);
}

TEST_F(ExecutionTest, ReplansFromStoppedFeedbackUnderSameOwnership) {
  BlockMidpointAfterDispatch();
  actual.add_velocity(0);
  actual.add_velocity(0);
  manager.SetFeedback(
      [&](Clock::time_point) {
        State sample = actual;
        if (controller->canceled) sample.set_position(1, 1.5);
        if (controller->sent.size() == 4) sample.set_position(1, 3);
        return sample;
      },
      0.01, 250ms);
  auto detour = [&](const State& stopped, Trajectory* replacement) {
    EXPECT_TRUE(controller->canceled);
    EXPECT_TRUE(manager.IsExecuting());
    EXPECT_EQ(stopped.name(0), "a");
    EXPECT_EQ(stopped.position(0), 1.5);
    AddTrajectoryPoint(replacement, stopped, 0);
    State via;
    SetJointState(&via, {"a", "b"}, {2, 4});
    AddTrajectoryPoint(replacement, via, 0.01);
    AddTrajectoryPoint(replacement, MakeJointStateFromPoint(path, 1), 0.02);
    return ErrorCode::SUCCESS;
  };
  EXPECT_EQ(manager.Execute(path, false, {}, 1, detour), ErrorCode::SUCCESS);
  ASSERT_EQ(controller->sent.size(), 4u);
  EXPECT_EQ(controller->sent[2].points(0).positions(1), 4);
}

TEST_F(ExecutionTest, StopSubmissionFailurePreventsAutomaticRestart) {
  BlockMidpointAfterDispatch();
  controller->stop_sent = false;
  auto retry = [](const State&, Trajectory*) {
    ADD_FAILURE() << "Failed stop must prevent recovery";
    return ErrorCode::SUCCESS;
  };
  EXPECT_EQ(manager.Execute(path, false, {}, 1, retry),
            ErrorCode::CONTROL_FAILED);
  EXPECT_EQ(controller->sent.size(), 1u);
}

TEST_F(ExecutionTest, MissingVelocityPreventsAutomaticRestart) {
  BlockMidpointAfterDispatch();
  auto retry = [](const State&, Trajectory*) {
    ADD_FAILURE() << "Cannot confirm a stop without measured velocities";
    return ErrorCode::SUCCESS;
  };
  EXPECT_EQ(manager.Execute(path, false, {}, 1, retry),
            ErrorCode::INVALID_ROBOT_STATE);
  EXPECT_EQ(controller->sent.size(), 1u);
}

TEST_F(ExecutionTest, CancellationDuringReplanPreventsRestart) {
  BlockMidpointAfterDispatch();
  actual.add_velocity(0);
  actual.add_velocity(0);
  auto retry = [&](const State&, Trajectory* next) {
    *next = path;
    manager.Cancel();
    return ErrorCode::SUCCESS;
  };
  EXPECT_EQ(manager.Execute(path, false, {}, 1, retry), ErrorCode::PREEMPTED);
  EXPECT_EQ(controller->sent.size(), 1u);
}

TEST_F(ExecutionTest, GripperNeverUsesArmPublisherOrArmEffortHook) {
  auto grip = std::make_shared<RecordingController>();
  manager.RegisterController("hand", grip);
  manager.SetHardwareGroups({"a", "b"}, "hand", {"finger"});
  manager.SetEffortFeedforwardHook([](const State&) { ADD_FAILURE(); });
  Trajectory command;
  SetJointState(&actual, {"finger"}, {0.01});
  AddTrajectoryPoint(&command, actual, 0.01);
  command.mutable_points(0)->add_effort(0.5);
  EXPECT_EQ(manager.Execute(command), ErrorCode::SUCCESS);
  EXPECT_EQ(grip->sent.size(), 1u);
  path.set_joint_names(1, "finger");
  EXPECT_EQ(manager.Execute(path), ErrorCode::INVALID_GROUP_NAME);
  EXPECT_TRUE(controller->sent.empty());
}

TEST_F(ExecutionTest, InvalidFeedbackDoesNotRefreshSceneOrReusePreviousSample) {
  JointStateSubscriber subscriber;
  auto live = std::make_shared<scene::SimplePlanningScene>();
  subscriber.SetScene(live);
  subscriber.SetRequiredJoints({"a", "b"});
  const auto since = Clock::now();
  subscriber.Update(actual);
  ASSERT_EQ(subscriber.GetStateSince(since).position_size(), 2);
  EXPECT_EQ(subscriber.GetStateSince(Clock::now() + 1s).position_size(), 0);
  State partial;
  SetJointState(&partial, {"a"}, {4});
  subscriber.Update(partial);
  EXPECT_EQ(subscriber.GetStateSince(since).position_size(), 0);
  EXPECT_EQ(live->GetCurrentState().position(1), 1);
  subscriber.Update(actual);
  actual.set_name(1, "b");
  subscriber.Update(actual);
  EXPECT_EQ(subscriber.GetStateSince(since).position_size(), 0);
  EXPECT_EQ(live->GetCurrentState().name(1), "a");
}

TEST_F(ExecutionTest, GroupPositionsPreservesModelOrderAndRejectsMissingData) {
  auto group = GroupPositions(actual, {"a", "b"});
  ASSERT_EQ(group.position_size(), 2);
  EXPECT_EQ(group.position(0), 1);
  EXPECT_EQ(group.position(1), 2);
  EXPECT_EQ(GroupPositions(actual, {"missing"}).position_size(), 0);
  actual.set_position(0, std::numeric_limits<double>::infinity());
  EXPECT_EQ(GroupPositions(actual, {"b"}).position_size(), 0);
}

}  // namespace
}  // namespace execution
}  // namespace automanip
