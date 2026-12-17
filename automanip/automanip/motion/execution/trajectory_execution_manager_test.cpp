// Copyright 2026 The Openbot Authors

#include "automanip/motion/execution/trajectory_execution_manager.hpp"

#include <future>
#include <limits>
#include <thread>

#include "automanip/model/joint_state_utilities.hpp"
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
  State actual;
  Trajectory path;
  TrajectoryExecutionManager manager;
  std::shared_ptr<RecordingController> controller =
      std::make_shared<RecordingController>();
};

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
