// Copyright 2026 The Openbot Authors
#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <vector>

#include "automanip/common/planner_interface.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/motion/scene/simple_planning_scene.hpp"
#include "automanip/pipeline/motion_plan_request.hpp"
#include "automanip/plugin_ids.hpp"
#include "gtest/gtest.h"

namespace automanip {
namespace planner {
namespace {

// Report timings via GoogleTest XML. Only correctness gates the test.
TEST(PlanningBenchmark, PilzPtpFreeSpace) {
  RegisterManipulationPlugins();
  auto planner = CreatePlugin<common::PlannerInterface>("pilz_ptp");
  ASSERT_TRUE(planner);
  ASSERT_TRUE(planner->Init("pilz_ptp"));
  MotionPlanRequest request;
  request.scene = std::make_shared<scene::SimplePlanningScene>();
  request.pb.set_group("arm");
  const std::vector<std::string> names{"j1", "j2", "j3", "j4", "j5", "j6"};
  SetJointState(request.pb.mutable_start_state(), names, {0, 0, 0, 0, 0, 0});
  SetJointState(request.pb.mutable_goal_state(), names,
                {1, -0.5, 0.4, 0.2, -0.1, 0});
  constexpr int trials = 20;
  std::vector<double> latency;
  double length = 0;
  double duration = 0;
  int successes = 0;
  for (int i = 0; i < trials; ++i) {
    const auto start = std::chrono::steady_clock::now();
    const auto result = planner->Plan(request);
    latency.push_back(std::chrono::duration<double, std::micro>(
                          std::chrono::steady_clock::now() - start)
                          .count());
    EXPECT_TRUE(result.success()) << result.error();
    if (!result.success()) continue;
    const auto& path = result.trajectory();
    ASSERT_GE(path.points_size(), 2);
    for (int k = 0; k < path.points_size(); ++k) {
      ASSERT_EQ(path.points(k).positions_size(), 6);
      if (!k) continue;
      EXPECT_GT(GetTrajectoryPointTimeSeconds(path, k),
                GetTrajectoryPointTimeSeconds(path, k - 1));
      double squared = 0;
      for (int j = 0; j < 6; ++j) {
        const double delta =
            path.points(k).positions(j) - path.points(k - 1).positions(j);
        squared += delta * delta;
      }
      length += std::sqrt(squared);
    }
    const int last = path.points_size() - 1;
    for (int j = 0; j < 6; ++j) {
      EXPECT_NEAR(path.points(0).positions(j), 0, 1e-9);
      EXPECT_NEAR(path.points(last).positions(j),
                  request.pb.goal_state().position(j), 1e-9);
    }
    duration += GetTrajectoryPointTimeSeconds(path, last);
    ++successes;
  }
  std::sort(latency.begin(), latency.end());
  RecordProperty("trials", trials);
  RecordProperty("successes", successes);
  RecordProperty("p50_us", std::to_string(latency[trials / 2 - 1]));
  RecordProperty("p95_us", std::to_string(latency[trials * 95 / 100 - 1]));
  ASSERT_GT(successes, 0);
  RecordProperty("mean_duration_s", std::to_string(duration / successes));
  RecordProperty("mean_joint_length", std::to_string(length / successes));
  EXPECT_NEAR(length / successes, std::sqrt(1.46), 1e-8);
}

}  // namespace
}  // namespace planner
}  // namespace automanip
