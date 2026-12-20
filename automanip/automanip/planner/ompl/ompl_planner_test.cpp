/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/planner/ompl/ompl_planner.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <filesystem>
#include <limits>

#include "automanip/planner/ompl/ompl_interface.hpp"
#include "automanip/planner/ompl/persistent_roadmap.hpp"
#include "automanip/plugin_ids.hpp"

#include "automanip/model/error_codes.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/motion/scene/simple_planning_scene.hpp"
#include "gtest/gtest.h"

namespace automanip {
namespace planner {
namespace {

class RoadmapTest : public testing::Test {
 protected:
  void SetUp() override {
    auto pattern =
        (std::filesystem::temp_directory_path() / "automanip-roadmap-XXXXXX")
            .string();
    ASSERT_NE(::mkdtemp(pattern.data()), nullptr);
    directory = pattern;
    file.path = (directory / "arm.roadmap").string();
  }

  void TearDown() override {
    if (directory.empty()) return;
    std::filesystem::remove(file.path);
    std::filesystem::remove(directory / "ompl.conf");
    EXPECT_TRUE(std::filesystem::remove(directory));
  }

  std::filesystem::path directory;
  RoadmapFile file{"", "LazyPRM", "arm", {"x", "y"}};
  PersistentRoadmap graph{{{-0.8, 0.012345678901234567}, {0.8, 0}}, {{0, 1}}};
  std::string error;
};

TEST_F(RoadmapTest, FileRoundTripPreservesGeometryAndRejectsWrongChart) {
  PersistentRoadmap restored;
  ASSERT_TRUE(file.Load(&restored, &error)) << error;
  EXPECT_TRUE(restored.vertices.empty());
  ASSERT_TRUE(file.Store(graph, &error)) << error;
  ASSERT_TRUE(file.Load(&restored, &error)) << error;
  EXPECT_EQ(restored.vertices, graph.vertices);
  EXPECT_EQ(restored.edges, graph.edges);
  std::swap(file.joints[0], file.joints[1]);
  EXPECT_FALSE(file.Load(&restored, &error));
  EXPECT_NE(error.find("Incompatible"), std::string::npos);
  EXPECT_EQ(restored.vertices, graph.vertices);
}

TEST_F(RoadmapTest, InvalidReplacementAndTruncatedInputCannotEraseGraph) {
  ASSERT_TRUE(file.Store(graph, &error)) << error;
  auto bad = graph;
  bad.edges.emplace_back(1, 2);
  EXPECT_FALSE(file.Store(bad, &error));
  PersistentRoadmap restored;
  ASSERT_TRUE(file.Load(&restored, &error)) << error;
  EXPECT_EQ(restored.edges, graph.edges);
  std::filesystem::resize_file(file.path,
                               std::filesystem::file_size(file.path) - 3);
  EXPECT_FALSE(file.Load(&restored, &error));
  EXPECT_EQ(restored.vertices, graph.vertices);
  EXPECT_EQ(restored.edges, graph.edges);
}

TEST_F(RoadmapTest, OnlySingleAttemptLazyVariantsCanOwnPersistentFiles) {
  const auto conf = (directory / "ompl.conf").string();
  std::ofstream(conf) << "arm[Cached] LazyPRMstar 1 1 0.001 0.01 0 0.1 "
                      << file.path << '\n';
  std::vector<OmplPlannerConfig> configs;
  ASSERT_TRUE(LoadOmplPlannerConfigsFile(conf, &configs, &error)) << error;
  ASSERT_EQ(configs.size(), 1u);
  auto c = configs.front();
  EXPECT_EQ(c.roadmap_path, file.path);
  c.planner_id = "PRM";
  EXPECT_FALSE(ValidOmplConfig(c));
  c.planner_id = "LazyPRM";
  c.max_attempts = 2;
  EXPECT_FALSE(ValidOmplConfig(c));
  c.max_attempts = 1;
  c.roadmap_path = "relative.roadmap";
  EXPECT_FALSE(ValidOmplConfig(c));
}

TEST_F(RoadmapTest, SuccessfulNewQueryRetainsPreviousMilestones) {
  ASSERT_TRUE(file.Store(graph, &error)) << error;
  auto config = std::make_shared<OmplPlannerConfig>();
  config->planner_id = file.planner;
  config->max_attempts = 1;
  config->roadmap_path = file.path;
  MotionPlanRequest req;
  req.ompl_config = config;
  req.scene = std::make_shared<scene::SimplePlanningScene>();
  req.pb.set_group(file.group);
  req.pb.set_planning_time(0.25);
  SetJointState(req.pb.mutable_start_state(), file.joints, {-0.1, 0});
  SetJointState(req.pb.mutable_goal_state(), file.joints, {0.1, 0});
  OmplPlanner planner;
  ASSERT_TRUE(planner.Init(file.planner));
  const auto result = planner.Plan(req);
  ASSERT_TRUE(result.success()) << result.error();
  PersistentRoadmap restored;
  ASSERT_TRUE(file.Load(&restored, &error)) << error;
  EXPECT_GT(restored.vertices.size(), graph.vertices.size());
  for (const auto& q : graph.vertices)
    EXPECT_NE(std::find(restored.vertices.begin(), restored.vertices.end(), q),
              restored.vertices.end());
}

TEST_F(RoadmapTest, NewObstacleInvalidatesCachedEdgeWithoutReplacingFile) {
  class Barrier : public scene::SimplePlanningScene {
   public:
    bool IsStateValid(
        const automsgs::msgs::sensor_msgs::JointState& q) const override {
      return std::abs(q.position(0)) > 0.25;
    }
  };
  ASSERT_TRUE(file.Store(graph, &error)) << error;
  auto config = std::make_shared<OmplPlannerConfig>();
  config->planner_id = file.planner;
  config->max_attempts = 1;
  config->roadmap_path = file.path;
  MotionPlanRequest req;
  req.ompl_config = config;
  req.scene = std::make_shared<Barrier>();
  req.pb.set_group(file.group);
  req.pb.set_planning_time(0.1);
  SetJointState(req.pb.mutable_start_state(), file.joints, {-1, 0});
  SetJointState(req.pb.mutable_goal_state(), file.joints, {1, 0});
  OmplPlanner planner;
  ASSERT_TRUE(planner.Init(file.planner));
  const auto result = planner.Plan(req);
  EXPECT_FALSE(result.success());
  EXPECT_FALSE(result.has_trajectory());
  EXPECT_NE(result.error().find("no exact solution"), std::string::npos)
      << result.error();
  PersistentRoadmap restored;
  ASSERT_TRUE(file.Load(&restored, &error)) << error;
  EXPECT_EQ(restored.vertices, graph.vertices);
  EXPECT_EQ(restored.edges, graph.edges);
}

TEST(OmplPlannerTest, RoadmapVariantsAreDistinctAndUnknownIdsFail) {
  for (const auto* id : {"PRM", "PRMstar", "LazyPRM", "LazyPRMstar"}) {
    EXPECT_EQ(CanonicalOmplPlanner(id), id);
    EXPECT_EQ(ResolvePluginAlias(id), "OmplInterfacePlanner");
  }
  OmplPlanner planner;
  EXPECT_FALSE(planner.Init("UnknownPRM"));
  ASSERT_TRUE(planner.Init("ompl"));
  MotionPlanRequest request;
  request.pb.set_planner_id("UnknownRRT");
  EXPECT_FALSE(planner.Plan(request).success());
}

TEST(OmplPlannerTest, NamedClearanceConfigRequiresSceneAndOptimizingPlanner) {
  const auto file = std::filesystem::path(__FILE__)
                        .parent_path()
                        .parent_path()
                        .parent_path() /
                    "conf" / "ompl_planning.conf";
  OmplInterface api;
  ASSERT_TRUE(api.Init("ompl", file.string()));
  MotionPlanRequest request;
  request.pb.set_group("arm");
  request.pb.set_planner_id("arm[RRTstarClearance]");
  SetJointState(request.pb.mutable_start_state(), {"x", "y"}, {0., 0.});
  SetJointState(request.pb.mutable_goal_state(), {"x", "y"}, {0.2, 0.});
  const auto result = api.Plan(request);
  EXPECT_FALSE(result.success());
  EXPECT_NE(result.error().find("planning scene"), std::string::npos);
  request.pb.set_group("other_arm");
  const auto mismatch = api.Plan(request);
  EXPECT_FALSE(mismatch.success());
  EXPECT_NE(mismatch.error().find("configuration"), std::string::npos);
  OmplPlannerConfig c;
  c.planner_id = "RRTConnect";
  c.clearance_weight = 1;
  EXPECT_FALSE(ValidOmplConfig(c));
  c.planner_id = "PRMstar";
  EXPECT_TRUE(ValidOmplConfig(c));
  c.clearance_distance = 0;
  EXPECT_FALSE(ValidOmplConfig(c));
}

TEST(OmplPlannerTest, ProximityPenaltyIsBoundedAndVanishesOutsideMargin) {
  EXPECT_DOUBLE_EQ(ClearancePenalty(-0.1, 0.1), 1);
  EXPECT_DOUBLE_EQ(ClearancePenalty(0.05, 0.1), 0.25);
  EXPECT_DOUBLE_EQ(ClearancePenalty(0.1, 0.1), 0);
  EXPECT_DOUBLE_EQ(ClearancePenalty(1, 0.1), 0);
  EXPECT_TRUE(std::isinf(
      ClearancePenalty(std::numeric_limits<double>::quiet_NaN(), 0.1)));
}

TEST(OmplPlannerTest, ContextPreservesSmallerRequestBudgetAndCustomWeights) {
  class Capture : public common::PlannerInterface {
   public:
    bool Init(const std::string&) override {
      ADD_FAILURE() << "Solving must not reinitialize the shared planner";
      return false;
    }
    proto::MotionPlanResponse Plan(const MotionPlanRequest& req) override {
      EXPECT_DOUBLE_EQ(req.pb.planning_time(), 0.025);
      EXPECT_EQ(req.pb.max_attempts(), 1);
      EXPECT_EQ(req.pb.planner_id(), "LazyPRMstar");
      EXPECT_NE(req.ompl_config, nullptr);
      if (req.ompl_config)
        EXPECT_DOUBLE_EQ(req.ompl_config->clearance_weight, 3);
      proto::MotionPlanResponse response;
      response.set_success(true);
      return response;
    }
  };
  ModelBasedPlanningContext context;
  context.SetPlanner(std::make_shared<Capture>());
  context.SetConfig({"arm[custom]", "LazyPRMstar", 2, 3, 0.001, 0.01, 3, 0.2});
  MotionPlanRequest request;
  request.pb.set_planning_time(0.025);
  request.pb.set_max_attempts(1);
  request.pb.set_planner_id("arm[custom]");
  EXPECT_TRUE(context.Solve(request).success());
  EXPECT_EQ(request.pb.planner_id(), "arm[custom]");
  EXPECT_EQ(request.ompl_config, nullptr);
}

TEST(OmplPlannerTest, CancellationDiscardsEvenAnUnobstructedGoal) {
  OmplPlanner planner;
  ASSERT_TRUE(planner.Init("RRTConnect"));
  MotionPlanRequest request;
  SetJointState(request.pb.mutable_start_state(), {"x", "y"}, {0, 0});
  SetJointState(request.pb.mutable_goal_state(), {"x", "y"}, {0.2, 0});
  request.scene = std::make_shared<scene::SimplePlanningScene>();
  request.stop_requested = [] { return true; };
  for (int attempts : {1, 3}) {
    request.pb.set_max_attempts(attempts);
    const auto result = planner.Plan(request);
    EXPECT_EQ(result.error_code(), ErrorCode::PREEMPTED);
    EXPECT_FALSE(result.has_trajectory());
  }
}

TEST(OmplPlannerTest, PlansJointSpace) {
  OmplPlanner planner;
  ASSERT_TRUE(planner.Init("ompl"));

  MotionPlanRequest req;
  SetJointState(req.pb.mutable_start_state(), {"j1", "j2"}, {0.0, 0.0});
  SetJointState(req.pb.mutable_goal_state(), {"j2", "j1"}, {-0.3, 0.4});
  req.pb.set_planning_time(1.0);
  req.scene = std::make_shared<scene::SimplePlanningScene>();

  const auto resp = planner.Plan(req);
  ASSERT_TRUE(resp.success()) << resp.error();
  ASSERT_GE(resp.trajectory().points_size(), 2);
  const auto& last =
      resp.trajectory().points(resp.trajectory().points_size() - 1);
  EXPECT_NEAR(last.positions(0), 0.4, req.pb.goal_joint_tolerance());
  EXPECT_NEAR(last.positions(1), -0.3, req.pb.goal_joint_tolerance());
}

TEST(OmplPlannerTest, ValidStartInsideConstraintBandIsNotTheGoal) {
  OmplPlanner planner;
  ASSERT_TRUE(planner.Init("RRTConnect"));
  MotionPlanRequest req;
  SetJointState(req.pb.mutable_start_state(), {"j1", "j2"}, {0, 0});
  SetJointState(req.pb.mutable_goal_state(), {"j1", "j2"}, {0.5, 0});
  req.pb.set_max_attempts(1);
  auto* band = req.pb.add_joint_constraints();
  band->set_joint_name("j1");
  band->set_tolerance_above(1);
  band->set_tolerance_below(1);
  req.scene = std::make_shared<scene::SimplePlanningScene>();
  const auto result = planner.Plan(req);
  ASSERT_TRUE(result.success()) << result.error();
  const auto& path = result.trajectory();
  ASSERT_GT(path.points_size(), 1);
  EXPECT_NEAR(path.points(path.points_size() - 1).positions(0), 0.5,
              req.pb.goal_joint_tolerance());
}

TEST(OmplPlannerTest, DisconnectedGoalCannotReturnAnApproximatePath) {
  class Barrier : public scene::SimplePlanningScene {
   public:
    bool IsStateValid(
        const automsgs::msgs::sensor_msgs::JointState& q) const override {
      return std::abs(q.position(0)) > 0.25;
    }
  };
  OmplPlanner planner;
  ASSERT_TRUE(planner.Init("RRTConnect"));
  MotionPlanRequest req;
  SetJointState(req.pb.mutable_start_state(), {"j1", "j2"}, {-1, 0});
  SetJointState(req.pb.mutable_goal_state(), {"j1", "j2"}, {1, 0});
  req.pb.set_max_attempts(1);
  req.pb.set_planning_time(0.05);
  req.scene = std::make_shared<Barrier>();
  const auto result = planner.Plan(req);
  EXPECT_FALSE(result.success());
  EXPECT_FALSE(result.has_trajectory());
}

}  // namespace
}  // namespace planner
}  // namespace automanip
