// Copyright 2026 The Openbot Authors
#include "automanip/utils/trajectory_optimize.hpp"

#include <cmath>
#include <initializer_list>
#include <memory>
#include <vector>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/simple_robot_model.hpp"
#include "automanip/motion/kinematics/null_kinematics.hpp"
#include "automanip/motion/scene/simple_planning_scene.hpp"
#include "automanip/motion/scene/collision_object_helpers.hpp"
#include "automanip/planner/chomp/voxel_distance_field.hpp"
#include "automanip/planner/pilz/pilz_ptp_planner.hpp"
#include "automanip/planner/stomp/stomp_rollout.hpp"
#include "gtest/gtest.h"

namespace automanip {
namespace utils {
namespace {

planner::MotionPlanRequest JointRequest() {
  planner::MotionPlanRequest request;
  SetJointState(request.pb.mutable_start_state(), {"a", "b"}, {0, 1});
  SetJointState(request.pb.mutable_goal_state(), {"b", "a"}, {0, 1});
  return request;
}

planner::stomp::Path ScalarPath(std::initializer_list<double> positions) {
  planner::stomp::Path path;
  path.add_joint_names("a");
  for (double q : positions) path.add_points()->add_positions(q);
  return path;
}

TEST(TrajectoryOptimization, CancellationStopsBothSolversBeforeRecovery) {
  auto request = JointRequest();
  request.stop_requested = [] { return true; };
  for (const auto& response :
       {PlanOptimized(request, planner::ChompParams{}),
        PlanOptimized(request, planner::StompParams{})}) {
    EXPECT_EQ(response.error_code(), proto::PREEMPTED);
    EXPECT_FALSE(response.success());
    EXPECT_FALSE(response.has_trajectory());
  }
}

TEST(TrajectoryOptimization,
     ChompRecoveryRespectsAttemptCapAndPreservesSymmetry) {
  class Barrier : public scene::SimplePlanningScene {
   public:
    bool IsPathValidDense(const planner::stomp::Path& path,
                          int) const override {
      // The initial linear seed is blocked. Easing at the ends opens the path.
      return path.points(1).positions(0) < 0.25 - 1e-8;
    }
  };
  auto request = JointRequest();
  request.scene = std::make_shared<Barrier>();
  planner::ChompParams params;
  params.num_timesteps = 5;
  params.trajectory_initialization_method = "linear";
  params.max_iterations = 1;
  params.learning_rate = 0;
  params.enable_failure_recovery = true;
  params.max_recovery_attempts = 1;
  request.pb.set_max_attempts(1);
  const auto blocked = PlanOptimized(request, params);
  EXPECT_EQ(blocked.error_code(), proto::PLANNING_FAILED);
  EXPECT_FALSE(blocked.has_trajectory());
  request.pb.set_max_attempts(2);
  const auto recovered = PlanOptimized(request, params);
  ASSERT_TRUE(recovered.success()) << recovered.error();
  EXPECT_LT(recovered.trajectory().points(1).positions(0), 0.25);
  for (const auto& point : recovered.trajectory().points())
    EXPECT_NEAR(point.positions(0) + point.positions(1), 1, 1e-10);
  EXPECT_DOUBLE_EQ(params.learning_rate, 0);
}

TEST(TrajectoryOptimization, StompRetriesExploreFreshNoiseOnlyOnEnabledAxes) {
  class Blocked : public scene::SimplePlanningScene {
   public:
    bool IsStateValid(
        const automsgs::msgs::sensor_msgs::JointState&) const override {
      return true;
    }
    bool IsPathValidDense(const planner::stomp::Path& path,
                          int) const override {
      EXPECT_DOUBLE_EQ(path.points(1).positions(0), 0.5);
      const double b = path.points(1).positions(1);
      if (b != 0.5) candidates.push_back(b);
      return false;
    }
    mutable std::vector<double> candidates;
  };
  auto request = JointRequest();
  auto scene = std::make_shared<Blocked>();
  request.scene = scene;
  planner::StompParams params;
  params.num_timesteps = 3;
  params.num_iterations = 1;
  params.num_rollouts = params.max_rollouts = 1;
  params.noise_stddev_per_joint = {0, 0.05};
  params.enable_failure_recovery = true;
  params.max_recovery_attempts = 1;
  request.pb.set_max_attempts(1);
  EXPECT_FALSE(PlanOptimized(request, params).success());
  const auto first = scene->candidates;
  ASSERT_FALSE(first.empty());
  scene->candidates.clear();
  request.pb.set_max_attempts(2);
  const auto result = PlanOptimized(request, params);
  EXPECT_EQ(result.error_code(), proto::PLANNING_FAILED);
  EXPECT_FALSE(result.has_trajectory());
  ASSERT_GT(scene->candidates.size(), first.size());
  EXPECT_EQ(scene->candidates.front(), first.front());
  EXPECT_NE(scene->candidates[first.size()], first.front());
}

TEST(TrajectoryOptimization, OneShotCancellationDuringValidationDiscardsPath) {
  class CancelOnCheck : public scene::SimplePlanningScene {
   public:
    bool IsPathValidDense(const planner::stomp::Path&, int) const override {
      ++checks;
      return true;
    }
    mutable int checks = 0;
  };
  for (bool chomp : {true, false}) {
    auto request = JointRequest();
    auto scene = std::make_shared<CancelOnCheck>();
    request.scene = scene;
    bool sent = false;
    request.stop_requested = [&] {
      if (!scene->checks || sent) return false;
      sent = true;
      return true;
    };
    const auto result = chomp ? PlanOptimized(request, planner::ChompParams{})
                              : PlanOptimized(request, planner::StompParams{});
    EXPECT_TRUE(sent);
    EXPECT_EQ(scene->checks, 1);
    EXPECT_EQ(result.error_code(), proto::PREEMPTED);
    EXPECT_FALSE(result.has_trajectory());
  }
}

TEST(ChompGradient, RemovesTangentialMotionAndIncludesNormalCurvature) {
  const auto gradient =
      ChompObstacleGradient(Eigen::Vector3d(2, 0, 0), Eigen::Vector3d(3, 4, 0),
                            0.5, Eigen::Vector3d(7, 3, 1));
  EXPECT_TRUE(gradient.isApprox(Eigen::Vector3d(0, 5, 2), 1e-12));
  const auto stationary =
      ChompObstacleGradient(Eigen::Vector3d::Zero(), Eigen::Vector3d::Ones(), 1,
                            Eigen::Vector3d::UnitY());
  EXPECT_TRUE(stationary.isApprox(Eigen::Vector3d::UnitY()));
}

TEST(ChompDistance, OccupancyDistanceIsSymmetricAcrossMixedSignDiagonals) {
  scene::SimplePlanningScene world;
  world.SetOccupiedPoints({{0, 0, 0}}, 0.01);
  planner::VoxelDistanceField field;
  field.Build(&world, 0.05, 0.3, 0.5);
  EXPECT_LT(field.Distance(0, 0, 0), 0);
  for (double x : {-0.1, 0.1})
    for (double y : {-0.05, 0.05})
      EXPECT_NEAR(field.Distance(x, y, 0), 0.05 * (std::sqrt(5.0) - 0.5), 1e-7);
}

TEST(ChompDistance, RotatedThinBoxUsesNearestFaceAndRespectsAllowedContacts) {
  scene::SimplePlanningScene world;
  auto box = scene::MakeBoxObject("wall", 0, 0, 0, 2, 0.2, 1);
  auto* orientation = box.mutable_primitive_poses(0)->mutable_orientation();
  orientation->set_w(std::sqrt(0.5));
  orientation->set_z(std::sqrt(0.5));
  world.AddCollisionObject(box);
  planner::VoxelDistanceField field;
  field.Build(&world);
  ASSERT_FALSE(field.empty());
  EXPECT_NEAR(field.Distance(0, 0.3, 0), -0.1, 1e-12);
  EXPECT_NEAR(field.Distance(0.15, 0, 0), 0.05, 1e-12);
  double x, y, z;
  field.Gradient(0.15, 0, 0, &x, &y, &z);
  EXPECT_NEAR(x, 1, 1e-9);
  EXPECT_NEAR(y, 0, 1e-9);
  world.SetAllowedCollision("finger", "wall", true);
  EXPECT_GT(field.Distance(0, 0, 0, &world, "finger"), 0);
  EXPECT_LT(field.Distance(0, 0, 0, &world, "arm"), 0);
}

TEST(TrajectoryOptimization, NamedReferencePreservesBendAndDropsOldVelocities) {
  auto request = JointRequest();
  auto* seed = request.pb.mutable_reference_trajectory();
  seed->add_joint_names("b");
  seed->add_joint_names("a");
  for (double a : {0.0, 0.4, 1.0}) {
    auto* point = seed->add_points();
    point->add_positions(a == 0.4 ? 0.9 : 1 - a);
    point->add_positions(a);
    point->add_velocities(5);
    point->add_velocities(-5);
  }
  planner::ChompParams chomp;
  chomp.trajectory_initialization_method = "fillTrajectory";
  chomp.learning_rate = 0;
  planner::StompParams stomp;
  stomp.noise_stddev_per_joint = {0, 0};
  for (const auto& result :
       {PlanOptimized(request, chomp), PlanOptimized(request, stomp)}) {
    ASSERT_TRUE(result.success()) << result.error();
    const auto& path = result.trajectory();
    ASSERT_EQ(path.points_size(), 3);
    EXPECT_EQ(path.joint_names(0), "a");
    EXPECT_DOUBLE_EQ(path.points(1).positions(0), 0.4);
    EXPECT_DOUBLE_EQ(path.points(1).positions(1), 0.9);
    EXPECT_EQ(path.points(1).velocities_size(), 0);
  }
  seed->mutable_points(2)->set_positions(0, 0.5);
  for (const auto& result :
       {PlanOptimized(request, chomp), PlanOptimized(request, stomp)}) {
    EXPECT_EQ(result.error_code(), proto::INVALID_MOTION_PLAN);
    EXPECT_FALSE(result.has_trajectory());
  }
}

TEST(TrajectoryOptimization,
     InvalidParametersNeverFallBackToLinearOrScalarNoise) {
  planner::ChompParams chomp;
  chomp.trajectory_initialization_method = "fillTrajectory";
  EXPECT_EQ(PlanOptimized(JointRequest(), chomp).error_code(),
            proto::INVALID_GOAL_CONSTRAINTS);
  chomp.trajectory_initialization_method = "linear";
  chomp.use_pseudo_inverse = true;
  chomp.pseudo_inverse_ridge_factor = 0;
  EXPECT_EQ(PlanOptimized(JointRequest(), chomp).error_code(),
            proto::INVALID_GOAL_CONSTRAINTS);
  planner::StompParams stomp;
  stomp.noise_stddev_per_joint = {0.1};
  EXPECT_EQ(PlanOptimized(JointRequest(), stomp).error_code(),
            proto::INVALID_GOAL_CONSTRAINTS);
  stomp.noise_stddev_per_joint.clear();
  stomp.delta_t = 0;
  EXPECT_EQ(PlanOptimized(JointRequest(), stomp).error_code(),
            proto::INVALID_GOAL_CONSTRAINTS);
}

TEST(StompRollout, EqualTotalEffortDoesNotCoupleIndependentJointUpdates) {
  auto reference = ScalarPath({0, 0, 0});
  reference.add_joint_names("b");
  for (auto& point : *reference.mutable_points()) point.add_positions(0);
  planner::StompParams params;
  params.delta_t = 0.5;
  params.control_cost_weight = 1;
  std::vector<planner::stomp::Rollout> rollouts(2);
  for (int j = 0; j < 2; ++j) {
    auto& r = rollouts[j];
    r.path = reference;
    r.path.mutable_points(1)->set_positions(j, 1);
    r.costs = planner::stomp::LocalCosts(JointRequest(), r.path, params,
                                         &r.joint_costs);
    EXPECT_DOUBLE_EQ(r.costs.sum(), 64);
    EXPECT_DOUBLE_EQ(r.joint_costs(1, j), 64);
    EXPECT_DOUBLE_EQ(r.joint_costs(1, 1 - j), 0);
  }
  const auto update = planner::stomp::WeightedUpdate(reference, rollouts, 10);
  ASSERT_EQ(update.rows(), 3);
  EXPECT_LT(update.row(1).norm(), 0.001);
  rollouts[0].costs.resize(1);
  EXPECT_EQ(planner::stomp::WeightedUpdate(reference, rollouts, 10).size(), 0);
}

TEST(StompRollout, SamplesThinObstaclesBetweenQuarterEdgeChecks) {
  class ThinBarrier : public scene::SimplePlanningScene {
   public:
    bool IsStateValid(
        const automsgs::msgs::sensor_msgs::JointState& state) const override {
      return std::abs(state.position(0) - 0.125) > 1e-8;
    }
  };
  planner::MotionPlanRequest request;
  request.scene = std::make_shared<ThinBarrier>();
  planner::StompParams params;
  const auto costs =
      planner::stomp::LocalCosts(request, ScalarPath({0, 1, 2}), params);
  EXPECT_NEAR(costs.sum(), params.collision_penalty, 1e-10);
}

TEST(StompRollout, NoiseIsCorrelatedAndCannotMoveEndpoints) {
  const auto factor = planner::stomp::NoiseTransform(9);
  ASSERT_EQ(factor.rows(), 9);
  const Eigen::MatrixXd covariance = factor * factor.transpose();
  EXPECT_TRUE(covariance.row(0).isZero());
  EXPECT_TRUE(covariance.row(8).isZero());
  EXPECT_NEAR(covariance.diagonal().maxCoeff(), 1.0, 1e-10);
  EXPECT_GT(covariance(4, 5), covariance(4, 7));
  EXPECT_GT(covariance(4, 5), 0);
}

TEST(StompRollout, PaddedControlMetricPreservesBoundaryTerms) {
  const auto matrix = planner::stomp::SmoothingMatrix(3);
  ASSERT_EQ(matrix.rows(), 3);
  ASSERT_EQ(matrix.cols(), 3);
  // The padded five-point stencil has autocorrelation (1414, -992, 316)
  // up to a common scale for this three-step path.
  Eigen::Matrix3d metric;
  metric << 1414, -992, 316, -992, 1414, -992, 316, -992, 1414;
  const Eigen::Matrix3d product = metric * matrix;
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(matrix(i, i), 1.0 / 3, 1e-12);
    for (int j = 0; j < 3; ++j) {
      if (i != j) EXPECT_NEAR(product(i, j), 0, 1e-9);
    }
  }
  EXPECT_GT(matrix(0, 1), 0);
  EXPECT_NEAR(matrix(0, 1), matrix(2, 1), 1e-12);
}

TEST(StompRollout, OverlappingAndClippedWindowsPreserveBothPenalties) {
  Eigen::VectorXd first = Eigen::VectorXd::Zero(9);
  Eigen::VectorXd second = Eigen::VectorXd::Zero(9);
  first[0] = 3;
  second[3] = 5;
  const auto left = planner::stomp::SpreadPenalties(first);
  const auto right = planner::stomp::SpreadPenalties(second);
  const auto together = planner::stomp::SpreadPenalties(first + second);
  EXPECT_NEAR(left.sum(), 3, 1e-12);
  EXPECT_NEAR(together.sum(), 8, 1e-12);
  EXPECT_TRUE(together.isApprox(left + right, 1e-12));
  EXPECT_GT(together[2], right[2]);
  EXPECT_DOUBLE_EQ(together[8], 0);
}

TEST(StompRollout, ControlCostIsNotSpreadLikeACollision) {
  planner::MotionPlanRequest request;
  planner::StompParams params;
  params.control_cost_weight = 2;
  const auto costs =
      planner::stomp::LocalCosts(request, ScalarPath({0, 1, 2, 1, 0}), params);
  EXPECT_DOUBLE_EQ(costs[2], 8);
  EXPECT_DOUBLE_EQ(costs.sum(), 8);
}

TEST(StompRollout, QuarterEdgeCollisionSpreadsAcrossTheViolationWindow) {
  class Barrier : public scene::SimplePlanningScene {
   public:
    bool IsStateValid(
        const automsgs::msgs::sensor_msgs::JointState& state) const override {
      return state.position(0) != 1.25;
    }
  };
  planner::MotionPlanRequest request;
  request.scene = std::make_shared<Barrier>();
  planner::StompParams params;
  params.collision_penalty = 8;
  const auto costs =
      planner::stomp::LocalCosts(request, ScalarPath({0, 1, 2, 3}), params);
  ASSERT_EQ(costs.size(), 4);
  EXPECT_NEAR(costs.sum(), 8, 1e-12);
  EXPECT_GT(costs[0], 0);
  EXPECT_LT(costs[0], costs[1]);
  EXPECT_NEAR(costs[1], costs[2], 1e-12);
  EXPECT_NEAR(costs[0], costs[3], 1e-12);
}

TEST(StompRollout, EqualTotalCostCanFavorOppositeDirectionsAtDifferentSteps) {
  const auto reference = ScalarPath({0, 0, 0, 0});
  std::vector<planner::stomp::Rollout> paths{
      {ScalarPath({0, 1, 1, 0}), Eigen::Vector4d(0, 0, 1, 0)},
      {ScalarPath({0, -1, -1, 0}), Eigen::Vector4d(0, 1, 0, 0)}};
  const auto update = planner::stomp::WeightedUpdate(reference, paths, 10);
  EXPECT_DOUBLE_EQ(update(0, 0), 0);
  EXPECT_GT(update(1, 0), 0.99);
  EXPECT_LT(update(2, 0), -0.99);
  EXPECT_DOUBLE_EQ(update(3, 0), 0);
}

TEST(StompRollout, RetainedPathIsRebasedOnTheNewReference) {
  planner::StompParams params;
  params.num_rollouts = 2;
  params.max_rollouts = 3;
  std::vector<planner::stomp::Rollout> paths{
      {ScalarPath({0, -1, 0}), Eigen::Vector3d(0, 8, 0)},
      {ScalarPath({0, 1, 0}), Eigen::Vector3d(0, 2, 0)}};
  planner::stomp::RetainHistory(params, &paths);
  ASSERT_EQ(paths.size(), 1u);
  const auto update =
      planner::stomp::WeightedUpdate(ScalarPath({0, 0.75, 0}), paths, 10);
  EXPECT_DOUBLE_EQ(update(1, 0), 0.25);
  params.max_rollouts = params.num_rollouts;
  planner::stomp::RetainHistory(params, &paths);
  EXPECT_TRUE(paths.empty());
}

TEST(StompRollout, CartesianConstraintBetweenValidWaypointsBlocksPublication) {
  class CurvedArm : public kinematics::NullKinematics {
   public:
    bool GetPositionFK(
        const automsgs::msgs::sensor_msgs::JointState& state,
        automsgs::msgs::geometry_msgs::Pose* pose) const override {
      const double q = state.position(0);
      // All three seed waypoints have x=0. Their interpolants leave the band.
      SetPose(pose, q * (q - 0.5) * (q - 1), 0, 0, 0, 0, 0, 1);
      return true;
    }
  };
  auto request = JointRequest();
  request.kinematics = std::make_shared<CurvedArm>();
  request.pb.add_position_constraints()->set_tolerance(0.01);
  planner::StompParams params;
  params.num_timesteps = 3;
  params.noise_stddev = 0;
  params.enable_failure_recovery = false;
  const auto result = PlanOptimized(request, params);
  EXPECT_EQ(result.error_code(), proto::PLANNING_FAILED);
  EXPECT_FALSE(result.has_trajectory());
}

TEST(StompRollout, InvalidCountsNeverReachSampling) {
  planner::StompParams params;
  params.num_rollouts = -1;
  EXPECT_EQ(PlanOptimized(JointRequest(), params).error_code(),
            proto::INVALID_GOAL_CONSTRAINTS);
  params.num_rollouts = 10;
  params.max_rollouts = 5;
  EXPECT_EQ(PlanOptimized(JointRequest(), params).error_code(),
            proto::INVALID_GOAL_CONSTRAINTS);
}

TEST(TrajectoryOptimize, StompRetainsTheFeasibleStraightSeed) {
  const auto request = JointRequest();
  planner::StompParams stomp;
  stomp.num_timesteps = 5;
  stomp.num_iterations = 2;
  const auto result = PlanOptimized(request, stomp);
  ASSERT_TRUE(result.success()) << result.error();
  const auto& path = result.trajectory();
  ASSERT_EQ(path.points_size(), 5);
  EXPECT_EQ(path.joint_names(0), "a");
  EXPECT_EQ(path.joint_names(1), "b");
  for (int i = 0; i < 5; ++i) {
    EXPECT_DOUBLE_EQ(path.points(i).positions(0), 0.25 * i);
    EXPECT_DOUBLE_EQ(path.points(i).positions(1), 1 - 0.25 * i);
  }
  EXPECT_EQ(request.pb.goal_state().name(0), "b");
}

TEST(TrajectoryOptimize, ChompAccelerationCostEasesMotionAtBothEnds) {
  const auto request = JointRequest();
  planner::ChompParams params;
  params.num_timesteps = 5;
  params.max_iterations = 2;
  params.filter_update = false;
  params.trajectory_initialization_method = "linear";
  const auto result = PlanOptimized(request, params);
  ASSERT_TRUE(result.success()) << result.error();
  const auto& path = result.trajectory();
  ASSERT_EQ(path.points_size(), 5);
  EXPECT_EQ(path.joint_names(0), "a");
  EXPECT_DOUBLE_EQ(path.points(0).positions(0), 0);
  EXPECT_DOUBLE_EQ(path.points(4).positions(0), 1);
  EXPECT_LT(path.points(1).positions(0), 0.25);
  EXPECT_GT(path.points(3).positions(0), 0.75);
  for (const auto& point : path.points())
    EXPECT_NEAR(point.positions(0) + point.positions(1), 1.0, 1e-10);
  EXPECT_EQ(request.pb.goal_state().name(0), "b");
}

TEST(TrajectoryOptimize, OptimizersTakeShortArcOnlyForContinuousJoints) {
  class Arm : public model::SimpleRobotModel {
   public:
    Arm() : joints(2) {
      joints[0].set_name("a");
      joints[0].set_type("continuous");
      joints[1].set_name("b");
      joints[1].set_type("revolute");
    }
    const std::vector<model::JointModel>& Joints() const override {
      return joints;
    }
    std::vector<model::JointModel> joints;
  };
  auto request = JointRequest();
  request.model = std::make_shared<Arm>();
  SetJointState(request.pb.mutable_start_state(), {"a", "b"}, {3.1, 3.1});
  SetJointState(request.pb.mutable_goal_state(), {"b", "a"}, {-3.1, -3.1});
  planner::ChompParams chomp;
  planner::StompParams stomp;
  chomp.num_timesteps = stomp.num_timesteps = 5;
  chomp.max_iterations = stomp.num_iterations = 2;
  for (const auto& result :
       {PlanOptimized(request, chomp), PlanOptimized(request, stomp)}) {
    ASSERT_TRUE(result.success()) << result.error();
    const auto& path = result.trajectory();
    ASSERT_EQ(path.points_size(), 5);
    EXPECT_NEAR(path.points(2).positions(0), std::acos(-1.0), 1e-9);
    EXPECT_NEAR(path.points(2).positions(1), 0, 1e-9);
    EXPECT_DOUBLE_EQ(path.points(4).positions(1), -3.1);
  }

  // A joint goal region across the wrap must select the same continuous
  // branch. The omitted revolute joint keeps its initial position.
  request.pb.clear_goal_state();
  auto* goal = request.pb.add_goal_constraints()->add_joint_constraints();
  goal->set_joint_name("a");
  goal->set_position(-3.1);
  for (const auto& result :
       {PlanOptimized(request, chomp), PlanOptimized(request, stomp)}) {
    ASSERT_TRUE(result.success()) << result.error();
    ASSERT_EQ(result.trajectory().points_size(), 5);
    const auto& end = result.trajectory().points(4);
    EXPECT_NEAR(end.positions(0), 2 * std::acos(-1.0) - 3.1, 1e-9);
    EXPECT_DOUBLE_EQ(end.positions(1), 3.1);
  }
}

TEST(TrajectoryOptimize, PtpSynchronizesAxesWithDifferentLimitingJoints) {
  class Arm : public model::SimpleRobotModel {
   public:
    Arm() {
      slow.set_max_velocity(0.25);
      gentle.set_max_acceleration(0.125);
    }
    const model::JointLimits* GetJointLimits(
        const std::string& name) const override {
      return name == "a" ? &slow : &gentle;
    }
    model::JointLimits slow, gentle;
  };
  auto request = JointRequest();
  request.model = std::make_shared<Arm>();
  planner::PilzPtpPlanner ptp;
  ASSERT_TRUE(ptp.Init("PTP"));
  const auto result = ptp.Plan(request);
  ASSERT_TRUE(result.success()) << result.error();
  const auto& path = result.trajectory();
  ASSERT_GT(path.points_size(), 2);
  EXPECT_EQ(path.joint_names(0), "a");
  EXPECT_NEAR(GetTrajectoryPointTimeSeconds(path, path.points_size() - 1), 6,
              1e-8);
  for (const auto& point : path.points())
    EXPECT_NEAR(point.positions(0) + point.positions(1), 1.0, 1e-10);
  EXPECT_DOUBLE_EQ(path.points(path.points_size() - 1).positions(0), 1);
}

TEST(TrajectoryOptimize, RejectsGoalsWithUnmatchedJointNames) {
  auto request = JointRequest();
  request.pb.mutable_goal_state()->set_name(0, "other");
  for (const auto& result : {PlanOptimized(request, planner::ChompParams{}),
                             PlanOptimized(request, planner::StompParams{})}) {
    EXPECT_EQ(result.error_code(), proto::INVALID_ROBOT_STATE);
    EXPECT_FALSE(result.has_trajectory());
  }
}

TEST(TrajectoryOptimize, RecoveryCannotBypassPathConstraints) {
  auto request = JointRequest();
  auto* band = request.pb.add_joint_constraints();
  band->set_joint_name("a");
  band->set_tolerance_above(0.25);
  planner::ChompParams chomp;
  planner::StompParams stomp;
  chomp.max_iterations = stomp.num_iterations = 1;
  chomp.enable_failure_recovery = true;
  chomp.max_recovery_attempts = stomp.max_recovery_attempts = 1;
  for (const auto& result :
       {PlanOptimized(request, chomp), PlanOptimized(request, stomp)}) {
    EXPECT_FALSE(result.success());
    EXPECT_FALSE(result.has_trajectory());
  }
}

}  // namespace
}  // namespace utils
}  // namespace automanip
