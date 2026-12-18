// Copyright 2026 The Openbot Authors
#include "automanip/planner/cartesian/cartesian_planner.hpp"

#include <cmath>
#include <limits>
#include <utility>

#include "automanip/common/kinematics_interface.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/motion/kinematics/validated_ik.hpp"
#include "automanip/motion/kinematics/pose_interpolation.hpp"
#include "automanip/planner/cartesian/cartesian_interpolator.hpp"
#include "automanip/motion/scene/simple_planning_scene.hpp"
#include "automanip/pipeline/motion_plan_message_conversion.hpp"
#include "automanip/pipeline/time_parameterization.hpp"
#include "gtest/gtest.h"

namespace automanip {
namespace planner {
namespace {
using State = automsgs::msgs::sensor_msgs::JointState;
using Pose = automsgs::msgs::geometry_msgs::Pose;

Pose Target(double x, double angle = 0) {
  Pose pose;
  SetPose(&pose, x, 0, 0, 0, 0, std::sin(angle / 2), std::cos(angle / 2));
  return pose;
}

// A sliding base and a continuous wrist give an exact FK/IK oracle.
class SlideWrist : public common::KinematicsInterface {
 public:
  bool Init(const std::string&, const std::string&,
            const std::string&) override {
    return true;
  }
  bool GetPositionFK(const State& q, Pose* pose) const override {
    *pose = Target(q.position(0), q.position(1));
    return true;
  }
  ErrorCode GetPositionIK(const Pose& pose, const State& seed,
                          const common::InverseKinematicsOptions&,
                          State* out) const override {
    const double x = pose.position().x();
    if (x > reach) return ErrorCode::NO_INVERSE_KINEMATICS_SOLUTION;
    seeds.push_back(seed.position(0));
    const auto& q = pose.orientation();
    const double angle = std::atan2(2 * q.z() * q.w(), 1 - 2 * q.z() * q.z());
    SetJointState(out, {"wrist", "slide"}, {angle, x + bias});
    return ErrorCode::SUCCESS;
  }
  mutable std::vector<double> seeds;
  double reach = 2.0;
  double bias = 0.0;
};

// Exact inverse for a nonlinear slide and wrist. Joint interpolation
// matches both endpoints but deviates from Cartesian interpolation.
class NonlinearArm : public SlideWrist {
 public:
  bool GetPositionFK(const State& q, Pose* pose) const override {
    *pose =
        Target(q.position(0) * q.position(0), q.position(1) * q.position(1));
    return true;
  }
  ErrorCode GetPositionIK(const Pose& pose, const State&,
                          const common::InverseKinematicsOptions&,
                          State* out) const override {
    const auto& q = pose.orientation();
    SetJointState(out, {"slide", "wrist"},
                  {std::sqrt(pose.position().x()),
                   std::sqrt(2 * std::atan2(q.z(), q.w()))});
    return ErrorCode::SUCCESS;
  }
};

class Arm : public model::RobotModel {
 public:
  Arm() : joints_(2) {
    joints_[0].set_name("slide");
    joints_[0].set_type("prismatic");
    auto* limits = joints_[0].mutable_limits();
    limits->set_max_velocity(0.4);
    limits->set_max_acceleration(1.0);
    limits->set_has_jerk_limits(true);
    limits->set_max_jerk(3.0);
    joints_[1].set_name("wrist");
    joints_[1].set_type("continuous");
  }
  bool Load(const std::string&, const std::string&) override { return true; }
  std::vector<std::string> GetJointNames(const std::string&) const override {
    return {"slide", "wrist"};
  }
  const std::vector<model::JointModel>& Joints() const override {
    return joints_;
  }
  const model::JointModelGroup* GetJointModelGroup(
      const std::string&) const override {
    return nullptr;
  }
  const model::JointLimits* GetJointLimits(
      const std::string& name) const override {
    return name == "slide" ? &joints_[0].limits() : nullptr;
  }

 private:
  std::vector<model::JointModel> joints_;
};

class Wall : public scene::SimplePlanningScene {
 public:
  bool IsStateValid(const State& state) const override {
    return std::abs(state.position(0) - 0.015) > 1e-6;
  }
};

// Both wrist configurations reach the same tool pose. A new seed is
// necessary to leave the positive branch.
class RedundantArm : public SlideWrist {
 public:
  bool GetPositionFK(const State& q, Pose* pose) const override {
    *pose = Target(q.position(0));
    return true;
  }

  ErrorCode GetPositionIK(const Pose& pose, const State& seed,
                          const common::InverseKinematicsOptions& options,
                          State* out) const override {
    EXPECT_EQ(options.max_attempts(), 1);
    EXPECT_GT(options.timeout(), 0);
    seeds.push_back(seed.position(1));
    const double wrist = seed.position(1) == 0 ? first : alternate;
    SetJointState(out, {"wrist", "slide"}, {wrist, pose.position().x()});
    return ErrorCode::SUCCESS;
  }

  double first = 0.6;
  double alternate = -0.1;
};

// Both branches reach x=0.1, but only the bent wrist can reach the
// second sample without exceeding the 0.35 rad jump limit.
class ForkedArm : public RedundantArm {
 public:
  ErrorCode GetPositionIK(const Pose& pose, const State& seed,
                          const common::InverseKinematicsOptions&,
                          State* out) const override {
    seeds.push_back(seed.position(1));
    const double x = pose.position().x();
    const double wrist = x > 0.15 ? 0.55 : (seed.position(1) == 0 ? 0.3 : 0);
    SetJointState(out, {"wrist", "slide"}, {wrist, x});
    return ErrorCode::SUCCESS;
  }
};

class ElbowObstacle : public scene::SimplePlanningScene {
 public:
  bool IsStateValid(const State& state) const override {
    return state.position(1) <= 0.2;
  }
};

class CartesianTest : public testing::Test {
 protected:
  void SetUp() override {
    request.kinematics = kin;
    request.model = std::make_shared<Arm>();
    request.scene = std::make_shared<scene::SimplePlanningScene>();
    SetJointState(request.pb.mutable_start_state(), {"slide", "wrist"}, {0, 0});
    request.pb.mutable_cartesian_options()->set_max_step(0.13);
  }
  CartesianPlanner planner;
  MotionPlanRequest request;
  std::shared_ptr<SlideWrist> kin = std::make_shared<SlideWrist>();
};

TEST_F(CartesianTest, NumericJacobianCrossesQuaternionHemisphereContinuously) {
  auto q = request.pb.start_state();
  q.set_position(1, std::acos(-1.0));
  Eigen::MatrixXd jacobian;
  ASSERT_TRUE(kin->GetJacobian(q, &jacobian));
  Eigen::MatrixXd expected = Eigen::MatrixXd::Zero(6, 2);
  expected(0, 0) = 1;
  expected(5, 1) = 1;
  EXPECT_TRUE(jacobian.isApprox(expected, 1e-8));
  q.set_name(1, "slide");
  EXPECT_FALSE(kin->GetJacobian(q, &jacobian));
  EXPECT_TRUE(jacobian.isApprox(expected, 1e-8));
}

TEST(CartesianInterpolation, QuarterTurnFractionMaintainsAngularSpeed) {
  const auto goal = Target(1, 2.4);
  const auto pose = kinematics::InterpolatePose(Target(0), goal, 0.25);
  EXPECT_NEAR(pose.position().x(), 0.25, 1e-10);
  EXPECT_NEAR(pose.orientation().z(), std::sin(0.3), 1e-10);
  EXPECT_NEAR(pose.orientation().w(), std::cos(0.3), 1e-10);
}

TEST_F(CartesianTest, ThirdRankedBranchCanRescueBlockedTransition) {
  class ThreeBranches : public RedundantArm {
   public:
    ErrorCode GetPositionIK(const Pose& pose, const State&,
                            const common::InverseKinematicsOptions&,
                            State* out) const override {
      const double x = pose.position().x();
      const double wrist = x < 0.15 ? 0.15 * (calls++ % 3) : 0.6;
      SetJointState(out, {"slide", "wrist"}, {x, wrist});
      return ErrorCode::SUCCESS;
    }
    mutable int calls = 0;
  };
  request.kinematics = std::make_shared<ThreeBranches>();
  request.pb.set_max_attempts(3);
  request.pb.mutable_cartesian_options()->set_revolute_jump_threshold(0.35);
  *request.pb.add_cartesian_waypoints() = Target(0.1);
  *request.pb.mutable_goal_pose() = Target(0.2);
  const auto result = CartesianInterpolator::Compute(request);
  ASSERT_TRUE(result.success()) << result.error();
  ASSERT_EQ(result.trajectory().points_size(), 3);
  EXPECT_NEAR(result.trajectory().points(1).positions(1), 0.3, 1e-10);
  EXPECT_NEAR(result.trajectory().points(2).positions(1), 0.6, 1e-10);
  EXPECT_DOUBLE_EQ(result.cartesian_fraction(), 1);
}

TEST_F(CartesianTest, BacktrackingReplacesPreviousWaypointAndItsJumpDistance) {
  auto solver = std::make_shared<ForkedArm>();
  request.kinematics = solver;
  request.pb.set_max_attempts(3);
  *request.pb.add_cartesian_waypoints() = Target(0.1);
  *request.pb.mutable_goal_pose() = Target(0.2);
  auto* options = request.pb.mutable_cartesian_options();
  options->set_revolute_jump_threshold(0.35);
  // A stale first distance of 0.1 would falsely reject the second step.
  options->set_jump_threshold(1.1);
  const auto result = planner.Plan(request);
  ASSERT_TRUE(result.success()) << result.error();
  ASSERT_EQ(result.trajectory().points_size(), 3);
  EXPECT_DOUBLE_EQ(result.trajectory().points(0).positions(1), 0);
  EXPECT_DOUBLE_EQ(result.trajectory().points(1).positions(1), 0.3);
  EXPECT_DOUBLE_EQ(result.trajectory().points(2).positions(1), 0.55);
  EXPECT_DOUBLE_EQ(result.cartesian_fraction(), 1);
  ASSERT_EQ(solver->seeds.size(), 9u);
  EXPECT_DOUBLE_EQ(solver->seeds[3], 0);
  EXPECT_DOUBLE_EQ(solver->seeds[6], 0.3);
}

TEST_F(CartesianTest, BacktrackingCannotBypassAnIntermediateCollision) {
  class WristBarrier : public scene::SimplePlanningScene {
   public:
    bool IsStateValid(const State& state) const override {
      const double wrist = state.position(1);
      return wrist < 0.4 || wrist > 0.45;
    }
  };
  request.scene = std::make_shared<WristBarrier>();
  request.kinematics = std::make_shared<ForkedArm>();
  request.pb.set_max_attempts(2);
  request.pb.mutable_cartesian_options()->set_revolute_jump_threshold(0.35);
  *request.pb.mutable_goal_pose() = Target(0.2);
  const auto result = planner.Plan(request);
  EXPECT_FALSE(result.success());
  EXPECT_EQ(result.error_code(), ErrorCode::INVALID_MOTION_PLAN);
  EXPECT_DOUBLE_EQ(result.cartesian_fraction(), 0.5);
  EXPECT_FALSE(result.has_trajectory());
}

TEST_F(CartesianTest, RejectedAndDuplicateSolutionsCannotBecomeAlternates) {
  request.kinematics = std::make_shared<ForkedArm>();
  request.scene = std::make_shared<ElbowObstacle>();
  request.pb.set_max_attempts(3);
  State best, alternate;
  alternate = request.pb.start_state();
  ASSERT_EQ(
      kinematics::SearchValidIK(request, Target(0.1), request.pb.start_state(),
                                0.05, &best, {}, &alternate),
      ErrorCode::SUCCESS);
  EXPECT_DOUBLE_EQ(best.position(1), 0);
  EXPECT_EQ(alternate.position_size(), 0);
}

TEST_F(CartesianTest, ValidBranchesPreferShorterMotionRegardlessOfOrder) {
  auto solver = std::make_shared<RedundantArm>();
  request.kinematics = solver;
  request.pb.set_max_attempts(2);
  *request.pb.mutable_goal_pose() = Target(0.1);
  for (int i = 0; i < 2; ++i) {
    const auto result = planner.Plan(request);
    ASSERT_TRUE(result.success()) << result.error();
    ASSERT_EQ(result.trajectory().points_size(), 2);
    EXPECT_DOUBLE_EQ(result.trajectory().points(1).positions(1), -0.1);
    std::swap(solver->first, solver->alternate);
  }
}

TEST_F(CartesianTest, JointSpeedCapChangesPreferredIKBranch) {
  // A rack and pinion converts wrist rotation into 0.5 m/rad of travel.
  class CoupledArm : public SlideWrist {
   public:
    bool GetPositionFK(const State& q, Pose* pose) const override {
      *pose = Target(q.position(0) + 0.5 * q.position(1));
      return true;
    }
    ErrorCode GetPositionIK(const Pose& pose, const State& seed,
                            const common::InverseKinematicsOptions&,
                            State* out) const override {
      const double x = pose.position().x();
      const double slide = seed.position(1) == 0 ? x : 0;
      SetJointState(out, {"slide", "wrist"}, {slide, 2 * (x - slide)});
      return ErrorCode::SUCCESS;
    }
  };
  request.kinematics = std::make_shared<CoupledArm>();
  request.pb.set_max_attempts(2);
  request.pb.set_max_velocity(1.0);
  State output;
  // Slide takes 0.25 s at its model limit, wrist takes 0.2 s.
  ASSERT_EQ(kinematics::SearchValidIK(request, Target(0.1),
                                      request.pb.start_state(), 0.05, &output),
            ErrorCode::SUCCESS);
  EXPECT_DOUBLE_EQ(output.position(1), 0.2);
  request.pb.set_max_velocity(0.4);
  ASSERT_EQ(kinematics::SearchValidIK(request, Target(0.1),
                                      request.pb.start_state(), 0.05, &output),
            ErrorCode::SUCCESS);
  EXPECT_DOUBLE_EQ(output.position(0), 0.1);
}

TEST_F(CartesianTest, EqualTravelKeepsFirstUnlessClearanceImproves) {
  class WristClearance : public scene::SimplePlanningScene {
   public:
    DistanceInfo DistanceRobotWorld(const State& state) const override {
      DistanceInfo info;
      info.set_distance(0.2 - state.position(1));
      return info;
    }
  };
  auto solver = std::make_shared<RedundantArm>();
  solver->first = 0.1;
  request.kinematics = solver;
  request.pb.set_max_attempts(2);
  State output;
  ASSERT_EQ(kinematics::SearchValidIK(request, Target(0.1),
                                      request.pb.start_state(), 0.05, &output),
            ErrorCode::SUCCESS);
  EXPECT_DOUBLE_EQ(output.position(1), 0.1);
  request.scene = std::make_shared<WristClearance>();
  ASSERT_EQ(kinematics::SearchValidIK(request, Target(0.1),
                                      request.pb.start_state(), 0.05, &output),
            ErrorCode::SUCCESS);
  EXPECT_DOUBLE_EQ(output.position(1), -0.1);
}

TEST_F(CartesianTest, RelativeJumpUsesSelectedBranchOnly) {
  auto solver = std::make_shared<RedundantArm>();
  solver->first = 0;
  solver->alternate = 0.6;
  request.kinematics = solver;
  request.pb.set_max_attempts(2);
  request.pb.mutable_cartesian_options()->set_jump_threshold(1.5);
  // The selected steps are 0.01, 0.01 and 0.1. Including the unused wrist
  // motion in each step would mask the last jump.
  *request.pb.add_cartesian_waypoints() = Target(0.01);
  *request.pb.add_cartesian_waypoints() = Target(0.02);
  *request.pb.mutable_goal_pose() = Target(0.12);
  const auto result = planner.Plan(request);
  EXPECT_FALSE(result.success());
  EXPECT_EQ(result.error_code(), ErrorCode::INVALID_MOTION_PLAN);
  EXPECT_DOUBLE_EQ(result.cartesian_fraction(), 2.0 / 3);
  EXPECT_FALSE(result.has_trajectory());
}

TEST_F(CartesianTest, UnrankedSearchStopsOnFirstValidSolution) {
  RedundantArm solver;
  common::InverseKinematicsOptions options;
  options.set_max_attempts(2);
  State output;
  ASSERT_EQ(solver.SearchPositionIK(Target(0.1), request.pb.start_state(),
                                    options, &output),
            ErrorCode::SUCCESS);
  EXPECT_EQ(solver.seeds.size(), 1u);
  EXPECT_DOUBLE_EQ(output.position(1), 0.6);
}

TEST_F(CartesianTest, CollidingFirstIKRetriesFromADifferentSeed) {
  auto solver = std::make_shared<RedundantArm>();
  request.kinematics = solver;
  request.scene = std::make_shared<ElbowObstacle>();
  request.pb.set_max_attempts(2);
  *request.pb.mutable_goal_pose() = Target(0.1);
  const auto result = planner.Plan(request);
  ASSERT_TRUE(result.success()) << result.error();
  ASSERT_EQ(solver->seeds.size(), 2u);
  EXPECT_NE(solver->seeds.front(), solver->seeds.back());
  ASSERT_EQ(result.trajectory().points_size(), 2);
  EXPECT_NEAR(result.trajectory().points(1).positions(1), -0.1, 1e-10);
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(1), 0);
}

TEST_F(CartesianTest, DiscontinuousFirstIKCanBeReplacedByAShorterStep) {
  request.kinematics = std::make_shared<RedundantArm>();
  request.pb.mutable_cartesian_options()->set_revolute_jump_threshold(0.2);
  *request.pb.mutable_goal_pose() = Target(0.1);
  const auto result = planner.Plan(request);
  ASSERT_TRUE(result.success()) << result.error();
  ASSERT_EQ(result.trajectory().points_size(), 2);
  EXPECT_NEAR(result.trajectory().points(1).positions(1), -0.1, 1e-10);
}

TEST_F(CartesianTest, RejectedBranchCannotOverwriteCallerState) {
  request.kinematics = std::make_shared<RedundantArm>();
  request.scene = std::make_shared<ElbowObstacle>();
  request.pb.set_max_attempts(1);
  State output;
  SetJointState(&output, {"slide", "wrist"}, {0.2, 0.1});
  const auto before = output.SerializeAsString();
  EXPECT_EQ(kinematics::SearchValidIK(request, Target(0.1),
                                      request.pb.start_state(), 0.05, &output),
            ErrorCode::GOAL_IN_COLLISION);
  EXPECT_EQ(output.SerializeAsString(), before);
}

TEST_F(CartesianTest, ConsistencyBoundsUseOriginalSeedAndJointOrder) {
  RedundantArm solver;
  common::InverseKinematicsOptions options;
  options.set_timeout(0.05);
  options.set_max_attempts(2);
  options.add_consistency_limits(0.5);
  options.add_consistency_limits(0.15);
  State output;
  ASSERT_EQ(solver.SearchPositionIK(Target(0.1), request.pb.start_state(),
                                    options, &output),
            ErrorCode::SUCCESS);
  ASSERT_EQ(output.name_size(), 2);
  EXPECT_EQ(output.name(1), "wrist");
  EXPECT_DOUBLE_EQ(output.position(1), -0.1);
  options.mutable_consistency_limits()->RemoveLast();
  EXPECT_EQ(solver.SearchPositionIK(Target(0.1), request.pb.start_state(),
                                    options, &output),
            ErrorCode::INVALID_GOAL_CONSTRAINTS);
  EXPECT_EQ(solver.seeds.size(), 2u);
}

TEST_F(CartesianTest, JointLimitsFollowOutputOrderAndBothScalingFactors) {
  request.pb.set_velocity_scale(0.5);
  request.pb.set_acceleration_scale(0.25);
  State state;
  SetJointState(&state, {"wrist", "slide"}, {0.0, 0.0});
  automsgs::msgs::trajectory_msgs::JointTrajectory path;
  AddTrajectoryPoint(&path, state, 0.0);
  trajectory::TimeParameterizationOptions options;
  ASSERT_TRUE(trajectory::ResolveTimingOptions(request, path, &options));
  ASSERT_EQ(options.max_velocity_vector_size(), 2);
  ASSERT_EQ(options.max_acceleration_vector_size(), 2);
  ASSERT_EQ(options.max_jerk_vector_size(), 2);
  EXPECT_DOUBLE_EQ(options.max_velocity_vector(0), 0.5);
  EXPECT_DOUBLE_EQ(options.max_velocity_vector(1), 0.2);
  EXPECT_DOUBLE_EQ(options.max_acceleration_vector(0), 0.5);
  EXPECT_DOUBLE_EQ(options.max_acceleration_vector(1), 0.25);
  EXPECT_DOUBLE_EQ(options.max_jerk_vector(1), 3.0);
  request.pb.set_max_velocity(0.1);
  ASSERT_TRUE(trajectory::ResolveTimingOptions(request, path, &options));
  EXPECT_DOUBLE_EQ(options.max_velocity_vector(1), 0.05);
  request.pb.set_acceleration_scale(1.5);
  EXPECT_FALSE(trajectory::ResolveTimingOptions(request, path, &options));
}

TEST_F(CartesianTest, ExactStepMultipleIncludesAnAdditionalInterval) {
  request.pb.mutable_cartesian_options()->set_max_step(0.125);
  *request.pb.mutable_goal_pose() = Target(0.25);
  const auto result = planner.Plan(request);
  ASSERT_TRUE(result.success()) << result.error();
  ASSERT_EQ(result.trajectory().points_size(), 4);
  EXPECT_DOUBLE_EQ(result.trajectory().points(1).positions(0), 0.25 / 3);
}

TEST_F(CartesianTest, CurvedJointInterpolationIsRefinedUntilMidpointsFit) {
  request.kinematics = std::make_shared<NonlinearArm>();
  request.pb.set_max_attempts(1);
  auto* options = request.pb.mutable_cartesian_options();
  options->set_max_rotation_step(0.2);
  for (int axis : {0, 1}) {
    *request.pb.mutable_goal_pose() = axis == 0 ? Target(0.1) : Target(0, 0.1);
    const double tolerance = axis == 0 ? 0.001 : 0.01;
    const auto result = planner.Plan(request);
    ASSERT_TRUE(result.success()) << result.error();
    const auto& path = result.trajectory();
    ASSERT_GT(path.points_size(), 2);
    for (int i = 1; i < path.points_size(); ++i) {
      const double a = path.points(i - 1).positions(axis);
      const double b = path.points(i).positions(axis);
      const double mid = 0.5 * (a + b);
      EXPECT_LE(std::abs(mid * mid - 0.5 * (a * a + b * b)), tolerance + 1e-12);
    }
    EXPECT_NEAR(path.points(path.points_size() - 1).positions(axis),
                std::sqrt(0.1), 1e-10);
    EXPECT_DOUBLE_EQ(result.cartesian_fraction(), 1);
  }
}

TEST_F(CartesianTest, ResolutionLimitRejectsUnresolvedCurvature) {
  request.kinematics = std::make_shared<NonlinearArm>();
  *request.pb.mutable_goal_pose() = Target(0.1);
  auto* options = request.pb.mutable_cartesian_options();
  options->set_max_resolution(0.75);
  const auto result = planner.Plan(request);
  EXPECT_EQ(result.error_code(), ErrorCode::INVALID_MOTION_PLAN);
  EXPECT_FALSE(result.has_trajectory());
  EXPECT_DOUBLE_EQ(result.cartesian_fraction(), 0);
  options->set_translational_precision(0.03);
  const auto relaxed = planner.Plan(request);
  ASSERT_TRUE(relaxed.success()) << relaxed.error();
  EXPECT_EQ(relaxed.trajectory().points_size(), 2);
  options->set_max_resolution(1.1);
  EXPECT_EQ(planner.Plan(request).error_code(),
            ErrorCode::INVALID_GOAL_CONSTRAINTS);
}

TEST_F(CartesianTest, ReversalVisitsIntermediateGoalAndSeedsFromLastSolution) {
  request.pb.set_max_attempts(2);
  *request.pb.add_cartesian_waypoints() = Target(0.25);
  *request.pb.mutable_goal_pose() = Target(0.125);
  auto result = planner.Plan(request);
  ASSERT_TRUE(result.success()) << result.error();
  EXPECT_EQ(result.cartesian_fraction(), 1);
  ASSERT_EQ(result.trajectory().points_size(), 4);
  EXPECT_EQ(result.trajectory().points(2).positions(0), 0.25);
  EXPECT_EQ(result.trajectory().points(3).positions(0), 0.125);
  ASSERT_EQ(kin->seeds.size(), 6u);
  EXPECT_DOUBLE_EQ(kin->seeds[0], 0);
  EXPECT_DOUBLE_EQ(kin->seeds[2], 0.125);
  EXPECT_DOUBLE_EQ(kin->seeds[4], 0.25);
  trajectory::TimeParameterizationOptions options;
  options.set_max_velocity(1);
  options.set_max_acceleration(2);
  ASSERT_TRUE(trajectory::ApplyTimeOptimalTrajectoryGeneration(
      result.mutable_trajectory(), options));
  for (int i = 1; i < result.trajectory().points_size(); ++i)
    EXPECT_GT(GetTrajectoryPointTimeSeconds(result.trajectory(), i),
              GetTrajectoryPointTimeSeconds(result.trajectory(), i - 1));
}

TEST_F(CartesianTest, RotationAloneUsesShortArcAcrossWristWrap) {
  request.pb.mutable_start_state()->set_position(1, 3.1);
  *request.pb.add_cartesian_waypoints() = Target(0, -3.1);
  auto* options = request.pb.mutable_cartesian_options();
  options->set_max_rotation_step(0.03);
  options->set_revolute_jump_threshold(0.03);
  const auto result = planner.Plan(request);
  ASSERT_TRUE(result.success()) << result.error();
  ASSERT_EQ(result.trajectory().points_size(), 4);
  EXPECT_NEAR(result.trajectory().points(3).positions(1),
              2 * std::acos(-1.0) - 3.1, 1e-9);
}

TEST_F(CartesianTest, PartialIKReportsFractionWithoutExecutableTrajectory) {
  *request.pb.add_cartesian_waypoints() = Target(0.125);
  *request.pb.add_cartesian_waypoints() = Target(0.375);
  kin->reach = 0.25;
  const auto result = planner.Plan(request);
  EXPECT_FALSE(result.success());
  EXPECT_EQ(result.error_code(), ErrorCode::NO_INVERSE_KINEMATICS_SOLUTION);
  EXPECT_DOUBLE_EQ(result.cartesian_fraction(), 0.75);
  EXPECT_FALSE(result.has_trajectory());
}

TEST_F(CartesianTest, MidEdgeObstacleBlocksFreeEndpoints) {
  request.scene = std::make_shared<Wall>();
  *request.pb.add_cartesian_waypoints() = Target(0.03);
  const auto result = planner.Plan(request);
  EXPECT_FALSE(result.success());
  EXPECT_EQ(result.error_code(), ErrorCode::INVALID_MOTION_PLAN);
  EXPECT_EQ(result.cartesian_fraction(), 0);
  EXPECT_FALSE(result.has_trajectory());
}

TEST_F(CartesianTest, LinearAndAngularThresholdsHaveSeparateUnits) {
  *request.pb.mutable_goal_pose() = Target(0.1);
  auto* options = request.pb.mutable_cartesian_options();
  options->set_revolute_jump_threshold(0.01);
  EXPECT_TRUE(planner.Plan(request).success());
  options->set_prismatic_jump_threshold(0.05);
  EXPECT_EQ(planner.Plan(request).error_code(), ErrorCode::INVALID_MOTION_PLAN);
}

TEST_F(CartesianTest, RelativeJumpSumsIndividualJointTravel) {
  // L1 distances are 0.04 and 0.03. Euclidean distances would mask the jump.
  *request.pb.add_cartesian_waypoints() = Target(0.02, 0.02);
  *request.pb.mutable_goal_pose() = Target(0.05, 0.02);
  request.pb.mutable_cartesian_options()->set_jump_threshold(1.1);
  const auto result = planner.Plan(request);
  EXPECT_EQ(result.error_code(), ErrorCode::INVALID_MOTION_PLAN);
  EXPECT_DOUBLE_EQ(result.cartesian_fraction(), 0);
  EXPECT_FALSE(result.has_trajectory());
}

TEST_F(CartesianTest, RelativeJumpDiscardsSuffixAtFirstOutlier) {
  for (double x : {0.01, 0.02, 0.12})
    *request.pb.add_cartesian_waypoints() = Target(x);
  request.pb.mutable_cartesian_options()->set_jump_threshold(2.0);
  const auto result = planner.Plan(request);
  EXPECT_FALSE(result.success());
  EXPECT_NEAR(result.cartesian_fraction(), 2.0 / 3, 1e-10);
  EXPECT_FALSE(result.has_trajectory());
}

TEST_F(CartesianTest, InvalidSampleBudgetFailsBeforeIK) {
  *request.pb.mutable_goal_pose() = Target(1);
  for (double step : {-1.0, 1e-12, std::numeric_limits<double>::quiet_NaN()}) {
    request.pb.mutable_cartesian_options()->set_max_step(step);
    EXPECT_FALSE(planner.Plan(request).success());
  }
  EXPECT_TRUE(kin->seeds.empty());
}

TEST_F(CartesianTest, FalsePositiveIKFailsForwardCheck) {
  kin->bias = 0.02;
  *request.pb.mutable_goal_pose() = Target(0.05);
  EXPECT_EQ(planner.Plan(request).error_code(),
            ErrorCode::NO_INVERSE_KINEMATICS_SOLUTION);
}

TEST_F(CartesianTest, IntermediateJointConstraintCannotBeBypassed) {
  auto* constraint = request.pb.add_joint_constraints();
  constraint->set_joint_name("slide");
  constraint->set_tolerance_above(0.1);
  *request.pb.add_cartesian_waypoints() = Target(0.125);
  *request.pb.mutable_goal_pose() = Target(0);
  EXPECT_FALSE(planner.Plan(request).success());
}

TEST_F(CartesianTest, PathOptionsAndFailureFractionSurviveWireConversion) {
  *request.pb.add_cartesian_waypoints() = Target(0.25);
  request.pb.mutable_cartesian_options()->set_jump_threshold(3);
  auto* precision = request.pb.mutable_cartesian_options();
  precision->set_translational_precision(0.0001);
  precision->set_rotational_precision(0.002);
  precision->set_max_resolution(0.00001);
  const auto copy = FromMessage(ToMessage(request));
  EXPECT_EQ(copy.pb.cartesian_options().SerializeAsString(),
            precision->SerializeAsString());
  EXPECT_EQ(copy.pb.cartesian_options().max_step(), 0.13);
  EXPECT_EQ(copy.pb.cartesian_options().jump_threshold(), 3);
  EXPECT_EQ(copy.pb.cartesian_waypoints_size(), 1);
  kin->reach = 0.125;
  const auto result = FromMessage(ToMessage(planner.Plan(request)));
  EXPECT_DOUBLE_EQ(result.cartesian_fraction(), 0.5);
  EXPECT_FALSE(result.success());
}

}  // namespace
}  // namespace planner
}  // namespace automanip
