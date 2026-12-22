/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/pipeline/start_path_adapter.hpp"

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "automanip/common/kinematics_interface.hpp"
#include "automanip/common/planner_interface.hpp"
#include "automanip/constraints/constraint_samplers.hpp"
#include "automanip/model/error_codes.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/robot_model.hpp"
#include "automanip/motion/scene/simple_planning_scene.hpp"
#include "automanip/pipeline/timing_adapter.hpp"
#include "automanip/pipeline/path_constraints_adapter.hpp"
#include "automanip/pipeline/planning_pipeline.hpp"
#include "automanip/pipeline/start_state_prefix.hpp"
#include "automanip/pipeline/validate_path_adapter.hpp"
#include "gtest/gtest.h"

namespace automanip {
namespace planner {
namespace {

using State = automsgs::msgs::sensor_msgs::JointState;
using Path = automsgs::msgs::trajectory_msgs::JointTrajectory;
using Pose = automsgs::msgs::geometry_msgs::Pose;

// Prismatic joint with limits [0, 1].
class SlideModel : public model::RobotModel {
 public:
  SlideModel() : joints_(1) {
    joints_[0].set_name("slide");
    joints_[0].set_type("prismatic");
    auto* limits = joints_[0].mutable_limits();
    limits->set_has_position_limits(true);
    limits->set_min_position(0.0);
    limits->set_max_position(1.0);
  }
  bool Load(const std::string&, const std::string&) override { return true; }
  std::vector<std::string> GetJointNames(const std::string&) const override {
    return {"slide"};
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

// Continuous joint without position limits.
class WristModel : public model::RobotModel {
 public:
  WristModel() : joints_(1) {
    joints_[0].set_name("wrist");
    joints_[0].set_type("continuous");
  }
  bool Load(const std::string&, const std::string&) override { return true; }
  std::vector<std::string> GetJointNames(const std::string&) const override {
    return {"wrist"};
  }
  const std::vector<model::JointModel>& Joints() const override {
    return joints_;
  }
  const model::JointModelGroup* GetJointModelGroup(
      const std::string&) const override {
    return nullptr;
  }
  const model::JointLimits* GetJointLimits(
      const std::string&) const override {
    return nullptr;
  }

 private:
  std::vector<model::JointModel> joints_;
};

// Slide plus continuous wrist, used for joint and Cartesian projection.
class TwoJointModel : public model::RobotModel {
 public:
  TwoJointModel() : joints_(2) {
    joints_[0].set_name("slide");
    joints_[0].set_type("prismatic");
    auto* limits = joints_[0].mutable_limits();
    limits->set_has_position_limits(true);
    limits->set_min_position(0.0);
    limits->set_max_position(1.0);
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

// Occupied below @p threshold on the slide axis.
class SlideThresholdScene : public scene::SimplePlanningScene {
 public:
  explicit SlideThresholdScene(double threshold) : threshold_(threshold) {}
  bool IsStateValid(const State& state) const override {
    return state.position_size() > 0 && state.position(0) >= threshold_;
  }

 private:
  double threshold_;
};

// Valid only inside [lo, hi] on the slide axis.
class SlideBandScene : public scene::SimplePlanningScene {
 public:
  SlideBandScene(double lo, double hi) : lo_(lo), hi_(hi) {}
  bool IsStateValid(const State& state) const override {
    return state.position_size() > 0 && state.position(0) >= lo_ &&
           state.position(0) <= hi_;
  }

 private:
  double lo_;
  double hi_;
};

// Non-convex free space: valid only on [0, 0.3] or [0.7, 1].
class SlideTwoBandScene : public scene::SimplePlanningScene {
 public:
  bool IsStateValid(const State& state) const override {
    return state.position_size() > 0 &&
           (state.position(0) <= 0.3 || state.position(0) >= 0.7);
  }
};

// Valid only near +/-pi on the wrist axis, used to distinguish shortest-angle
// interpolation from raw linear interpolation across the branch cut.
class WristNearPiScene : public scene::SimplePlanningScene {
 public:
  bool IsStateValid(const State& state) const override {
    if (state.position_size() < 2) return false;
    const double pi = std::acos(-1.0);
    return std::abs(std::remainder(state.position(1), 2.0 * pi)) >= 2.5;
  }
};

// Exact FK/IK oracle: tip at (slide, 0, 0) with yaw equal to the wrist angle.
class SlideWristKinematics : public common::KinematicsInterface {
 public:
  bool Init(const std::string&, const std::string&,
            const std::string&) override {
    return true;
  }
  bool GetPositionFK(const State& q, Pose* pose) const override {
    if (!pose) return false;
    double slide = 0.0;
    double wrist = 0.0;
    if (!Resolve(q, &slide, &wrist)) return false;
    pose->mutable_position()->set_x(slide);
    pose->mutable_position()->set_y(0.0);
    pose->mutable_position()->set_z(0.0);
    pose->mutable_orientation()->set_w(std::cos(wrist / 2.0));
    pose->mutable_orientation()->set_x(0.0);
    pose->mutable_orientation()->set_y(0.0);
    pose->mutable_orientation()->set_z(std::sin(wrist / 2.0));
    return true;
  }
  ErrorCode GetPositionIK(const Pose& pose, const State&,
                          const common::InverseKinematicsOptions&,
                          State* out) const override {
    if (!out) return ErrorCode::INVALID_ROBOT_STATE;
    const double x = pose.position().x();
    if (!std::isfinite(x) || x > reach)
      return ErrorCode::NO_INVERSE_KINEMATICS_SOLUTION;
    const auto& q = pose.orientation();
    const double angle =
        std::atan2(2.0 * q.z() * q.w(), 1.0 - 2.0 * q.z() * q.z());
    SetJointState(out, {"slide", "wrist"}, {x, angle});
    return ErrorCode::SUCCESS;
  }

  double reach = 2.0;

 private:
  static bool Resolve(const State& q, double* slide, double* wrist) {
    if (q.position_size() != 2) return false;
    if (q.name_size() == 0) {
      *slide = q.position(0);
      *wrist = q.position(1);
      return std::isfinite(*slide) && std::isfinite(*wrist);
    }
    if (q.name_size() != q.position_size()) return false;
    bool has_slide = false;
    bool has_wrist = false;
    for (int i = 0; i < q.name_size(); ++i) {
      if (q.name(i) == "slide") {
        *slide = q.position(i);
        has_slide = true;
      } else if (q.name(i) == "wrist") {
        *wrist = q.position(i);
        has_wrist = true;
      }
    }
    return has_slide && has_wrist && std::isfinite(*slide) &&
           std::isfinite(*wrist);
  }
};

// Returns [repaired start, goal] so the pipeline can prepend the prefix.
class ConstraintRepairPlanner : public common::PlannerInterface {
 public:
  bool Init(const std::string&) override { return true; }
  proto::MotionPlanResponse Plan(const MotionPlanRequest& request) override {
    proto::MotionPlanResponse result;
    result.set_success(true);
    result.set_error_code(ErrorCode::SUCCESS);
    auto* path = result.mutable_trajectory();
    path->add_joint_names("slide");
    auto* first = path->add_points();
    first->add_positions(request.pb.start_state().position(0));
    SetDurationSeconds(0.0, first->mutable_time_from_start());
    auto* second = path->add_points();
    second->add_positions(0.55);
    SetDurationSeconds(1.0, second->mutable_time_from_start());
    return result;
  }
};

// Adds a single-joint constraint on @p joint with symmetric @p tolerance.
void AddJointConstraint(MotionPlanRequest* request, const std::string& joint,
                        double position, double tolerance) {
  auto* c = request->pb.add_joint_constraints();
  c->set_joint_name(joint);
  c->set_position(position);
  c->set_tolerance_above(tolerance);
  c->set_tolerance_below(tolerance);
}

// Adds a position constraint on the tip with a spherical tolerance.
void AddPositionConstraint(MotionPlanRequest* request, double x, double y,
                           double z, double tolerance) {
  auto* c = request->pb.add_position_constraints();
  c->set_link_name("tip");
  c->set_tolerance(tolerance);
  c->mutable_target()->mutable_pose()->mutable_position()->set_x(x);
  c->mutable_target()->mutable_pose()->mutable_position()->set_y(y);
  c->mutable_target()->mutable_pose()->mutable_position()->set_z(z);
  c->mutable_target()->mutable_pose()->mutable_orientation()->set_w(1.0);
}

// Adds an orientation constraint on the tip with yaw @p yaw and tolerance.
void AddYawConstraint(MotionPlanRequest* request, double yaw, double tolerance) {
  auto* c = request->pb.add_orientation_constraints();
  c->set_link_name("tip");
  c->set_tolerance(tolerance);
  auto* q = c->mutable_target()->mutable_pose()->mutable_orientation();
  q->set_w(std::cos(yaw / 2.0));
  q->set_z(std::sin(yaw / 2.0));
}

TEST(FixStartStatePathConstraints, NullRequestIsAccepted) {
  proto::MotionPlanResponse response;
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(nullptr, &response));
}

TEST(FixStartStatePathConstraints, NoConstraintsIsNoOp) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.5});
  request.pb.mutable_start_state()->add_velocity(0.3);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_TRUE(request.start_state_prefixes.empty());
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.5);
  EXPECT_EQ(request.pb.start_state().velocity_size(), 1);
}

TEST(FixStartStatePathConstraints, EmptyStartStateIsNoOp) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  AddJointConstraint(&request, "slide", 0.5, 0.1);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_TRUE(request.start_state_prefixes.empty());
  EXPECT_EQ(request.pb.start_state().position_size(), 0);
}

TEST(FixStartStatePathConstraints, SatisfiedJointConstraintIsNoOp) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.5});
  request.pb.mutable_start_state()->add_velocity(0.3);
  AddJointConstraint(&request, "slide", 0.5, 0.1);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_TRUE(request.start_state_prefixes.empty());
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.5);
  EXPECT_EQ(request.pb.start_state().velocity_size(), 1);
}

TEST(FixStartStatePathConstraints, SatisfiedCartesianConstraintIsNoOp) {
  MotionPlanRequest request;
  request.model = std::make_shared<TwoJointModel>();
  request.kinematics = std::make_shared<SlideWristKinematics>();
  SetJointState(request.pb.mutable_start_state(), {"slide", "wrist"},
                {0.5, 0.0});
  AddPositionConstraint(&request, 0.5, 0.0, 0.0, 0.1);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_TRUE(request.start_state_prefixes.empty());
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.5);
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(1), 0.0);
}

TEST(FixStartStatePathConstraints, CollidingStartIsLeftToCollisionAdapter) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  request.scene = std::make_shared<SlideThresholdScene>(0.6);
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.5});
  request.pb.mutable_start_state()->add_velocity(0.2);
  AddJointConstraint(&request, "slide", 0.8, 0.05);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_TRUE(request.start_state_prefixes.empty());
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.5);
  EXPECT_EQ(request.pb.start_state().velocity_size(), 1);
}

TEST(FixStartStatePathConstraints, ProjectsJointConstraintViolation) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.2});
  request.pb.mutable_start_state()->add_velocity(0.4);
  request.pb.mutable_start_state()->add_effort(2.0);
  AddJointConstraint(&request, "slide", 0.5, 0.05);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(request.start_state_prefixes.size(), 1u);
  EXPECT_DOUBLE_EQ(request.start_state_prefixes[0].position(0), 0.2);
  EXPECT_EQ(request.start_state_prefixes[0].velocity_size(), 0);
  EXPECT_EQ(request.start_state_prefixes[0].effort_size(), 0);
  ASSERT_EQ(request.pb.start_state().name_size(), 1);
  EXPECT_EQ(request.pb.start_state().name(0), "slide");
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.45);
  EXPECT_EQ(request.pb.start_state().velocity_size(), 0);
  EXPECT_EQ(request.pb.start_state().effort_size(), 0);
}

TEST(FixStartStatePathConstraints, ProjectsContinuousJointIntoNearestBand) {
  MotionPlanRequest request;
  request.model = std::make_shared<WristModel>();
  SetJointState(request.pb.mutable_start_state(), {"wrist"}, {5.0});
  AddJointConstraint(&request, "wrist", 0.0, 0.1);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(request.start_state_prefixes.size(), 1u);
  EXPECT_DOUBLE_EQ(request.start_state_prefixes[0].position(0), 5.0);
  // 5.0 rad is nearest to the 2*pi branch of the constraint center; the band
  // lower edge is 2*pi - 0.1.
  const double two_pi = 2.0 * std::acos(-1.0);
  EXPECT_NEAR(request.pb.start_state().position(0), two_pi - 0.1, 1e-9);
}

TEST(FixStartStatePathConstraints, ProjectsMultipleJointConstraints) {
  MotionPlanRequest request;
  request.model = std::make_shared<TwoJointModel>();
  SetJointState(request.pb.mutable_start_state(), {"slide", "wrist"},
                {0.2, 5.0});
  AddJointConstraint(&request, "slide", 0.5, 0.1);
  AddJointConstraint(&request, "wrist", 0.0, 0.1);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(request.start_state_prefixes.size(), 1u);
  ASSERT_EQ(request.start_state_prefixes[0].name_size(), 2);
  EXPECT_DOUBLE_EQ(request.start_state_prefixes[0].position(0), 0.2);
  EXPECT_DOUBLE_EQ(request.start_state_prefixes[0].position(1), 5.0);
  ASSERT_EQ(request.pb.start_state().name_size(), 2);
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.4);
  const double two_pi = 2.0 * std::acos(-1.0);
  EXPECT_NEAR(request.pb.start_state().position(1), two_pi - 0.1, 1e-9);
}

TEST(FixStartStatePathConstraints,
     BoundedConstraintBandOutsideLimitsSnapsToLimit) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.5});
  AddJointConstraint(&request, "slide", 1.5, 0.1);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(request.start_state_prefixes.size(), 1u);
  EXPECT_DOUBLE_EQ(request.start_state_prefixes[0].position(0), 0.5);
  EXPECT_NEAR(request.pb.start_state().position(0), 1.0, 1e-12);
}

TEST(FixStartStatePathConstraints, DisjointJointConstraintsPassThrough) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.5});
  request.pb.mutable_start_state()->add_velocity(0.2);
  AddJointConstraint(&request, "slide", 0.2, 0.05);
  AddJointConstraint(&request, "slide", 0.8, 0.05);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_TRUE(request.start_state_prefixes.empty());
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.5);
  EXPECT_EQ(request.pb.start_state().velocity_size(), 1);
}

TEST(FixStartStatePathConstraints, MissingConstrainedJointPassesThrough) {
  MotionPlanRequest request;
  request.model = std::make_shared<TwoJointModel>();
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.2});
  AddJointConstraint(&request, "wrist", 0.0, 0.1);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_TRUE(request.start_state_prefixes.empty());
  ASSERT_EQ(request.pb.start_state().name_size(), 1);
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.2);
}

TEST(FixStartStatePathConstraints, SatisfiedConstraintMaterializesSceneJoint) {
  auto scene = std::make_shared<scene::SimplePlanningScene>();
  State current;
  SetJointState(&current, {"slide", "wrist"}, {0.5, 0.2});
  scene->SetCurrentState(current);
  MotionPlanRequest request;
  request.model = std::make_shared<TwoJointModel>();
  request.scene = scene;
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.5});
  AddJointConstraint(&request, "wrist", 0.2, 0.05);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_TRUE(request.start_state_prefixes.empty());
  ASSERT_EQ(request.pb.start_state().name_size(), 2);
  EXPECT_EQ(request.pb.start_state().name(0), "slide");
  EXPECT_EQ(request.pb.start_state().name(1), "wrist");
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.5);
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(1), 0.2);
}

TEST(FixStartStatePathConstraints, ProjectionMaterializesMissingJoint) {
  auto scene = std::make_shared<scene::SimplePlanningScene>();
  State current;
  SetJointState(&current, {"slide", "wrist"}, {0.2, 0.0});
  scene->SetCurrentState(current);
  MotionPlanRequest request;
  request.model = std::make_shared<TwoJointModel>();
  request.scene = scene;
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.2});
  AddJointConstraint(&request, "wrist", 0.5, 0.1);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(request.start_state_prefixes.size(), 1u);
  ASSERT_EQ(request.start_state_prefixes[0].name_size(), 2);
  EXPECT_DOUBLE_EQ(request.start_state_prefixes[0].position(0), 0.2);
  EXPECT_DOUBLE_EQ(request.start_state_prefixes[0].position(1), 0.0);
  ASSERT_EQ(request.pb.start_state().name_size(), 2);
  EXPECT_EQ(request.pb.start_state().name(0), "slide");
  EXPECT_EQ(request.pb.start_state().name(1), "wrist");
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.2);
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(1), 0.4);
}

TEST(FixStartStatePathConstraints, PreservesRequestedJointOrder) {
  MotionPlanRequest request;
  request.model = std::make_shared<TwoJointModel>();
  SetJointState(request.pb.mutable_start_state(), {"wrist", "slide"},
                {0.0, 0.2});
  AddJointConstraint(&request, "slide", 0.5, 0.1);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(request.start_state_prefixes.size(), 1u);
  ASSERT_EQ(request.pb.start_state().name_size(), 2);
  EXPECT_EQ(request.pb.start_state().name(0), "wrist");
  EXPECT_EQ(request.pb.start_state().name(1), "slide");
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.0);
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(1), 0.4);
}

TEST(FixStartStatePathConstraints, NamelessGroupStartStateIsMapped) {
  MotionPlanRequest request;
  request.model = std::make_shared<TwoJointModel>();
  request.pb.set_group("arm");
  request.pb.mutable_start_state()->add_position(0.2);
  request.pb.mutable_start_state()->add_position(0.0);
  AddJointConstraint(&request, "wrist", 0.5, 0.1);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(request.start_state_prefixes.size(), 1u);
  ASSERT_EQ(request.pb.start_state().position_size(), 2);
  EXPECT_EQ(request.pb.start_state().name_size(), 0);
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.2);
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(1), 0.4);
}

TEST(FixStartStatePathConstraints, ProjectsPositionConstraintViaIK) {
  MotionPlanRequest request;
  request.model = std::make_shared<TwoJointModel>();
  request.kinematics = std::make_shared<SlideWristKinematics>();
  SetJointState(request.pb.mutable_start_state(), {"slide", "wrist"},
                {0.2, 0.0});
  AddPositionConstraint(&request, 0.8, 0.0, 0.0, 0.1);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(request.start_state_prefixes.size(), 1u);
  EXPECT_DOUBLE_EQ(request.start_state_prefixes[0].position(0), 0.2);
  EXPECT_DOUBLE_EQ(request.start_state_prefixes[0].position(1), 0.0);
  ASSERT_EQ(request.pb.start_state().name_size(), 2);
  // Projection keeps 2% headroom inside the 0.1 m tolerance: 0.8 - 0.098.
  EXPECT_NEAR(request.pb.start_state().position(0), 0.702, 1e-6);
  EXPECT_NEAR(request.pb.start_state().position(1), 0.0, 1e-6);
}

TEST(FixStartStatePathConstraints,
     RejectsProjectedStartWhenConnectingEdgeCollides) {
  MotionPlanRequest request;
  request.model = std::make_shared<TwoJointModel>();
  request.kinematics = std::make_shared<SlideWristKinematics>();
  request.scene = std::make_shared<SlideTwoBandScene>();
  SetJointState(request.pb.mutable_start_state(), {"slide", "wrist"},
                {0.2, 0.0});
  request.pb.mutable_start_state()->add_velocity(0.3);
  AddPositionConstraint(&request, 0.8, 0.0, 0.0, 0.1);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  // Both endpoints are valid (0.2 in the lower band, 0.702 in the upper band),
  // but the straight edge crosses the occupied gap (0.3, 0.7).
  EXPECT_TRUE(request.start_state_prefixes.empty());
  ASSERT_EQ(request.pb.start_state().name_size(), 2);
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.2);
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(1), 0.0);
  EXPECT_EQ(request.pb.start_state().velocity_size(), 1);
}

TEST(FixStartStatePathConstraints,
     AcceptsProjectedStartWhenConnectingEdgeIsClear) {
  MotionPlanRequest request;
  request.model = std::make_shared<TwoJointModel>();
  request.kinematics = std::make_shared<SlideWristKinematics>();
  request.scene = std::make_shared<SlideBandScene>(0.0, 1.0);
  SetJointState(request.pb.mutable_start_state(), {"slide", "wrist"},
                {0.2, 0.0});
  AddPositionConstraint(&request, 0.8, 0.0, 0.0, 0.1);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(request.start_state_prefixes.size(), 1u);
  EXPECT_DOUBLE_EQ(request.start_state_prefixes[0].position(0), 0.2);
  ASSERT_EQ(request.pb.start_state().name_size(), 2);
  EXPECT_NEAR(request.pb.start_state().position(0), 0.702, 1e-6);
}

TEST(FixStartStatePathConstraints, ConnectingEdgeUsesShortestContinuousDelta) {
  MotionPlanRequest request;
  request.model = std::make_shared<TwoJointModel>();
  request.kinematics = std::make_shared<SlideWristKinematics>();
  request.scene = std::make_shared<WristNearPiScene>();
  SetJointState(request.pb.mutable_start_state(), {"slide", "wrist"},
                {0.5, 3.0});
  AddYawConstraint(&request, -3.0, 0.05);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(request.start_state_prefixes.size(), 1u);
  EXPECT_DOUBLE_EQ(request.start_state_prefixes[0].position(1), 3.0);
  ASSERT_EQ(request.pb.start_state().name_size(), 2);
  const double repaired = request.pb.start_state().position(1);
  const double pi = std::acos(-1.0);
  // The raw difference is about -6.05 rad, but the shortest continuous path
  // crosses the +/-pi branch cut and stays near pi the whole way.
  EXPECT_LT(repaired, -3.0);
  EXPECT_NEAR(std::abs(std::remainder(repaired, 2.0 * pi)), 3.049, 1e-3);
}

TEST(FixStartStatePathConstraints, ProjectsOrientationConstraintViaIK) {
  MotionPlanRequest request;
  request.model = std::make_shared<TwoJointModel>();
  request.kinematics = std::make_shared<SlideWristKinematics>();
  SetJointState(request.pb.mutable_start_state(), {"slide", "wrist"},
                {0.5, 0.0});
  AddYawConstraint(&request, 1.0, 0.1);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(request.start_state_prefixes.size(), 1u);
  EXPECT_DOUBLE_EQ(request.start_state_prefixes[0].position(1), 0.0);
  ASSERT_EQ(request.pb.start_state().name_size(), 2);
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.5);
  // Slerp leaves 2% headroom inside the 0.1 rad tolerance: 1.0 - 0.098.
  EXPECT_NEAR(request.pb.start_state().position(1), 0.902, 1e-6);
}

TEST(FixStartStatePathConstraints, ProjectsPositionAndOrientationTogether) {
  MotionPlanRequest request;
  request.model = std::make_shared<TwoJointModel>();
  request.kinematics = std::make_shared<SlideWristKinematics>();
  SetJointState(request.pb.mutable_start_state(), {"slide", "wrist"},
                {0.2, 0.0});
  AddPositionConstraint(&request, 0.8, 0.0, 0.0, 0.1);
  AddYawConstraint(&request, 1.0, 0.1);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(request.start_state_prefixes.size(), 1u);
  ASSERT_EQ(request.pb.start_state().name_size(), 2);
  EXPECT_NEAR(request.pb.start_state().position(0), 0.702, 1e-6);
  EXPECT_NEAR(request.pb.start_state().position(1), 0.902, 1e-6);
}

TEST(FixStartStatePathConstraints, IkFailurePassesThrough) {
  auto kinematics = std::make_shared<SlideWristKinematics>();
  kinematics->reach = 0.5;
  MotionPlanRequest request;
  request.model = std::make_shared<TwoJointModel>();
  request.kinematics = kinematics;
  SetJointState(request.pb.mutable_start_state(), {"slide", "wrist"},
                {0.2, 0.0});
  request.pb.mutable_start_state()->add_velocity(0.3);
  AddPositionConstraint(&request, 0.9, 0.0, 0.0, 0.1);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_TRUE(request.start_state_prefixes.empty());
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.2);
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(1), 0.0);
  EXPECT_EQ(request.pb.start_state().velocity_size(), 1);
}

TEST(FixStartStatePathConstraints, ProjectedCollisionPassesThrough) {
  MotionPlanRequest request;
  request.model = std::make_shared<TwoJointModel>();
  request.kinematics = std::make_shared<SlideWristKinematics>();
  request.scene = std::make_shared<SlideBandScene>(0.0, 0.3);
  SetJointState(request.pb.mutable_start_state(), {"slide", "wrist"},
                {0.2, 0.0});
  AddPositionConstraint(&request, 0.5, 0.0, 0.0, 0.1);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_TRUE(request.start_state_prefixes.empty());
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.2);
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(1), 0.0);
}

TEST(FixStartStatePathConstraints, MissingKinematicsPassesThrough) {
  MotionPlanRequest request;
  request.model = std::make_shared<TwoJointModel>();
  SetJointState(request.pb.mutable_start_state(), {"slide", "wrist"},
                {0.2, 0.0});
  AddPositionConstraint(&request, 0.8, 0.0, 0.0, 0.1);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStatePathConstraintsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_TRUE(request.start_state_prefixes.empty());
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.2);
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(1), 0.0);
}

TEST(FixStartStatePathConstraints, PipelinePrependsPrefixAndRetimes) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  request.pb.set_max_velocity(1.0);
  request.pb.set_max_acceleration(2.0);
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.2});
  AddJointConstraint(&request, "slide", 0.5, 0.05);
  PlanningPipeline pipeline;
  pipeline.SetPlanner(std::make_shared<ConstraintRepairPlanner>());
  pipeline.AddAdapter(std::make_shared<FixStartStatePathConstraintsAdapter>());
  pipeline.AddAdapter(std::make_shared<ApplyTimeParameterizationAdapter>());
  pipeline.AddAdapter(std::make_shared<ValidateTrajectoryPathAdapter>());
  pipeline.AddAdapter(std::make_shared<CheckPathConstraintsAdapter>());
  const auto result = pipeline.Plan(request);
  ASSERT_TRUE(result.success()) << result.error();
  const auto& path = result.trajectory();
  ASSERT_EQ(path.points_size(), 3);
  EXPECT_DOUBLE_EQ(path.points(0).positions(0), 0.2);
  EXPECT_DOUBLE_EQ(path.points(1).positions(0), 0.45);
  EXPECT_DOUBLE_EQ(path.points(2).positions(0), 0.55);
  EXPECT_DOUBLE_EQ(GetTrajectoryPointTimeSeconds(path, 0), 0.0);
  EXPECT_GT(GetTrajectoryPointTimeSeconds(path, 1), 0.0);
  EXPECT_GT(GetTrajectoryPointTimeSeconds(path, 2),
            GetTrajectoryPointTimeSeconds(path, 1));
}

TEST(FixStartStatePathConstraints, PathConstraintsSkipPrefixWaypoint) {
  MotionPlanRequest request;
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.45});
  State prefix;
  SetJointState(&prefix, {"slide"}, {0.2});
  request.start_state_prefixes = {prefix};
  AddJointConstraint(&request, "slide", 0.5, 0.05);
  Path path;
  path.add_joint_names("slide");
  for (double q : {0.2, 0.45, 0.55}) {
    auto* point = path.add_points();
    point->add_positions(q);
  }
  EXPECT_TRUE(constraints::SatisfiesPathConstraints(request, path));
  // Without the recorded prefix the same trajectory violates the constraint.
  request.start_state_prefixes.clear();
  EXPECT_FALSE(constraints::SatisfiesPathConstraints(request, path));
}

}  // namespace
}  // namespace planner
}  // namespace automanip
