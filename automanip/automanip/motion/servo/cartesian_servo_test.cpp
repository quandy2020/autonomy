/*
 * Copyright 2026 The Openbot Authors
 */

#include "gtest/gtest.h"

#include <cmath>
#include <memory>

#include "automanip/common/collision_interface.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/simple_robot_model.hpp"
#include "automanip/motion/kinematics/null_kinematics.hpp"
#include "automanip/motion/scene/point_cloud_occupancy.hpp"
#include "automanip/motion/scene/simple_planning_scene.hpp"
#include "automanip/motion/servo/cartesian_servo.hpp"

#include <automsgs/msgs/control_msgs/joint_jog.pb.h>
#include <automsgs/msgs/geometry_msgs/pose.pb.h>
#include <automsgs/msgs/geometry_msgs/pose_stamped.pb.h>
#include <automsgs/msgs/geometry_msgs/twist.pb.h>
#include <automsgs/msgs/sensor_msgs/joint_state.pb.h>

namespace automanip {
namespace servo {
namespace {

/** Joint-space wall at q0 ≥ limit for servo collision tests. */
class JointWallDetector : public common::CollisionInterface {
 public:
  explicit JointWallDetector(double limit) : limit_(limit) {}

  bool Init(const std::string& /*id*/) override { return true; }

  ::automanip::proto::CollisionResult CheckRobotWorld(
      const automsgs::msgs::sensor_msgs::JointState& state,
      const scene::PlanningScene& /*scene*/) const override {
    ::automanip::proto::CollisionResult r;
    if (state.position_size() > 0 && state.position(0) >= limit_) {
      r.set_collision(true);
      r.set_contact_body_a("ee");
      r.set_contact_body_b("wall");
    }
    return r;
  }

  ::automanip::proto::CollisionResult CheckRobotSelf(
      const automsgs::msgs::sensor_msgs::JointState& /*state*/,
      const scene::PlanningScene* /*scene*/) const override {
    return {};
  }

  ::automanip::proto::DistanceResult DistanceRobotWorld(
      const automsgs::msgs::sensor_msgs::JointState& state,
      const scene::PlanningScene& /*scene*/) const override {
    ::automanip::proto::DistanceResult d;
    const double q0 =
        state.position_size() > 0 ? state.position(0) : 0.0;
    d.set_distance(limit_ - q0);
    d.set_collision(d.distance() <= 0.0);
    if (d.collision()) {
      d.set_distance(0.0);
    }
    return d;
  }

 private:
  double limit_ = 0.1;
};

automsgs::msgs::sensor_msgs::JointState MakeTwoDofState(double q0, double q1) {
  automsgs::msgs::sensor_msgs::JointState q;
  q.add_name("j1");
  q.add_name("j2");
  q.add_position(q0);
  q.add_position(q1);
  return q;
}

TEST(ServoTest, ConstantForwardKinematicsCannotProduceCartesianMotion) {
  auto kin = std::make_shared<kinematics::NullKinematics>();
  ASSERT_TRUE(kin->Init("arm", "base", "tool0"));

  DampedLeastSquaresCartesianServo servo;
  servo.SetKinematics(kin);
  servo.SetState(MakeTwoDofState(0.0, 0.0));
  servo.SetControlPeriod(0.01);
  servo.SetMaxJointVelocity(0.5);
  ASSERT_TRUE(servo.Init());

  automsgs::msgs::geometry_msgs::Twist twist;
  twist.mutable_linear()->set_x(0.1);
  automsgs::msgs::sensor_msgs::JointState out;
  EXPECT_FALSE(servo.Update(twist, &out));
  EXPECT_EQ(servo.GetStatus(), CartesianServoStatus::kSingularity);
  ASSERT_EQ(out.position_size(), 2);
  EXPECT_DOUBLE_EQ(out.position(0), 0.0);
  EXPECT_DOUBLE_EQ(out.position(1), 0.0);
}

TEST(ServoTest, JointJogIntegratesNamedJoints) {
  auto kin = std::make_shared<kinematics::NullKinematics>();
  ASSERT_TRUE(kin->Init("arm", "base", "tool0"));

  DampedLeastSquaresCartesianServo servo;
  servo.SetKinematics(kin);
  servo.SetState(MakeTwoDofState(0.0, 0.0));
  servo.SetControlPeriod(0.1);
  servo.SetMaxJointVelocity(2.0);
  ASSERT_TRUE(servo.Init());

  automsgs::msgs::control_msgs::JointJog jog;
  jog.add_joint_names("j2");
  jog.add_velocities(1.0);
  automsgs::msgs::sensor_msgs::JointState out;
  ASSERT_TRUE(servo.UpdateJointJog(jog, &out));
  EXPECT_NEAR(out.position(0), 0.0, 1e-9);
  EXPECT_NEAR(out.position(1), 0.1, 1e-9);
  ASSERT_EQ(out.velocity_size(), 2);
  EXPECT_NEAR(out.velocity(1), 1.0, 1e-9);
}

TEST(ServoTest, JointJogPreservesDirectionAtTheTightestVelocityLimit) {
  class LimitedArm : public model::SimpleRobotModel {
   public:
    LimitedArm() { limit.set_max_velocity(0.25); }
    const model::JointLimits* GetJointLimits(
        const std::string& name) const override {
      return name == "j2" ? &limit : nullptr;
    }
    model::JointLimits limit;
  };
  DampedLeastSquaresCartesianServo servo;
  servo.SetModel(std::make_shared<LimitedArm>());
  servo.SetKinematics(std::make_shared<kinematics::NullKinematics>());
  servo.SetState(MakeTwoDofState(0, 0));
  servo.SetControlPeriod(0.1);
  servo.SetMaxJointVelocity(1.0);
  ASSERT_TRUE(servo.Init());
  automsgs::msgs::control_msgs::JointJog jog;
  jog.add_joint_names("j2");
  jog.add_joint_names("j1");
  jog.add_velocities(-1.0);
  jog.add_velocities(2.0);
  automsgs::msgs::sensor_msgs::JointState out;
  ASSERT_TRUE(servo.UpdateJointJog(jog, &out));
  ASSERT_EQ(out.velocity_size(), 2);
  EXPECT_DOUBLE_EQ(out.velocity(0), 0.5);
  EXPECT_DOUBLE_EQ(out.velocity(1), -0.25);
  EXPECT_DOUBLE_EQ(out.position(0), 0.05);
  EXPECT_DOUBLE_EQ(out.position(1), -0.025);
}

class PlanarKinematics : public kinematics::NullKinematics {
 public:
  bool GetPositionFK(const automsgs::msgs::sensor_msgs::JointState& q,
                     automsgs::msgs::geometry_msgs::Pose* pose) const override {
    if (!pose || q.position_size() != 2) return false;
    SetPose(pose, q.position(0), q.position(1), 0, 0, 0, 0, 1);
    return true;
  }
};

TEST(ServoTest, ApproachingSingularitySlowsMoreThanLeaving) {
  class VariableJacobian : public PlanarKinematics {
   public:
    bool GetPositionFK(
        const automsgs::msgs::sensor_msgs::JointState& q,
        automsgs::msgs::geometry_msgs::Pose* pose) const override {
      const double y = q.position(1);
      SetPose(pose, q.position(0), 0.5 * y * y, 0, 0, 0, 0, 1);
      return true;
    }
  };
  DampedLeastSquaresCartesianServo servo;
  servo.SetKinematics(std::make_shared<VariableJacobian>());
  servo.SetState(MakeTwoDofState(0, 0.05));
  servo.SetTwistFilterAlpha(1);
  ASSERT_TRUE(servo.Init());
  ASSERT_TRUE(servo.SetSingularityLimits(17, 30, 2));
  EXPECT_FALSE(servo.SetSingularityLimits(30, 17, 2));
  automsgs::msgs::geometry_msgs::Twist twist;
  automsgs::msgs::sensor_msgs::JointState command;
  twist.mutable_linear()->set_y(-0.01);
  ASSERT_TRUE(servo.Update(twist, &command));
  EXPECT_EQ(servo.GetStatus(), CartesianServoStatus::kApproachingSingularity);
  const double approaching = -command.velocity(1);
  EXPECT_GT(approaching, 0);
  servo.SetState(MakeTwoDofState(0, 0.05));
  twist.mutable_linear()->set_y(0.01);
  ASSERT_TRUE(servo.Update(twist, &command));
  EXPECT_EQ(servo.GetStatus(), CartesianServoStatus::kLeavingSingularity);
  EXPECT_GT(command.velocity(1), approaching);

  // Even a retreat command cannot override the hard stop.
  servo.SetState(MakeTwoDofState(0, 0.02));
  EXPECT_FALSE(servo.Update(twist, &command));
  EXPECT_EQ(servo.GetStatus(), CartesianServoStatus::kSingularity);
  EXPECT_DOUBLE_EQ(command.position(1), 0.02);
  EXPECT_DOUBLE_EQ(command.velocity(1), 0);
}

TEST(ServoTest, PoseCommandProducesMotion) {
  auto kin = std::make_shared<PlanarKinematics>();
  ASSERT_TRUE(kin->Init("arm", "base", "tool0"));

  DampedLeastSquaresCartesianServo servo;
  servo.SetKinematics(kin);
  servo.SetState(MakeTwoDofState(0.0, 0.0));
  servo.SetControlPeriod(0.01);
  servo.SetMaxJointVelocity(1.0);
  servo.SetTwistFilterAlpha(1.0);
  servo.SetPoseGains(1.0, 1.0);
  ASSERT_TRUE(servo.Init());

  automsgs::msgs::geometry_msgs::PoseStamped cmd;
  SetPose(cmd.mutable_pose(), 0.05, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
  automsgs::msgs::sensor_msgs::JointState out;
  ASSERT_TRUE(servo.UpdatePose(cmd, &out));
  ASSERT_EQ(out.position_size(), 2);
  EXPECT_GT(out.position(0), 0.0);
  EXPECT_LE(out.position(0), 0.01);
  EXPECT_NEAR(out.position(1), 0.0, 1e-12);
}

TEST(ServoTest, StopsBeforeInteriorBarrierEvenWithClearEndpoint) {
  class Barrier : public scene::SimplePlanningScene {
   public:
    bool CheckCollision(
        const automsgs::msgs::sensor_msgs::JointState& q) const override {
      return q.position(0) >= 0.034 && q.position(0) <= 0.041;
    }
  };
  auto kin = std::make_shared<kinematics::NullKinematics>();
  ASSERT_TRUE(kin->Init("arm", "base", "tool0"));
  DampedLeastSquaresCartesianServo servo;
  servo.SetKinematics(kin);
  servo.SetScene(std::make_shared<Barrier>());
  servo.SetState(MakeTwoDofState(0, 0));
  servo.SetControlPeriod(0.1);
  servo.SetMaxJointVelocity(1);
  ASSERT_TRUE(servo.Init());
  automsgs::msgs::control_msgs::JointJog jog;
  jog.add_joint_names("j1");
  jog.add_velocities(1);
  automsgs::msgs::sensor_msgs::JointState out;
  ASSERT_TRUE(servo.UpdateJointJog(jog, &out));
  EXPECT_EQ(servo.GetStatus(), CartesianServoStatus::kDecelerateForCollision);
  EXPECT_LT(out.position(0), 0.034);
  EXPECT_GT(out.position(0), 0.033);
  EXPECT_NEAR(out.position(0), 0.1 * out.velocity(0), 1e-9);
}

TEST(ServoTest, CollisionProximityDeceleratesJointJog) {
  auto kin = std::make_shared<kinematics::NullKinematics>();
  ASSERT_TRUE(kin->Init("arm", "base", "tool0"));

  auto scene = std::make_shared<scene::SimplePlanningScene>();
  auto det = std::make_shared<JointWallDetector>(0.10);
  ASSERT_TRUE(det->Init("wall"));
  scene->SetCollisionDetector(det);

  DampedLeastSquaresCartesianServo servo;
  servo.SetKinematics(kin);
  servo.SetScene(scene);
  servo.SetCollisionProximityThreshold(0.08, 0.01);
  servo.SetState(MakeTwoDofState(0.05, 0.0));
  servo.SetControlPeriod(0.1);
  servo.SetMaxJointVelocity(1.0);
  ASSERT_TRUE(servo.Init());

  automsgs::msgs::control_msgs::JointJog jog;
  jog.add_joint_names("j1");
  jog.add_velocities(1.0);
  automsgs::msgs::sensor_msgs::JointState out;
  ASSERT_TRUE(servo.UpdateJointJog(jog, &out));
  EXPECT_EQ(servo.GetStatus(), CartesianServoStatus::kDecelerateForCollision);
  EXPECT_LT(out.position(0) - 0.05, 0.099);
  EXPECT_GT(out.position(0), 0.05);
}

TEST(ServoTest, CollisionHaltNearWall) {
  auto kin = std::make_shared<kinematics::NullKinematics>();
  ASSERT_TRUE(kin->Init("arm", "base", "tool0"));

  auto scene = std::make_shared<scene::SimplePlanningScene>();
  auto det = std::make_shared<JointWallDetector>(0.10);
  ASSERT_TRUE(det->Init("wall"));
  scene->SetCollisionDetector(det);

  DampedLeastSquaresCartesianServo servo;
  servo.SetKinematics(kin);
  servo.SetScene(scene);
  servo.SetCollisionProximityThreshold(0.05, 0.02);
  servo.SetState(MakeTwoDofState(0.095, 0.0));
  servo.SetControlPeriod(0.1);
  servo.SetMaxJointVelocity(1.0);
  ASSERT_TRUE(servo.Init());

  automsgs::msgs::control_msgs::JointJog jog;
  jog.add_joint_names("j1");
  jog.add_velocities(1.0);
  automsgs::msgs::sensor_msgs::JointState out;
  EXPECT_FALSE(servo.UpdateJointJog(jog, &out));
  EXPECT_EQ(servo.GetStatus(), CartesianServoStatus::kCollision);
  EXPECT_NEAR(out.position(0), 0.095, 1e-9);
}

TEST(PerceptionSelfFilter, DropsNearLinkOrigins) {
  std::vector<scene::OccupiedPoint> origins = {{0.0, 0.0, 0.0}};
  std::vector<scene::OccupiedPoint> pts = {
      {0.01, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.02, 0.0}};
  const std::size_t removed =
      perception::FilterSelfOccupiedPoints(origins, 0.05, &pts);
  EXPECT_EQ(removed, 2u);
  ASSERT_EQ(pts.size(), 1u);
  EXPECT_NEAR(pts[0].x, 1.0, 1e-9);
}

}  // namespace
}  // namespace servo
}  // namespace automanip
