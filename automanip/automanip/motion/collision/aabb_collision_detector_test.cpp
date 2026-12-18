/*
 * Copyright 2026 The Openbot Authors
 */

#include <filesystem>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/motion/collision/link_collision_geometry.hpp"
#include "gtest/gtest.h"

#include <automsgs/msgs/trajectory_msgs/joint_trajectory.pb.h>

#include "automanip/motion/collision/aabb_collision_detector.hpp"
#include "automanip/motion/scene/collision_object_helpers.hpp"
#include "automanip/motion/scene/simple_planning_scene.hpp"

namespace automanip {
namespace {

TEST(CollisionSceneTest, PathInvalidWithObstacle) {
  auto scene = std::make_shared<scene::SimplePlanningScene>();
  auto detector = std::make_shared<collision::AabbCollisionDetector>();
  ASSERT_TRUE(detector->Init("aabb"));
  detector->SetLinkLength(0.3);
  detector->SetEndEffectorRadius(0.05);
  scene->SetCollisionDetector(detector);

  scene->AddCollisionObject(
      scene::MakeBoxObject("wall", 0.3, 0.0, 0.0, 0.2, 0.2, 0.2));

  automsgs::msgs::trajectory_msgs::JointTrajectory traj;
  for (int i = 0; i <= 10; ++i) {
    auto* pt = traj.add_points();
    pt->add_positions(0.157 * i);
  }
  EXPECT_FALSE(scene->IsPathValid(traj));
}

TEST(CollisionSceneTest, CylinderRadiusAndPaddingAgreeWithDistanceAndAcm) {
  scene::SimplePlanningScene scene;
  collision::AabbCollisionDetector detector;
  detector.SetLinkTree(std::make_shared<model::LinkForwardKinematicsTree>());
  detector.SetEndEffectorRadius(0.01);
  detector.SetPadding(0.01);
  automsgs::msgs::sensor_msgs::JointState state;
  SetJointState(&state, {"joint"}, {0});
  scene.AddCollisionObject(
      scene::MakeCylinderObject("wall", 0.415, 0, 0, 0.1, 0.2));
  EXPECT_NEAR(detector.DistanceRobotWorld(state, scene).distance(), -0.005,
              1e-9);
  EXPECT_TRUE(detector.CheckRobotWorld(state, scene).collision());
  scene.SetAllowedCollision("ee", "wall", true);
  EXPECT_FALSE(detector.CheckRobotWorld(state, scene).collision());
  scene.AddCollisionObject(scene::MakeSphereObject("other", 0.3, 0, 0, 0.01));
  EXPECT_EQ(detector.DistanceRobotWorld(state, scene).nearest_body_b(),
            "other");
}

TEST(CollisionSceneTest, RotatedLinkGeometryDetectsContactBetweenJointOrigins) {
  const auto urdf = (std::filesystem::path(__FILE__)
                         .parent_path()
                         .parent_path()
                         .parent_path() /
                     "test_data" / "test_arm.urdf")
                        .string();
  auto tree = std::make_shared<model::LinkForwardKinematicsTree>();
  auto shapes = std::make_shared<collision::LinkCollisionModel>();
  ASSERT_TRUE(tree->LoadFromUrdfFile(urdf));
  ASSERT_TRUE(shapes->LoadFromUrdf(urdf));
  collision::AabbCollisionDetector detector;
  detector.SetLinkTree(tree);
  detector.SetLinkCollisionModel(shapes);
  scene::SimplePlanningScene scene;
  scene.AddCollisionObject(
      scene::MakeSphereObject("obstacle", 0, 0.1, 0.1, 0.005));
  automsgs::msgs::sensor_msgs::JointState state;
  SetJointState(&state, {"joint1", "joint2"}, {0, 0});
  EXPECT_FALSE(detector.CheckRobotWorld(state, scene).collision());
  state.set_position(0, 1.5707963267948966);
  const auto hit = detector.CheckRobotWorld(state, scene);
  ASSERT_TRUE(hit.collision());
  EXPECT_EQ(hit.contact_body_a(), "link1");
  EXPECT_TRUE(detector.DistanceRobotWorld(state, scene).collision());
}

}  // namespace
}  // namespace automanip
