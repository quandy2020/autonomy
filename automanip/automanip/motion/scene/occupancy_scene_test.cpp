/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/motion/scene/point_cloud_occupancy.hpp"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/link_forward_kinematics.hpp"
#include "automanip/motion/scene/scene_monitor.hpp"
#include "automanip/motion/scene/simple_planning_scene.hpp"
#include "gtest/gtest.h"

namespace automanip {
namespace scene {
namespace {

using PointCloud2 = automsgs::msgs::sensor_msgs::PointCloud2;
using PointField = automsgs::msgs::sensor_msgs::PointField;
using State = automsgs::msgs::sensor_msgs::JointState;

void AddFloatField(PointCloud2* cloud, const std::string& name,
                   std::uint32_t offset, PointField::DataType datatype) {
  auto* field = cloud->add_fields();
  field->set_name(name);
  field->set_offset(offset);
  field->set_datatype(datatype);
  field->set_count(1);
}

void PutFloat(std::string* data, std::size_t offset, float value) {
  if (data->size() < offset + sizeof(float)) {
    data->resize(offset + sizeof(float), '\0');
  }
  std::memcpy(&(*data)[offset], &value, sizeof(float));
}

PointCloud2 MakeCloud(std::uint32_t width, std::uint32_t height,
                      std::uint32_t point_step, std::uint32_t row_step) {
  PointCloud2 cloud;
  cloud.set_width(width);
  cloud.set_height(height);
  cloud.set_point_step(point_step);
  cloud.set_row_step(row_step);
  AddFloatField(&cloud, "x", 0, PointField::FLOAT32);
  AddFloatField(&cloud, "y", 4, PointField::FLOAT32);
  AddFloatField(&cloud, "z", 8, PointField::FLOAT32);
  return cloud;
}

void PutPoint(PointCloud2* cloud, std::size_t offset, float x, float y,
              float z) {
  PutFloat(cloud->mutable_data(), offset, x);
  PutFloat(cloud->mutable_data(), offset + 4, y);
  PutFloat(cloud->mutable_data(), offset + 8, z);
}

TEST(OccupancyPointCloud, RejectsNonFloat32Fields) {
  auto cloud = MakeCloud(1, 1, 12, 12);
  cloud.mutable_fields(0)->set_datatype(PointField::FLOAT64);
  PutPoint(&cloud, 0, 0.1f, 0.2f, 0.3f);
  std::vector<OccupiedPoint> points;
  EXPECT_FALSE(perception::OccupiedPointsFromPointCloud2(cloud, &points));
  EXPECT_TRUE(points.empty());
}

TEST(OccupancyPointCloud, RejectsFieldsBeyondPointStep) {
  auto cloud = MakeCloud(1, 1, 10, 10);
  PutPoint(&cloud, 0, 0.1f, 0.2f, 0.3f);
  std::vector<OccupiedPoint> points;
  EXPECT_FALSE(perception::OccupiedPointsFromPointCloud2(cloud, &points));
}

TEST(OccupancyPointCloud, ReadsOrganizedCloudWithRowPadding) {
  // Two columns of 16-byte points padded to a 32-byte row stride.
  auto cloud = MakeCloud(2, 2, 16, 32);
  PutPoint(&cloud, 0, 0.1f, 0.2f, 0.3f);
  PutPoint(&cloud, 16, 0.4f, 0.5f, 0.6f);
  PutPoint(&cloud, 32, 0.7f, 0.8f, 0.9f);
  PutPoint(&cloud, 48, 1.0f, 1.1f, 1.2f);
  perception::CloudToOccupancyOptions options;
  options.resolution = 0.05;
  options.max_points = 0;
  std::vector<OccupiedPoint> points;
  ASSERT_TRUE(perception::OccupiedPointsFromPointCloud2(cloud, &points,
                                                        options));
  ASSERT_EQ(points.size(), 4u);
  EXPECT_NEAR(points[0].x, 0.1, 1e-6);
  EXPECT_NEAR(points[0].y, 0.2, 1e-6);
  EXPECT_NEAR(points[0].z, 0.3, 1e-6);
  EXPECT_NEAR(points[1].x, 0.4, 1e-6);
  EXPECT_NEAR(points[2].x, 0.7, 1e-6);
  EXPECT_NEAR(points[2].y, 0.8, 1e-6);
  EXPECT_NEAR(points[3].z, 1.2, 1e-6);
}

TEST(OccupancyPointCloud, StopsAtTruncatedData) {
  auto cloud = MakeCloud(2, 2, 16, 32);
  PutPoint(&cloud, 0, 0.1f, 0.2f, 0.3f);
  PutPoint(&cloud, 16, 0.4f, 0.5f, 0.6f);
  PutPoint(&cloud, 32, 0.7f, 0.8f, 0.9f);
  // Drop the final point of row 1; decoding must stop without reading past
  // the buffer.
  cloud.mutable_data()->resize(48);
  perception::CloudToOccupancyOptions options;
  options.resolution = 0.05;
  options.max_points = 0;
  std::vector<OccupiedPoint> points;
  ASSERT_TRUE(perception::OccupiedPointsFromPointCloud2(cloud, &points,
                                                        options));
  EXPECT_EQ(points.size(), 3u);
}

TEST(OccupancyPointCloud, DeduplicatesWithinVoxel) {
  auto cloud = MakeCloud(3, 1, 12, 36);
  PutPoint(&cloud, 0, 0.01f, 0.01f, 0.01f);
  PutPoint(&cloud, 12, 0.02f, 0.02f, 0.02f);  // same 0.05 voxel
  PutPoint(&cloud, 24, 0.06f, 0.01f, 0.01f);  // next voxel
  perception::CloudToOccupancyOptions options;
  options.resolution = 0.05;
  options.max_points = 0;
  std::vector<OccupiedPoint> points;
  ASSERT_TRUE(perception::OccupiedPointsFromPointCloud2(cloud, &points,
                                                        options));
  EXPECT_EQ(points.size(), 2u);
}

TEST(SceneMonitor, RotatesOctomapOrigin) {
  automsgs::msgs::map_msgs::OctomapWithPose msg;
  msg.mutable_octomap()->set_resolution(0.1);
  msg.mutable_octomap()->set_binary(false);
  msg.mutable_octomap()->add_data(0);
  msg.mutable_octomap()->add_data(0);
  msg.mutable_octomap()->add_data(0);
  // Cell (0,0,0) center is (0.05, 0.05, 0.05).
  auto* origin = msg.mutable_origin();
  origin->mutable_position()->set_x(1.0);
  origin->mutable_position()->set_y(2.0);
  origin->mutable_position()->set_z(3.0);
  origin->mutable_orientation()->set_w(std::sqrt(0.5));
  origin->mutable_orientation()->set_z(std::sqrt(0.5));
  std::vector<OccupiedPoint> points;
  double resolution = 0.0;
  ASSERT_TRUE(OccupiedPointsFromOctomap(msg, &points, &resolution));
  ASSERT_EQ(points.size(), 1u);
  EXPECT_NEAR(resolution, 0.1, 1e-12);
  EXPECT_NEAR(points[0].x, 0.95, 1e-9);
  EXPECT_NEAR(points[0].y, 2.05, 1e-9);
  EXPECT_NEAR(points[0].z, 3.05, 1e-9);

  // A zero quaternion is treated as identity rotation.
  origin->mutable_orientation()->Clear();
  ASSERT_TRUE(OccupiedPointsFromOctomap(msg, &points, &resolution));
  ASSERT_EQ(points.size(), 1u);
  EXPECT_NEAR(points[0].x, 1.05, 1e-9);
  EXPECT_NEAR(points[0].y, 2.05, 1e-9);
  EXPECT_NEAR(points[0].z, 3.05, 1e-9);
}

TEST(PlanningScene, CheckOccupancyUsesFullChainFk) {
  auto tree = std::make_shared<model::LinkForwardKinematicsTree>();
  const auto urdf = (std::filesystem::path(__FILE__)
                         .parent_path()
                         .parent_path()
                         .parent_path() /
                     "test_data" / "test_arm.urdf")
                        .string();
  ASSERT_TRUE(tree->LoadFromUrdfFile(urdf));
  SimplePlanningScene scene;
  scene.SetLinkTree(tree);
  scene.SetOccupiedPoints({{0.3, 0.0, 0.1}}, 0.05);
  State straight;
  SetJointState(&straight, {"joint1", "joint2"}, {0.0, 0.0});
  // tool0 sits at (0.3, 0, 0.1) for the straight arm.
  EXPECT_TRUE(scene.CheckCollision(straight));
  State turned;
  SetJointState(&turned, {"joint1", "joint2"},
                {1.5707963267948966, 0.0});
  // Rotating joint1 moves tool0 to (0, 0.3, 0.1), clear of the voxel.
  EXPECT_FALSE(scene.CheckCollision(turned));
}

TEST(PlanningScene, CheckOccupancyFallsBackToEndEffectorEstimate) {
  SimplePlanningScene scene;
  scene.SetOccupiedPoints({{0.6, 0.0, 0.0}}, 0.05);
  State state;
  SetJointState(&state, {"slide", "wrist"}, {0.0, 0.0});
  EXPECT_TRUE(scene.CheckCollision(state));
}

}  // namespace
}  // namespace scene
}  // namespace automanip
