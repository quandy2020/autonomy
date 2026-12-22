/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/motion/scene/scene_monitor.hpp"
#include "automanip/motion/scene/simple_planning_scene.hpp"

#include <cmath>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "automanip/motion/scene/point_cloud_occupancy.hpp"

#ifdef AUTOMANIP_HAS_OCTOMAP
#include <octomap/AbstractOcTree.h>
#include <octomap/AbstractOccupancyOcTree.h>
#include <octomap/OcTree.h>
#endif

namespace automanip {
namespace scene {
namespace {

// Applies an octomap origin pose to a point expressed in the octomap frame.
// The origin is a rigid transform (translation + rotation); an unnormalized or
// zero quaternion is treated as identity rotation.
OccupiedPoint TransformOriginPoint(
    const automsgs::msgs::geometry_msgs::Pose& origin, double x, double y,
    double z) {
  const auto& q = origin.orientation();
  double qx = q.x();
  double qy = q.y();
  double qz = q.z();
  double qw = q.w();
  const double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
  if (!std::isfinite(norm) || norm < 1e-9) {
    qx = qy = qz = 0.0;
    qw = 1.0;
  } else {
    qx /= norm;
    qy /= norm;
    qz /= norm;
    qw /= norm;
  }
  // v' = v + 2 qw (q_vec x v) + 2 q_vec x (q_vec x v) for unit q.
  const double tx = 2.0 * (qy * z - qz * y);
  const double ty = 2.0 * (qz * x - qx * z);
  const double tz = 2.0 * (qx * y - qy * x);
  OccupiedPoint p;
  p.x = origin.position().x() + x + qw * tx + (qy * tz - qz * ty);
  p.y = origin.position().y() + y + qw * ty + (qz * tx - qx * tz);
  p.z = origin.position().z() + z + qw * tz + (qx * ty - qy * tx);
  return p;
}

bool OccupiedPointsFromCellIndices(
    const automsgs::msgs::map_msgs::OctomapWithPose& msg,
    std::vector<OccupiedPoint>* points, double* resolution) {
  const auto& om = msg.octomap();
  const double res = om.resolution() > 1e-9 ? om.resolution() : 0.05;
  if (resolution) {
    *resolution = res;
  }
  if (om.data_size() < 3) {
    return false;
  }
  const auto& origin = msg.origin();
  points->clear();
  for (int i = 0; i + 2 < om.data_size(); i += 3) {
    const double x = (static_cast<double>(om.data(i)) + 0.5) * res;
    const double y = (static_cast<double>(om.data(i + 1)) + 0.5) * res;
    const double z = (static_cast<double>(om.data(i + 2)) + 0.5) * res;
    points->push_back(TransformOriginPoint(origin, x, y, z));
  }
  return !points->empty();
}

#ifdef AUTOMANIP_HAS_OCTOMAP
std::string PackOctomapBytes(
    const automsgs::msgs::map_msgs::Octomap& om) {
  // Prefer one-byte-per-int32 (common int8[] → int32 bridge).
  bool fits_byte = true;
  for (int v : om.data()) {
    if (v < -128 || v > 255) {
      fits_byte = false;
      break;
    }
  }
  std::string bytes;
  if (fits_byte) {
    bytes.reserve(static_cast<std::size_t>(om.data_size()));
    for (int v : om.data()) {
      bytes.push_back(static_cast<char>(static_cast<unsigned char>(v & 0xff)));
    }
    return bytes;
  }
  // Fallback: little-endian 4 bytes per int32.
  bytes.reserve(static_cast<std::size_t>(om.data_size()) * 4u);
  for (int32_t v : om.data()) {
    const auto u = static_cast<uint32_t>(v);
    bytes.push_back(static_cast<char>(u & 0xff));
    bytes.push_back(static_cast<char>((u >> 8) & 0xff));
    bytes.push_back(static_cast<char>((u >> 16) & 0xff));
    bytes.push_back(static_cast<char>((u >> 24) & 0xff));
  }
  return bytes;
}

bool OccupiedPointsFromOcTreeBinary(
    const automsgs::msgs::map_msgs::OctomapWithPose& msg,
    std::vector<OccupiedPoint>* points, double* resolution) {
  const auto& om = msg.octomap();
  if (!om.binary() || om.data_size() == 0 || !points) {
    return false;
  }
  const double res = om.resolution() > 1e-9 ? om.resolution() : 0.05;
  if (resolution) {
    *resolution = res;
  }
  const std::string bytes = PackOctomapBytes(om);
  std::stringstream ss(bytes);
  std::unique_ptr<octomap::OcTree> tree;
  try {
    if (!om.id().empty() && om.id() != "OcTree") {
      std::unique_ptr<octomap::AbstractOcTree> abs(
          octomap::AbstractOcTree::createTree(om.id(), res));
      auto* occ =
          dynamic_cast<octomap::AbstractOccupancyOcTree*>(abs.get());
      if (!occ || !occ->readBinaryData(ss)) {
        return false;
      }
      tree.reset(dynamic_cast<octomap::OcTree*>(abs.release()));
      if (!tree) {
        return false;
      }
    } else {
      tree = std::make_unique<octomap::OcTree>(res);
      if (!tree->readBinaryData(ss)) {
        return false;
      }
    }
  } catch (...) {
    return false;
  }

  const auto& origin = msg.origin();
  points->clear();
  constexpr std::size_t kMaxLeaves = 200000;
  for (auto it = tree->begin_leafs(), end = tree->end_leafs(); it != end;
       ++it) {
    if (!tree->isNodeOccupied(*it)) {
      continue;
    }
    points->push_back(TransformOriginPoint(origin, it.getX(), it.getY(),
                                           it.getZ()));
    if (points->size() >= kMaxLeaves) {
      break;
    }
  }
  if (resolution) {
    *resolution = tree->getResolution();
  }
  return !points->empty();
}
#endif

}  // namespace

bool OccupiedPointsFromOctomap(
    const automsgs::msgs::map_msgs::OctomapWithPose& msg,
    std::vector<OccupiedPoint>* points, double* resolution) {
  if (!points) {
    return false;
  }
#ifdef AUTOMANIP_HAS_OCTOMAP
  if (msg.octomap().binary()) {
    if (OccupiedPointsFromOcTreeBinary(msg, points, resolution)) {
      return true;
    }
  }
#endif
  // Cell-index packing fallback (works for binary and non-binary bridges).
  return OccupiedPointsFromCellIndices(msg, points, resolution);
}

void SceneMonitor::SetScene(std::shared_ptr<PlanningScene> scene) {
  std::lock_guard<std::mutex> lock(mutex_);
  scene_ = std::move(scene);
}

void SceneMonitor::SetJointStateSubscriber(
    std::shared_ptr<execution::JointStateSubscriber> sub, bool feedback_only) {
  std::lock_guard<std::mutex> lock(mutex_);
  feedback_only_ = feedback_only;
  joint_states_ = std::move(sub);
  if (joint_states_ && scene_) {
    joint_states_->SetScene(scene_);
  }
}

bool SceneMonitor::ApplySceneDiff(const SceneDiff& diff) {
  std::shared_ptr<PlanningScene> scene;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (feedback_only_ && diff.has_robot_state) return false;
    scene = scene_;
  }
  if (!scene) {
    return false;
  }
  if (auto* simple = dynamic_cast<SimplePlanningScene*>(scene.get())) {
    simple->ApplyDiff(diff);
    return true;
  }
  if (diff.clear_world) {
    scene->ClearWorldObjects();
  }
  if (diff.clear_attached) {
    scene->ClearAttachedObjects();
  }
  for (const auto& id : diff.remove) {
    scene->RemoveCollisionObject(id);
  }
  for (const auto& obj : diff.add) {
    scene->AddCollisionObject(obj);
  }
  for (const auto& id : diff.detach) {
    scene->DetachObject(id);
  }
  for (const auto& att : diff.attach) {
    scene->AttachObject(att);
  }
  if (diff.has_robot_state) {
    scene->SetCurrentState(diff.robot_state);
  }
  if (diff.clear_occupancy) {
    scene->ClearOccupiedPoints();
  }
  if (diff.has_occupancy) {
    scene->SetOccupiedPoints(diff.occupied, diff.occupancy_resolution);
  }
  return true;
}

bool SceneMonitor::ApplyOctomap(
    const automsgs::msgs::map_msgs::OctomapWithPose& msg) {
  std::vector<OccupiedPoint> points;
  double resolution = 0.05;
  if (!OccupiedPointsFromOctomap(msg, &points, &resolution)) {
    return false;
  }
  SceneDiff diff;
  diff.has_occupancy = true;
  diff.occupied = std::move(points);
  diff.occupancy_resolution = resolution;
  return ApplySceneDiff(diff);
}

bool SceneMonitor::ApplyPointCloud(
    const automsgs::msgs::sensor_msgs::PointCloud2& cloud, double resolution,
    std::size_t max_points) {
  perception::CloudToOccupancyOptions opt;
  opt.resolution = resolution;
  opt.max_points = max_points;
  std::vector<OccupiedPoint> points;
  if (!perception::OccupiedPointsFromPointCloud2(cloud, &points, opt)) {
    return false;
  }
  SceneDiff diff;
  diff.has_occupancy = true;
  diff.occupied = std::move(points);
  diff.occupancy_resolution = resolution;
  return ApplySceneDiff(diff);
}

bool SceneMonitor::ClearOctomap() {
  SceneDiff diff;
  diff.clear_occupancy = true;
  return ApplySceneDiff(diff);
}

bool SceneMonitor::ClearScene(bool clear_attached) {
  SceneDiff diff;
  diff.clear_world = true;
  diff.clear_attached = clear_attached;
  return ApplySceneDiff(diff);
}

std::shared_ptr<PlanningScene> SceneMonitor::Scene() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return scene_;
}

}  // namespace scene
}  // namespace automanip
