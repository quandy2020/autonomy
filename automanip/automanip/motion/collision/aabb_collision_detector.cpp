/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/motion/collision/aabb_collision_detector.hpp"

#include <Eigen/Geometry>
#include <cmath>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "autolink/plugin_manager/plugin_manager.hpp"
#include "automanip/model/pose_math.hpp"
#include "automanip/motion/collision/link_collision_geometry.hpp"

#include <automsgs/msgs/shape_msgs/solid_primitive.pb.h>

namespace automanip {
namespace collision {
namespace {

using Pose = automsgs::msgs::geometry_msgs::Pose;
using Vec3 = Eigen::Vector3d;

// A sphere has zero box extent and a nonzero radius. Robot padding is
// added to the radius so distance and binary tests share the same boundary.
struct Bounds {
  Vec3 center;
  Vec3 half;
  double radius;
};

Bounds Box(const Pose& pose, const Vec3& half, double radius = 0) {
  const auto& p = pose.position();
  const auto& q = pose.orientation();
  Eigen::Quaterniond rotation(q.w(), q.x(), q.y(), q.z());
  if (rotation.squaredNorm() < 1e-24) rotation.setIdentity();
  return {{p.x(), p.y(), p.z()},
          rotation.normalized().toRotationMatrix().cwiseAbs() * half,
          radius};
}

Bounds LinkBounds(const Pose& link, const LinkCollisionShape& shape) {
  const Pose pose = model::ComposePoses(link, shape.origin);
  if (shape.kind == LinkShapeKind::kSphere)
    return Box(pose, Vec3::Zero(), shape.size_x);
  if (shape.kind == LinkShapeKind::kCylinder)
    return Box(pose, {shape.size_x, shape.size_x, shape.size_z / 2});
  if (shape.kind == LinkShapeKind::kBox)
    return Box(pose, {shape.size_x / 2, shape.size_y / 2, shape.size_z / 2});
  const auto& vertices = shape.kind == LinkShapeKind::kMesh
                             ? shape.mesh_vertices
                             : shape.convex_vertices;
  Eigen::AlignedBox3d local;
  for (const auto& vertex : vertices)
    local.extend(Vec3(vertex.x, vertex.y, vertex.z));
  const auto c = local.center();
  return Box(model::ComposePoses(pose, model::PoseFromRollPitchYawXyz(
                                           0, 0, 0, c.x(), c.y(), c.z())),
             local.sizes() / 2);
}

}  // namespace

bool AabbCollisionDetector::Init(const std::string& id) {
  id_ = id.empty() ? "aabb" : id;
  return true;
}

::automanip::proto::CollisionResult AabbCollisionDetector::CheckRobotWorld(
    const automsgs::msgs::sensor_msgs::JointState& state,
    const scene::PlanningScene& scene) const {
  ::automanip::proto::CollisionResult result;
  const auto distance = DistanceRobotWorld(state, scene);
  result.set_collision(distance.collision());
  if (distance.collision()) {
    result.set_contact_body_a(distance.nearest_body_a());
    result.set_contact_body_b(distance.nearest_body_b());
  }
  return result;
}

::automanip::proto::CollisionResult AabbCollisionDetector::CheckRobotSelf(
    const automsgs::msgs::sensor_msgs::JointState& state,
    const scene::PlanningScene* scene) const {
  ::automanip::proto::CollisionResult result;
  if (!link_tree_ || link_tree_->LinkNames().empty()) {
    return result;
  }
  std::unordered_map<std::string, automsgs::msgs::geometry_msgs::Pose> poses;
  if (!link_tree_->ComputeAllLinkPoses(state, &poses)) {
    result.set_collision(true);
    return result;
  }

  std::unordered_set<std::string> adjacent;
  for (const auto& j : link_tree_->Joints()) {
    adjacent.insert(j.parent_link() + "|" + j.child_link());
    adjacent.insert(j.child_link() + "|" + j.parent_link());
  }

  std::vector<std::string> names;
  names.reserve(poses.size());
  for (const auto& kv : poses) {
    names.push_back(kv.first);
  }
  const double rr = 2.0 * (link_radius_ + contact_padding_m_);
  for (std::size_t i = 0; i < names.size(); ++i) {
    for (std::size_t j = i + 1; j < names.size(); ++j) {
      if (adjacent.count(names[i] + "|" + names[j])) {
        continue;
      }
      if (scene && scene->IsCollisionAllowed(names[i], names[j])) {
        continue;
      }
      const auto& a = poses.at(names[i]);
      const auto& b = poses.at(names[j]);
      const double dx = a.position().x() - b.position().x();
      const double dy = a.position().y() - b.position().y();
      const double dz = a.position().z() - b.position().z();
      if (dx * dx + dy * dy + dz * dz <= rr * rr) {
        result.set_collision(true);
        result.set_contact_body_a(names[i]);
        result.set_contact_body_b(names[j]);
        return result;
      }
    }
  }
  return result;
}

::automanip::proto::DistanceResult AabbCollisionDetector::DistanceRobotWorld(
    const automsgs::msgs::sensor_msgs::JointState& state,
    const scene::PlanningScene& scene) const {
  ::automanip::proto::DistanceResult best;
  best.set_distance(1e9);
  const auto objects = scene.GetCollisionObjects();
  if (objects.empty()) return best;
  const auto reject = [&] {
    best.set_distance(0);
    best.set_collision(true);
    return best;
  };
  std::vector<std::pair<std::string, Bounds>> world;
  using SP = automsgs::msgs::shape_msgs::SolidPrimitive;
  for (const auto& object : objects) {
    if (!object.primitives_size()) return reject();
    for (int i = 0; i < object.primitives_size(); ++i) {
      const auto& primitive = object.primitives(i);
      const auto& pose = i < object.primitive_poses_size()
                             ? object.primitive_poses(i)
                             : object.pose();
      const auto& d = primitive.dimensions();
      for (double size : d)
        if (!std::isfinite(size) || size <= 0) return reject();
      if (primitive.type() == SP::SPHERE && d.size() == 1)
        world.emplace_back(object.id(), Box(pose, Vec3::Zero(), d.Get(0)));
      else if (primitive.type() == SP::CYLINDER && d.size() == 2)
        world.emplace_back(object.id(),
                           Box(pose, {d.Get(1), d.Get(1), d.Get(0) / 2}));
      else if (primitive.type() == SP::BOX && d.size() == 3)
        world.emplace_back(
            object.id(), Box(pose, {d.Get(0) / 2, d.Get(1) / 2, d.Get(2) / 2}));
      else
        return reject();
    }
  }
  const auto measure = [&](const std::string& name, const Bounds& link,
                           bool payload = false) {
    for (const auto& [id, obstacle] : world) {
      if ((payload && name == id) || scene.IsCollisionAllowed(name, id))
        continue;
      const Vec3 gap = (link.center - obstacle.center).cwiseAbs() - link.half -
                       obstacle.half;
      if (!gap.allFinite()) return false;
      const double distance = gap.cwiseMax(0.0).norm() - link.radius -
                              obstacle.radius - contact_padding_m_;
      if (!std::isfinite(distance)) return false;
      if (distance >= best.distance()) continue;
      best.set_distance(distance);
      best.set_nearest_body_a(name);
      best.set_nearest_body_b(id);
      best.set_nearest_point_x(link.center.x());
      best.set_nearest_point_y(link.center.y());
      best.set_nearest_point_z(link.center.z());
    }
    return true;
  };
  // Overlay objects already carry the payload pose at this sample.
  for (const auto& attached : scene.GetAttachedObjects()) {
    for (const auto& [id, bounds] : world) {
      if (id == attached.object().id() && !measure(id, bounds, true))
        return reject();
    }
  }
  if (link_tree_ && !link_tree_->LinkNames().empty()) {
    std::unordered_map<std::string, Pose> poses;
    if (!link_tree_->ComputeAllLinkPoses(state, &poses) || poses.empty())
      return reject();
    std::unordered_set<std::string> modeled;
    if (shapes_) {
      for (const auto& shape : shapes_->Shapes()) {
        const auto it = poses.find(shape.link_name);
        if (it == poses.end() ||
            (shape.kind == LinkShapeKind::kMesh &&
             shape.mesh_vertices.empty()) ||
            (shape.kind == LinkShapeKind::kConvex &&
             shape.convex_vertices.empty()) ||
            !measure(shape.link_name, LinkBounds(it->second, shape)))
          return reject();
        modeled.insert(shape.link_name);
      }
    }
    for (const auto& [name, pose] : poses) {
      if (!modeled.count(name) &&
          !measure(name, Box(pose, Vec3::Zero(), link_radius_)))
        return reject();
    }
  } else {
    Vec3 center = Vec3::Zero();
    double yaw = 0;
    for (double q : state.position()) {
      yaw += q;
      center += link_length_ * Vec3(std::cos(yaw), std::sin(yaw), 0);
    }
    if (!measure("ee", {center, Vec3::Zero(), end_effector_radius_}))
      return reject();
  }
  best.set_collision(best.distance() <= 0.0);
  return best;
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(AabbCollisionDetector,
                                        common::CollisionInterface);

}  // namespace collision
}  // namespace automanip
