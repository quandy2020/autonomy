/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/motion/scene/simple_planning_scene.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>
#include <unordered_map>
#include <utility>

#include "automanip/motion/scene/scene_monitor.hpp"

#include "automanip/common/collision_interface.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/pose_math.hpp"

namespace automanip {
namespace scene {
namespace {

struct Vec3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

Vec3 EstimateEndEffectorPosition(const automsgs::msgs::sensor_msgs::JointState& state, double link_length = 0.3) {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  for (double q : state.position()) {
    yaw += q;
    x += link_length * std::cos(yaw);
    y += link_length * std::sin(yaw);
  }
  return {x, y, 0.0};
}

/** Temporary scene view that overlays attached world poses into GetCollisionObjects. */
class OverlayScene : public PlanningScene {
 public:
  OverlayScene(const PlanningScene* base, std::vector<automsgs::msgs::moveit_msgs::CollisionObject> objects)
      : base_(base), objects_(std::move(objects)) {}

  void SetCurrentState(const automsgs::msgs::sensor_msgs::JointState& state) override {
    (void)state;
  }
  automsgs::msgs::sensor_msgs::JointState GetCurrentState() const override {
    return base_->GetCurrentState();
  }
  void AddCollisionObject(const automsgs::msgs::moveit_msgs::CollisionObject&) override {}
  void RemoveCollisionObject(const std::string&) override {}
  void AttachObject(const automsgs::msgs::moveit_msgs::AttachedCollisionObject&) override {}
  void DetachObject(const std::string&) override {}
  std::vector<automsgs::msgs::moveit_msgs::AttachedCollisionObject> GetAttachedObjects() const override {
    return base_->GetAttachedObjects();
  }
  bool IsStateValid(const automsgs::msgs::sensor_msgs::JointState& state) const override {
    return !CheckCollision(state);
  }
  bool CheckCollision(const automsgs::msgs::sensor_msgs::JointState&) const override { return false; }
  bool IsPathValid(const automsgs::msgs::trajectory_msgs::JointTrajectory&) const override { return true; }
  std::vector<automsgs::msgs::moveit_msgs::CollisionObject> GetCollisionObjects() const override {
    return objects_;
  }
  void SetAllowedCollision(const std::string&, const std::string&,
                           bool) override {}
  bool IsCollisionAllowed(const std::string& a,
                          const std::string& b) const override {
    return base_->IsCollisionAllowed(a, b);
  }
  automsgs::msgs::moveit_msgs::AllowedCollisionMatrix GetAllowedCollisionMatrix() const override {
    return base_->GetAllowedCollisionMatrix();
  }
  void SetAllowedCollisionMatrix(const automsgs::msgs::moveit_msgs::AllowedCollisionMatrix&) override {}
  void SetCollisionDetector(
      std::shared_ptr<common::CollisionInterface>) override {}
  void SetLinkTree(std::shared_ptr<const model::LinkForwardKinematicsTree>) override {}
  void SetOccupiedPoints(std::vector<OccupiedPoint>, double) override {}
  void ClearOccupiedPoints() override {}
  void ClearWorldObjects() override {}
  void ClearAttachedObjects() override {}
  std::vector<OccupiedPoint> OccupiedPoints() const override {
    return base_->OccupiedPoints();
  }
  double OccupancyResolution() const override {
    return base_->OccupancyResolution();
  }

 private:
  const PlanningScene* base_;
  std::vector<automsgs::msgs::moveit_msgs::CollisionObject> objects_;
};

}  // namespace

std::shared_ptr<SimplePlanningScene> SimplePlanningScene::Snapshot() const {
  auto copy = std::make_shared<SimplePlanningScene>();
  std::shared_lock lock(mutex_);
  copy->current_ = current_;
  copy->objects_ = objects_;
  copy->attached_ = attached_;
  copy->acm_ = acm_;
  copy->detector_ = detector_;
  copy->link_tree_ = link_tree_;
  copy->occupied_ = occupied_;
  copy->occupancy_resolution_ = occupancy_resolution_;
  copy->collision_revision_ = collision_revision_;
  return copy;
}

void SimplePlanningScene::ApplyDiff(const SceneDiff& diff) {
  std::unique_lock lock(mutex_);
  if (diff.clear_world) objects_.clear();
  if (diff.clear_attached) attached_.clear();
  for (const auto& id : diff.remove) objects_.erase(id);
  for (const auto& object : diff.add) AddLocked(object);
  if (diff.has_robot_state) current_ = diff.robot_state;
  for (const auto& id : diff.detach) DetachLocked(id);
  for (const auto& object : diff.attach) AttachLocked(object);
  if (diff.clear_occupancy) occupied_.clear();
  if (diff.has_occupancy) {
    occupied_ = diff.occupied;
    occupancy_resolution_ =
        diff.occupancy_resolution > 1e-6 ? diff.occupancy_resolution : 0.05;
  }
  if (diff.clear_world || diff.clear_attached || !diff.remove.empty() ||
      diff.clear_occupancy || diff.has_occupancy)
    ++collision_revision_;
}

void SimplePlanningScene::SetCurrentState(const automsgs::msgs::sensor_msgs::JointState& state) {
  std::unique_lock lock(mutex_);
  current_ = state;
}

automsgs::msgs::sensor_msgs::JointState SimplePlanningScene::GetCurrentState() const {
  std::shared_lock lock(mutex_);
  return current_;
}

void SimplePlanningScene::AddCollisionObject(const automsgs::msgs::moveit_msgs::CollisionObject& object) {
  std::unique_lock lock(mutex_);
  AddLocked(object);
}

void SimplePlanningScene::AddLocked(
    automsgs::msgs::moveit_msgs::CollisionObject copy) {
  if (HasMesh(copy)) {
    UpdateMeshAabb(&copy);
  }
  const std::string id = copy.id();
  ++collision_revision_;
  objects_[id] = std::move(copy);
  attached_.erase(id);
}

void SimplePlanningScene::RemoveCollisionObject(const std::string& id) {
  std::unique_lock lock(mutex_);
  if (objects_.erase(id)) ++collision_revision_;
}

void SimplePlanningScene::AttachObject(const automsgs::msgs::moveit_msgs::AttachedCollisionObject& attached) {
  std::unique_lock lock(mutex_);
  AttachLocked(attached);
}

void SimplePlanningScene::AttachLocked(
    const automsgs::msgs::moveit_msgs::AttachedCollisionObject& attached) {
  ++collision_revision_;
  const std::string& oid = attached.object().id();
  objects_.erase(oid);
  attached_[oid] = attached;
}

bool SimplePlanningScene::TransferObject(
    const automsgs::msgs::moveit_msgs::AttachedCollisionObject& payload,
    bool attach, const automsgs::msgs::sensor_msgs::JointState& state,
    std::uint64_t expected_revision) {
  std::unique_lock lock(mutex_);
  const auto& id = payload.object().id();
  automsgs::msgs::geometry_msgs::Pose link;
  if (expected_revision != collision_revision_ || !link_tree_ || id.empty() ||
      !state.position_size() || state.position_size() != state.name_size() ||
      !std::all_of(state.position().begin(), state.position().end(),
                   [](double value) { return std::isfinite(value); }) ||
      !link_tree_->GetLinkPose(state, payload.link_name(), &link))
    return false;
  if (attach) {
    const auto found = objects_.find(id);
    if (found == objects_.end() ||
        (!HasPrimitive(found->second) && !HasMesh(found->second)))
      return false;
    auto attached = payload;
    *attached.mutable_object() =
        TransformAttached(found->second, model::InversePose(link));
    AttachLocked(attached);
  } else {
    const auto found = attached_.find(id);
    if (found == attached_.end() ||
        found->second.link_name() != payload.link_name())
      return false;
    objects_[id] = TransformAttached(found->second.object(), link);
    attached_.erase(found);
    ++collision_revision_;
  }
  return true;
}

void SimplePlanningScene::DetachObject(const std::string& object_id) {
  std::unique_lock lock(mutex_);
  DetachLocked(object_id);
}

void SimplePlanningScene::DetachLocked(const std::string& object_id) {
  const auto it = attached_.find(object_id);
  if (it == attached_.end()) {
    return;
  }
  automsgs::msgs::moveit_msgs::CollisionObject world = it->second.object();
  if (link_tree_ && !link_tree_->LinkNames().empty()) {
    automsgs::msgs::geometry_msgs::Pose link;
    if (!link_tree_->GetLinkPose(current_, it->second.link_name(), &link)) return;
    world = TransformAttached(world, link);
  } else {
    const auto ee = EstimateEndEffectorPosition(current_);
    TranslateObject(&world, ee.x, ee.y, ee.z);
  }
  ++collision_revision_;
  objects_[object_id] = std::move(world);
  attached_.erase(it);
}

std::vector<automsgs::msgs::moveit_msgs::AttachedCollisionObject> SimplePlanningScene::GetAttachedObjects()
    const {
  std::shared_lock lock(mutex_);
  std::vector<automsgs::msgs::moveit_msgs::AttachedCollisionObject> out;
  out.reserve(attached_.size());
  for (const auto& kv : attached_) {
    out.push_back(kv.second);
  }
  return out;
}

bool SimplePlanningScene::GetWorldAndAttachedObjects(
    const automsgs::msgs::sensor_msgs::JointState& state,
    std::vector<automsgs::msgs::moveit_msgs::CollisionObject>* objects) const {
  objects->reserve(objects_.size() + attached_.size());
  for (const auto& kv : objects_) objects->push_back(kv.second);
  if (attached_.empty()) return true;
  std::unordered_map<std::string, automsgs::msgs::geometry_msgs::Pose> poses;
  const bool use_fk = link_tree_ && !link_tree_->LinkNames().empty();
  if (use_fk && !link_tree_->ComputeAllLinkPoses(state, &poses)) return false;
  for (const auto& kv : attached_) {
    auto world = kv.second.object();
    if (use_fk) {
      const auto pit = poses.find(kv.second.link_name());
      if (pit == poses.end()) return false;
      world = TransformAttached(world, pit->second);
    } else {
      const Vec3 ee = EstimateEndEffectorPosition(state);
      TranslateObject(&world, ee.x, ee.y, ee.z);
    }
    objects->push_back(std::move(world));
  }
  return true;
}

bool SimplePlanningScene::CheckOccupancy(const automsgs::msgs::sensor_msgs::JointState& state) const {
  std::vector<OccupiedPoint> occupied;
  double resolution = 0.05;
  std::shared_ptr<const model::LinkForwardKinematicsTree> link_tree;
  automsgs::msgs::sensor_msgs::JointState full_state;
  {
    std::shared_lock lock(mutex_);
    if (occupied_.empty()) {
      return false;
    }
    occupied = occupied_;
    resolution = occupancy_resolution_;
    link_tree = link_tree_;
    full_state = WithOtherJointPositions(state, current_);
  }
  const double r = std::max(0.02, resolution * 0.75);
  const double rr = r * r;
  const auto hits = [&](double x, double y, double z) {
    for (const auto& p : occupied) {
      const double dx = x - p.x;
      const double dy = y - p.y;
      const double dz = z - p.z;
      if (dx * dx + dy * dy + dz * dz <= rr) {
        return true;
      }
    }
    return false;
  };
  // Prefer full-chain FK so any link touching an occupied voxel is caught.
  if (link_tree && !link_tree->LinkNames().empty()) {
    std::unordered_map<std::string, automsgs::msgs::geometry_msgs::Pose>
        poses;
    if (link_tree->ComputeAllLinkPoses(full_state, &poses)) {
      for (const auto& kv : poses) {
        const auto& p = kv.second.position();
        if (hits(p.x(), p.y(), p.z())) {
          return true;
        }
      }
      return false;
    }
  }
  // Fallback for scenes without a kinematic tree (e.g. unit-test models).
  const Vec3 ee = EstimateEndEffectorPosition(state);
  return hits(ee.x, ee.y, ee.z);
}

bool SimplePlanningScene::IsStateValid(const automsgs::msgs::sensor_msgs::JointState& state) const {
  return !CheckCollision(state);
}

PlanningScene::CollisionInfo SimplePlanningScene::CheckCollisionDetailed(
    const automsgs::msgs::sensor_msgs::JointState& group) const {
  automsgs::msgs::sensor_msgs::JointState state;
  CollisionInfo info;
  // OverlayScene consults live touch permissions and occupancy. A concurrent
  // scene change must never turn a mixed-revision query into a clearance.
  const auto revision = CollisionRevision();
  if (CheckOccupancy(group)) {
    info.set_collision(true);
    info.set_contact_body_a("robot");
    info.set_contact_body_b("occupancy");
    return info;
  }
  std::shared_ptr<common::CollisionInterface> detector;
  std::vector<automsgs::msgs::moveit_msgs::CollisionObject> objects;
  {
    std::shared_lock lock(mutex_);
    state = WithOtherJointPositions(group, current_);
    detector = detector_;
    if (!GetWorldAndAttachedObjects(state, &objects)) {
      info.set_collision(true);
      return info;
    }
  }
  if (!detector) {
    info.set_collision(revision != CollisionRevision());
    return info;
  }
  OverlayScene overlay(this, std::move(objects));
  const auto world = detector->CheckRobotWorld(state, overlay);
  if (world.collision() &&
      !IsCollisionAllowed(world.contact_body_a(), world.contact_body_b())) {
    info.set_collision(true);
    info.set_contact_body_a(world.contact_body_a());
    info.set_contact_body_b(world.contact_body_b());
    return info;
  }
  const auto self = detector->CheckRobotSelf(state, this);
  if (self.collision() &&
      !IsCollisionAllowed(self.contact_body_a(), self.contact_body_b())) {
    info.set_collision(true);
    info.set_contact_body_a(self.contact_body_a());
    info.set_contact_body_b(self.contact_body_b());
  }
  if (revision != CollisionRevision()) info.set_collision(true);
  return info;
}

bool SimplePlanningScene::CheckCollision(const automsgs::msgs::sensor_msgs::JointState& state) const {
  return CheckCollisionDetailed(state).collision();
}

PlanningScene::DistanceInfo SimplePlanningScene::DistanceRobotWorld(
    const automsgs::msgs::sensor_msgs::JointState& group) const {
  automsgs::msgs::sensor_msgs::JointState state;
  DistanceInfo info;
  const auto revision = CollisionRevision();
  std::shared_ptr<common::CollisionInterface> detector;
  std::vector<automsgs::msgs::moveit_msgs::CollisionObject> objects;
  {
    std::shared_lock lock(mutex_);
    state = WithOtherJointPositions(group, current_);
    detector = detector_;
    if (!GetWorldAndAttachedObjects(state, &objects)) {
      info.set_collision(true);
      return info;
    }
  }
  if (!detector) {
    info.set_collision(CheckCollision(group));
    info.set_distance(info.collision() ? 0.0 : 1e3);
    return info;
  }
  OverlayScene overlay(this, std::move(objects));
  const auto d = detector->DistanceRobotWorld(state, overlay);
  if (revision != CollisionRevision()) {
    info.set_collision(true);
    return info;
  }
  info.set_distance(d.distance());
  info.set_collision(d.collision());
  info.set_nearest_body_a(d.nearest_body_a());
  info.set_nearest_body_b(d.nearest_body_b());
  info.set_nearest_point_x(d.nearest_point_x());
  info.set_nearest_point_y(d.nearest_point_y());
  info.set_nearest_point_z(d.nearest_point_z());
  return info;
}

bool SimplePlanningScene::IsPathValid(
    const automsgs::msgs::trajectory_msgs::JointTrajectory& trajectory) const {
  if (!trajectory.points_size()) return false;
  for (int i = 0; i < trajectory.points_size(); ++i) {
    const auto& point = trajectory.points(i);
    if (!point.positions_size() ||
        (trajectory.joint_names_size() &&
         point.positions_size() != trajectory.joint_names_size()) ||
        !std::all_of(point.positions().begin(), point.positions().end(),
                     [](double q) { return std::isfinite(q); }) ||
        !IsStateValid(MakeJointStateFromPoint(trajectory, i))) {
      return false;
    }
  }
  return true;
}

bool SimplePlanningScene::IsPathValidDense(
    const automsgs::msgs::trajectory_msgs::JointTrajectory& trajectory, int segments_per_edge) const {
  if (!IsPathValid(trajectory)) {
    return false;
  }
  for (int i = 0; i + 1 < trajectory.points_size(); ++i) {
    const automsgs::msgs::sensor_msgs::JointState a = MakeJointStateFromPoint(trajectory, i);
    const automsgs::msgs::sensor_msgs::JointState b = MakeJointStateFromPoint(trajectory, i + 1);
    const int segs = JointEdgeSegments(a.position(), b.position(),
                                       std::max(1, segments_per_edge));
    if (!segs) return false;
    const int dof = a.position_size();
    for (int s = 1; s < segs; ++s) {
      const double t = static_cast<double>(s) / static_cast<double>(segs);
      automsgs::msgs::sensor_msgs::JointState mid = a;
      for (int j = 0; j < dof; ++j) {
        mid.set_position(j, a.position(j) + t * (b.position(j) - a.position(j)));
      }
      if (!IsStateValid(mid)) {
        return false;
      }
    }
  }
  return true;
}

std::shared_ptr<const model::LinkForwardKinematicsTree> SimplePlanningScene::GetLinkTree()
    const {
  std::shared_lock lock(mutex_);
  return link_tree_;
}

std::vector<automsgs::msgs::moveit_msgs::CollisionObject> SimplePlanningScene::GetCollisionObjects() const {
  std::shared_lock lock(mutex_);
  std::vector<automsgs::msgs::moveit_msgs::CollisionObject> out;
  out.reserve(objects_.size());
  for (const auto& kv : objects_) {
    out.push_back(kv.second);
  }
  return out;
}

void SimplePlanningScene::SetAllowedCollision(const std::string& a,
                                              const std::string& b,
                                              bool allowed) {
  std::unique_lock lock(mutex_);
  ++collision_revision_;
  if (allowed) {
    acm_[a].insert(b);
    acm_[b].insert(a);
  } else {
    if (acm_.count(a)) {
      acm_[a].erase(b);
    }
    if (acm_.count(b)) {
      acm_[b].erase(a);
    }
  }
}

bool SimplePlanningScene::IsCollisionAllowed(const std::string& a,
                                             const std::string& b) const {
  std::shared_lock lock(mutex_);
  const auto it = acm_.find(a);
  if (it != acm_.end() && it->second.count(b)) return true;
  // Touch permissions belong to an attachment, never to the persistent ACM.
  const auto touches = [&](const std::string& id, const std::string& link) {
    const auto found = attached_.find(id);
    if (found == attached_.end()) return false;
    const auto& obj = found->second;
    return obj.link_name() == link ||
           std::find(obj.touch_links().begin(), obj.touch_links().end(), link) !=
               obj.touch_links().end();
  };
  return touches(a, b) || touches(b, a);
}

automsgs::msgs::moveit_msgs::AllowedCollisionMatrix SimplePlanningScene::GetAllowedCollisionMatrix() const {
  std::shared_lock lock(mutex_);
  automsgs::msgs::moveit_msgs::AllowedCollisionMatrix matrix;
  std::vector<std::string> names;
  names.reserve(acm_.size());
  for (const auto& kv : acm_) {
    names.push_back(kv.first);
  }
  std::sort(names.begin(), names.end());
  for (const auto& n : names) {
    matrix.add_entry_names(n);
  }
  const int n = static_cast<int>(names.size());
  for (int i = 0; i < n; ++i) {
    auto* row = matrix.add_entry_values();
    for (int j = 0; j < n; ++j) {
      const auto it = acm_.find(names[static_cast<std::size_t>(i)]);
      const bool enabled =
          it != acm_.end() &&
          it->second.count(names[static_cast<std::size_t>(j)]) > 0;
      row->add_enabled(enabled);
    }
  }
  return matrix;
}

void SimplePlanningScene::SetAllowedCollisionMatrix(
    const automsgs::msgs::moveit_msgs::AllowedCollisionMatrix& matrix) {
  std::unique_lock lock(mutex_);
  ++collision_revision_;
  acm_.clear();
  const int n = matrix.entry_names_size();
  for (int i = 0; i < n; ++i) {
    if (i >= matrix.entry_values_size()) {
      break;
    }
    const auto& row = matrix.entry_values(i);
    for (int j = 0; j < n && j < row.enabled_size(); ++j) {
      if (!row.enabled(j)) {
        continue;
      }
      const std::string& a = matrix.entry_names(i);
      const std::string& b = matrix.entry_names(j);
      acm_[a].insert(b);
      acm_[b].insert(a);
    }
  }
  for (int i = 0; i < matrix.default_entry_names_size(); ++i) {
    if (i >= matrix.default_entry_values_size()) {
      break;
    }
    if (!matrix.default_entry_values(i)) {
      continue;
    }
    // default_entry: allow against all known names.
    const std::string& a = matrix.default_entry_names(i);
    for (int j = 0; j < n; ++j) {
      const std::string& b = matrix.entry_names(j);
      acm_[a].insert(b);
      acm_[b].insert(a);
    }
  }
}

void SimplePlanningScene::SetCollisionDetector(
    std::shared_ptr<common::CollisionInterface> detector) {
  std::unique_lock lock(mutex_);
  ++collision_revision_;
  detector_ = std::move(detector);
}

void SimplePlanningScene::SetLinkTree(
    std::shared_ptr<const model::LinkForwardKinematicsTree> tree) {
  std::unique_lock lock(mutex_);
  ++collision_revision_;
  link_tree_ = std::move(tree);
}

void SimplePlanningScene::SetOccupiedPoints(std::vector<OccupiedPoint> points,
                                            double resolution) {
  std::unique_lock lock(mutex_);
  ++collision_revision_;
  occupied_ = std::move(points);
  occupancy_resolution_ = resolution > 1e-6 ? resolution : 0.05;
}

void SimplePlanningScene::ClearOccupiedPoints() {
  std::unique_lock lock(mutex_);
  ++collision_revision_;
  occupied_.clear();
}

void SimplePlanningScene::ClearWorldObjects() {
  std::unique_lock lock(mutex_);
  ++collision_revision_;
  objects_.clear();
}

void SimplePlanningScene::ClearAttachedObjects() {
  std::unique_lock lock(mutex_);
  ++collision_revision_;
  attached_.clear();
}

std::vector<OccupiedPoint> SimplePlanningScene::OccupiedPoints() const {
  std::shared_lock lock(mutex_);
  return occupied_;
}

double SimplePlanningScene::OccupancyResolution() const {
  std::shared_lock lock(mutex_);
  return occupancy_resolution_;
}

}  // namespace scene
}  // namespace automanip
