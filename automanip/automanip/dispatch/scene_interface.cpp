/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/dispatch/scene_interface.hpp"

#include "automanip/motion/scene/planning_scene.hpp"

namespace automanip {
namespace dispatch {

PlanningSceneInterface::PlanningSceneInterface(ManipulationServer* server)
    : server_(server) {}

bool PlanningSceneInterface::AddCollisionObjects(
    const std::vector<automsgs::msgs::moveit_msgs::CollisionObject>& objects) {
  if (!server_ || !server_->scene()) return false;
  for (const auto& object : objects) server_->scene()->AddCollisionObject(object);
  return true;
}

bool PlanningSceneInterface::RemoveCollisionObjects(
    const std::vector<std::string>& ids) {
  if (!server_ || !server_->scene()) return false;
  for (const auto& id : ids) server_->scene()->RemoveCollisionObject(id);
  return true;
}

bool PlanningSceneInterface::AttachObject(
    const automsgs::msgs::moveit_msgs::AttachedCollisionObject& object) {
  if (!server_ || !server_->scene()) return false;
  server_->scene()->AttachObject(object);
  return true;
}

bool PlanningSceneInterface::DetachObject(const std::string& object_id) {
  if (!server_ || !server_->scene()) return false;
  server_->scene()->DetachObject(object_id);
  return true;
}

std::vector<automsgs::msgs::moveit_msgs::CollisionObject>
PlanningSceneInterface::GetObjects() const {
  if (!server_ || !server_->scene()) return {};
  return server_->scene()->GetCollisionObjects();
}

automsgs::msgs::moveit_msgs::CollisionObject PlanningSceneInterface::GetObject(
    const std::string& id) const {
  for (const auto& object : GetObjects()) {
    if (object.id() == id) return object;
  }
  return {};
}

std::vector<automsgs::msgs::moveit_msgs::AttachedCollisionObject>
PlanningSceneInterface::GetAttachedObjects() const {
  if (!server_ || !server_->scene()) return {};
  return server_->scene()->GetAttachedObjects();
}

}  // namespace dispatch
}  // namespace automanip
