/*
 * Copyright 2026 The Openbot Authors
 *
 * In-process PlanningSceneInterface analogue (no ROS services).
 */

#pragma once

#include <string>
#include <vector>

#include <automsgs/msgs/moveit_msgs/attached_collision_object.pb.h>
#include <automsgs/msgs/moveit_msgs/collision_object.pb.h>

#include "autonomy/common/macros.hpp"
#include "automanip/manipulation_server.hpp"

namespace automanip {
namespace dispatch {

/**
 * @brief Thin scene mutator bound to ManipulationServer (MoveIt
 * PlanningSceneInterface without ROS).
 */
class PlanningSceneInterface {
 public:
  AUTONOMY_SMART_PTR_DEFINITIONS(PlanningSceneInterface)

  explicit PlanningSceneInterface(ManipulationServer* server);

  bool AddCollisionObjects(
      const std::vector<automsgs::msgs::moveit_msgs::CollisionObject>& objects);
  bool RemoveCollisionObjects(const std::vector<std::string>& ids);
  bool AttachObject(
      const automsgs::msgs::moveit_msgs::AttachedCollisionObject& object);
  bool DetachObject(const std::string& object_id);
  std::vector<automsgs::msgs::moveit_msgs::CollisionObject> GetObjects() const;
  automsgs::msgs::moveit_msgs::CollisionObject GetObject(
      const std::string& id) const;
  std::vector<automsgs::msgs::moveit_msgs::AttachedCollisionObject>
  GetAttachedObjects() const;

 private:
  ManipulationServer* server_ = nullptr;
};

}  // namespace dispatch
}  // namespace automanip
