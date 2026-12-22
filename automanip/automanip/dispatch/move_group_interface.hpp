/*
 * Copyright 2026 The Openbot Authors
 *
 * In-process client API. Cross-process clients should use
 * /automanip/move Action.
 */

#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <automsgs/msgs/geometry_msgs/pose.pb.h>
#include <automsgs/msgs/moveit_msgs/attached_collision_object.pb.h>
#include <automsgs/msgs/moveit_msgs/constraints.pb.h>
#include <automsgs/msgs/moveit_msgs/trajectory_constraints.pb.h>
#include <automsgs/msgs/sensor_msgs/joint_state.pb.h>
#include <automsgs/msgs/trajectory_msgs/joint_trajectory.pb.h>

#include "autonomy/common/macros.hpp"
#include "automanip/common/planner_interface.hpp"
#include "automanip/manipulation_server.hpp"
#include "automanip/pipeline/pick_place.hpp"

namespace automanip {
namespace dispatch {

/**
 * @brief In-process MoveIt MoveGroupInterface analogue.
 *
 * Cross-process clients should use the /automanip/move Action.
 */
class MoveGroupInterface {
 public:
  AUTONOMY_SMART_PTR_DEFINITIONS(MoveGroupInterface)

  explicit MoveGroupInterface(ManipulationServer* server);

  void SetPlannerId(const std::string& planner_id);
  const std::string& GetPlannerId() const { return planner_id_; }

  void SetGroup(const std::string& group);
  const std::string& GetGroup() const { return group_; }

  void SetPlanningTime(double seconds);
  double GetPlanningTime() const { return pending_.pb.planning_time(); }

  void SetNumPlanningAttempts(int attempts);

  /** @brief Scale in (0, 1]; 0 restores the request default. */
  void SetMaxVelocityScalingFactor(double scale);
  void SetMaxAccelerationScalingFactor(double scale);
  double GetMaxVelocityScalingFactor() const {
    return pending_.pb.velocity_scale();
  }
  double GetMaxAccelerationScalingFactor() const {
    return pending_.pb.acceleration_scale();
  }

  void SetGoalJointTolerance(double tolerance);
  void SetGoalPositionTolerance(double tolerance);
  void SetGoalOrientationTolerance(double tolerance);
  void SetGoalTolerance(double tolerance);
  double GetGoalJointTolerance() const {
    return pending_.pb.goal_joint_tolerance();
  }
  double GetGoalPositionTolerance() const {
    return pending_.pb.goal_position_tolerance();
  }
  double GetGoalOrientationTolerance() const {
    return pending_.pb.goal_orientation_tolerance();
  }

  void SetWorkspace(double minx, double miny, double minz, double maxx,
                    double maxy, double maxz);

  void SetStartState(const automsgs::msgs::sensor_msgs::JointState& start);
  void SetStartStateToCurrentState();

  void SetPoseTarget(const automsgs::msgs::geometry_msgs::Pose& goal,
                     const std::string& link = "");
  bool SetPositionTarget(double x, double y, double z,
                         const std::string& link = "");
  bool SetRPYTarget(double roll, double pitch, double yaw,
                    const std::string& link = "");
  bool SetOrientationTarget(double x, double y, double z, double w,
                            const std::string& link = "");
  bool SetPoseTargets(
      const std::vector<automsgs::msgs::geometry_msgs::Pose>& poses,
      const std::string& link = "");
  void ClearPoseTarget(const std::string& link = "");
  void ClearPoseTargets();
  automsgs::msgs::geometry_msgs::Pose GetPoseTarget(
      const std::string& link = "") const;
  std::vector<automsgs::msgs::geometry_msgs::Pose> GetPoseTargets(
      const std::string& link = "") const;

  void SetPoseReferenceFrame(const std::string& frame);
  const std::string& GetPoseReferenceFrame() const { return pose_frame_; }
  bool SetEndEffectorLink(const std::string& link);
  const std::string& GetEndEffectorLink() const { return eef_link_; }
  std::string GetPlanningFrame() const;

  void SetJointValueTarget(const automsgs::msgs::sensor_msgs::JointState& goal);
  bool SetJointValueTarget(const std::map<std::string, double>& values);
  bool SetJointValueTarget(const std::vector<double>& values);
  bool SetJointValueTarget(const std::string& joint_name, double value);
  bool SetJointValueTarget(const automsgs::msgs::geometry_msgs::Pose& pose);
  bool SetApproximateJointValueTarget(
      const automsgs::msgs::geometry_msgs::Pose& pose);
  bool SetNamedTarget(const std::string& name);
  void RememberJointValues(const std::string& name);
  void RememberJointValues(
      const std::string& name,
      const automsgs::msgs::sensor_msgs::JointState& state);
  void ForgetJointValues(const std::string& name);
  std::vector<std::string> GetNamedTargets() const;
  std::map<std::string, double> GetNamedTargetValues(
      const std::string& name) const;
  void SetRandomTarget();
  automsgs::msgs::sensor_msgs::JointState GetJointValueTarget() const;

  void SetPathConstraints(
      const automsgs::msgs::moveit_msgs::Constraints& constraints);
  bool SetPathConstraints(const std::string& name);
  void RememberPathConstraints(const std::string& name);
  void RememberPathConstraints(
      const std::string& name,
      const automsgs::msgs::moveit_msgs::Constraints& constraints);
  void ForgetPathConstraints(const std::string& name);
  std::vector<std::string> GetKnownConstraints() const;
  automsgs::msgs::moveit_msgs::Constraints GetPathConstraints() const;
  void ClearPathConstraints();

  void SetPlanningPipelineId(const std::string& pipeline_id);
  const std::string& GetPlanningPipelineId() const;

  void SetTrajectoryConstraints(
      const automsgs::msgs::moveit_msgs::TrajectoryConstraints& constraints);
  automsgs::msgs::moveit_msgs::TrajectoryConstraints GetTrajectoryConstraints()
      const;
  void ClearTrajectoryConstraints();

  void AllowReplanning(bool flag);
  void SetReplanAttempts(std::uint32_t attempts);
  void AllowLooking(bool flag);
  void SetLookAroundAttempts(std::uint32_t attempts);
  void SetLookAroundSweep(std::function<bool()> sweep);
  void SetLookAroundPoses(
      const std::vector<automsgs::msgs::geometry_msgs::Pose>& poses);

  bool AttachObject(
      const automsgs::msgs::moveit_msgs::AttachedCollisionObject& object);
  bool AttachObject(const std::string& object_id, const std::string& link = "",
                    const std::vector<std::string>& touch_links = {});
  bool DetachObject(const std::string& object_id = "");

  std::vector<std::string> GetJointNames() const;
  std::vector<std::string> GetLinkNames() const;
  std::vector<double> GetCurrentJointValues() const;
  automsgs::msgs::geometry_msgs::Pose GetCurrentPose(
      const std::string& link = "") const;
  std::vector<double> GetCurrentRPY(const std::string& link = "") const;
  bool CheckStateValidity(
      const automsgs::msgs::sensor_msgs::JointState& state) const;

  ::automanip::proto::MotionPlanResponse PlanToJointTarget(
      const automsgs::msgs::sensor_msgs::JointState& goal);
  ::automanip::proto::MotionPlanResponse PlanToPoseTarget(
      const automsgs::msgs::geometry_msgs::Pose& goal);
  ::automanip::proto::MotionPlanResponse Plan();
  ::automanip::proto::MotionPlanResponse Execute(
      const ::automanip::proto::MotionPlanResponse& plan);
  ::automanip::proto::MotionPlanResponse Move();
  ::automanip::proto::MotionPlanResponse ComputeCartesianPath(
      const std::vector<automsgs::msgs::geometry_msgs::Pose>& waypoints);
  ::automanip::proto::MotionPlanResponse ComputeCartesianPath(
      const std::vector<automsgs::msgs::geometry_msgs::Pose>& waypoints,
      double eef_step, double jump_threshold = 0.0,
      bool avoid_collisions = true);
  ::automanip::proto::MotionPlanResponse PlanAndExecute(
      const planner::MotionPlanRequest& request);

  planner::TaskPlan PlanPickPlace(const planner::PickPlaceRequest& request,
                                  double timeout_seconds);
  ErrorCode Pick(const planner::PickPlaceRequest& request,
                 double timeout_seconds,
                 const ManipulationServer::ConfirmGrasp& confirm = {});
  ErrorCode Place(const planner::PickPlaceRequest& request,
                  double timeout_seconds,
                  const ManipulationServer::ConfirmGrasp& confirm = {});

  void Stop();
  automsgs::msgs::sensor_msgs::JointState GetCurrentState() const;

 private:
  planner::MotionPlanRequest MakeRequest() const;
  bool ApplyNamedState(const model::SrdfGroupState& state);
  automsgs::msgs::sensor_msgs::JointState MergeJointTarget(
      const std::map<std::string, double>& values) const;
  std::string PoseTargetLink(const std::string& link) const;
  void StorePoseTarget(const automsgs::msgs::geometry_msgs::Pose& pose,
                       const std::string& link, bool replace);
  bool SetIkJointTarget(const automsgs::msgs::geometry_msgs::Pose& pose,
                        bool approximate);

  ManipulationServer* server_ = nullptr;
  std::string planner_id_;
  std::string group_;
  std::string pose_frame_;
  std::string eef_link_;
  planner::MotionPlanRequest pending_;
  std::map<std::string, std::vector<automsgs::msgs::geometry_msgs::Pose>>
      pose_targets_;
  std::map<std::string, automsgs::msgs::sensor_msgs::JointState> remembered_;
  std::map<std::string, automsgs::msgs::moveit_msgs::Constraints>
      named_constraints_;
  std::atomic<bool> stop_{false};
};

}  // namespace dispatch
}  // namespace automanip
