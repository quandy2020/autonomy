/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/motion/execution/joint_trajectory_controller.hpp"

#include "autonomy/common/logging.hpp"
#include "automanip/constants.hpp"
#include "autolink/plugin_manager/plugin_manager.hpp"

namespace automanip {
namespace execution {

bool JointTrajectoryController::Init(const std::string& controller_id) {
  controller_id_ = controller_id;
  if (topic_.empty()) {
    SetTopic(kJointTrajectoryTopic);
  }
  if (!writer_ || !cancel_writer_) {
    AERROR << "Missing trajectory or cancellation writer for " << topic_;
    return false;
  }
  AINFO << "JointTrajectoryController id=" << controller_id_
        << " topic=" << topic_;
  return true;
}

void JointTrajectoryController::SetNode(
    const std::shared_ptr<autolink::Node>& node) {
  node_ = node;
  SetTopic(topic_);
}

void JointTrajectoryController::SetTopic(const std::string& topic) {
  topic_ = topic;
  writer_.reset();
  cancel_writer_.reset();
  if (node_ && !topic_.empty()) {
    cancel_writer_ = node_->CreateWriter<automsgs::msgs::std_msgs::Bool>(
        topic_ + "/cancel");
    writer_ = node_->CreateWriter<
        automsgs::msgs::trajectory_msgs::JointTrajectory>(topic_);
  }
}

bool JointTrajectoryController::FollowJointTrajectory(
    const automsgs::msgs::trajectory_msgs::JointTrajectory& joint_trajectory) {
  if (joint_trajectory.points_size() == 0) {
    return false;
  }
  active_ = true;
  if (!writer_) {
    AWARN << "JointTrajectoryController: no writer; drop trajectory size="
          << joint_trajectory.points_size();
    active_ = false;
    return false;
  }
  if (!writer_->Write(joint_trajectory)) {
    active_ = false;
    return false;
  }
  int n_effort = 0;
  for (int i = 0; i < joint_trajectory.points_size(); ++i) {
    if (joint_trajectory.points(i).effort_size() > 0) {
      ++n_effort;
    }
  }
  AINFO << "JointTrajectoryController published points="
        << joint_trajectory.points_size() << " with_effort=" << n_effort
        << " topic=" << topic_;
  if (command_listener_) command_listener_(joint_trajectory);
  active_ = false;
  return true;
}

void JointTrajectoryController::Cancel() { CancelForReplan(); }

bool JointTrajectoryController::CancelForReplan() {
  automsgs::msgs::std_msgs::Bool stop;
  stop.set_data(true);
  const bool sent = cancel_writer_ && cancel_writer_->Write(stop);
  if (!sent) {
    AERROR << "Failed to publish trajectory cancellation on " << topic_;
  }
  if (cancel_listener_) cancel_listener_();
  active_ = false;
  return sent;
}

bool JointTrajectoryController::IsActive() const {
  return active_;
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(JointTrajectoryController,
                                        common::ControllerInterface);

}  // namespace execution
}  // namespace automanip
