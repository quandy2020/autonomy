/*
 * Copyright 2026 The Openbot Authors
 *
 * Publishes planned joint trajectories on the configured transport topic.
 */

#pragma once

#include <atomic>
#include <automsgs/msgs/std_msgs/bool.pb.h>

#include <functional>
#include <memory>
#include <string>

#include "autolink/node/node.hpp"
#include "autolink/node/writer.hpp"
#include "automanip/common/controller_interface.hpp"

#include <automsgs/msgs/trajectory_msgs/joint_trajectory.pb.h>

namespace automanip {
namespace execution {

/**
 * @brief Controller that publishes JointTrajectory on a transport topic
 *        (e.g. arm_controller/joint_trajectory).
 */
class JointTrajectoryController : public common::ControllerInterface {
 public:
  /**
   * @brief Bind writer identity; requires SetNode before Execute.
   * @param[in] controller_id Logical controller name.
   * @return true if initialization succeeds.
   */
  bool Init(const std::string& controller_id) override;

  /**
   * @brief Publish @p joint_trajectory on the configured topic.
   * @param[in] joint_trajectory Joint-space path to send.
   * @return true if the message was written successfully.
   */
  bool FollowJointTrajectory(
      const automsgs::msgs::trajectory_msgs::JointTrajectory& joint_trajectory)
      override;

  /** @brief Publish a best-effort stop request on the trajectory cancel topic. */
  void Cancel() override;
  bool CancelForReplan() override;

  /** @brief Whether a publish goal is marked active. */
  bool IsActive() const override;

  /**
   * @brief Attach the node used to create the trajectory writer.
   * @param[in] node Shared node handle.
   */
  void SetNode(const std::shared_ptr<autolink::Node>& node);

  /**
   * @brief Override the JointTrajectory topic name.
   * @param[in] topic Fully-qualified topic.
   */
  void SetTopic(const std::string& topic);

  using CommandListener = std::function<void(
      const automsgs::msgs::trajectory_msgs::JointTrajectory&)>;
  using CancelListener = std::function<void()>;
  void SetCommandListener(CommandListener listener) {
    command_listener_ = std::move(listener);
  }
  void SetCancelListener(CancelListener listener) {
    cancel_listener_ = std::move(listener);
  }

 private:
  std::string controller_id_;
  std::string topic_;
  std::shared_ptr<autolink::Node> node_;
  std::shared_ptr<
      autolink::Writer<automsgs::msgs::trajectory_msgs::JointTrajectory>>
      writer_;
  std::shared_ptr<autolink::Writer<automsgs::msgs::std_msgs::Bool>> cancel_writer_;
  CommandListener command_listener_;
  CancelListener cancel_listener_;
  std::atomic<bool> active_{false};
};

}  // namespace execution
}  // namespace automanip
