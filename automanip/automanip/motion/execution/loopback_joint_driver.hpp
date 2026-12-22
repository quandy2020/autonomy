/*
 * Copyright 2026 The Openbot Authors
 *
 * Fake hardware: play JointTrajectory and publish joint_states.
 */

#pragma once

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "autolink/node/node.hpp"
#include "autolink/node/writer.hpp"

#include <automsgs/msgs/sensor_msgs/joint_state.pb.h>
#include <automsgs/msgs/std_msgs/bool.pb.h>
#include <automsgs/msgs/trajectory_msgs/joint_trajectory.pb.h>

namespace automanip {
namespace execution {

/**
 * @brief Loopback driver: consume trajectory + cancel, emit joint_states.
 *
 * Cancel freezes the current sample and keeps publishing (not a certified
 * e-stop). A later trajectory replaces the frozen goal.
 */
class LoopbackJointDriver {
 public:
  using Clock = std::chrono::steady_clock;
  using Sink = std::function<void(
      const automsgs::msgs::sensor_msgs::JointState&)>;

  ~LoopbackJointDriver();

  void SetJointNames(std::vector<std::string> names);
  void SetPositions(const std::vector<double>& positions);
  void SetSink(Sink sink) { sink_ = std::move(sink); }

  bool Init(const std::shared_ptr<autolink::Node>& node,
            const std::string& trajectory_topic,
            const std::string& joint_states_topic);

  void HandleTrajectory(
      const automsgs::msgs::trajectory_msgs::JointTrajectory& trajectory);
  void HandleCancel();

  /** @brief Advance interpolation to @p now and optionally publish. */
  automsgs::msgs::sensor_msgs::JointState Step(Clock::time_point now,
                                               bool publish = false);

  automsgs::msgs::sensor_msgs::JointState Current() const;
  bool Following() const;
  bool CancelRequested() const { return canceled_.load(); }

  void Start();
  void Stop();

 private:
  void Publish(const automsgs::msgs::sensor_msgs::JointState& state);
  automsgs::msgs::sensor_msgs::JointState SampleLocked(
      Clock::time_point now) const;

  std::vector<std::string> names_;
  std::vector<double> positions_;
  automsgs::msgs::trajectory_msgs::JointTrajectory trajectory_;
  Clock::time_point start_{};
  bool following_{false};
  std::atomic<bool> canceled_{false};
  std::atomic<bool> running_{false};
  Sink sink_;
  mutable std::mutex mutex_;
  std::thread worker_;
  std::shared_ptr<autolink::Node> node_;
  std::shared_ptr<void> traj_reader_;
  std::shared_ptr<void> cancel_reader_;
  std::shared_ptr<
      autolink::Writer<automsgs::msgs::sensor_msgs::JointState>>
      js_writer_;
};

}  // namespace execution
}  // namespace automanip
