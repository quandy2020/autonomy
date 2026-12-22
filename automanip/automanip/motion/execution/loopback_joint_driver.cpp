/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/motion/execution/loopback_joint_driver.hpp"

#include <algorithm>
#include <cmath>

#include "autolink/node/reader.hpp"
#include "autonomy/common/logging.hpp"
#include "automanip/constants.hpp"
#include "automanip/model/joint_state_utilities.hpp"

namespace automanip {
namespace execution {
namespace {

std::vector<double> Interpolate(const std::vector<double>& a,
                                const std::vector<double>& b, double u) {
  std::vector<double> q(a.size());
  const double t = std::clamp(u, 0.0, 1.0);
  for (std::size_t i = 0; i < a.size(); ++i) {
    const double end = i < b.size() ? b[i] : a[i];
    q[i] = a[i] + (end - a[i]) * t;
  }
  return q;
}

std::vector<double> PointPositions(
    const automsgs::msgs::trajectory_msgs::JointTrajectory& traj, int index,
    const std::vector<std::string>& names,
    const std::vector<double>& fallback) {
  std::vector<double> q = fallback;
  if (index < 0 || index >= traj.points_size()) return q;
  const auto& pt = traj.points(index);
  for (int i = 0; i < traj.joint_names_size() && i < pt.positions_size(); ++i) {
    const auto it =
        std::find(names.begin(), names.end(), traj.joint_names(i));
    if (it == names.end()) continue;
    q[static_cast<std::size_t>(std::distance(names.begin(), it))] =
        pt.positions(i);
  }
  return q;
}

}  // namespace

LoopbackJointDriver::~LoopbackJointDriver() { Stop(); }

void LoopbackJointDriver::SetJointNames(std::vector<std::string> names) {
  std::lock_guard<std::mutex> lock(mutex_);
  names_ = std::move(names);
  if (positions_.size() != names_.size()) {
    positions_.assign(names_.size(), 0.0);
  }
}

void LoopbackJointDriver::SetPositions(const std::vector<double>& positions) {
  std::lock_guard<std::mutex> lock(mutex_);
  for (std::size_t i = 0; i < positions_.size() && i < positions.size(); ++i) {
    positions_[i] = positions[i];
  }
}

bool LoopbackJointDriver::Init(
    const std::shared_ptr<autolink::Node>& node,
    const std::string& trajectory_topic,
    const std::string& joint_states_topic) {
  node_ = node;
  const std::string traj =
      trajectory_topic.empty() ? kJointTrajectoryTopic : trajectory_topic;
  const std::string js =
      joint_states_topic.empty() ? kJointStatesTopic : joint_states_topic;
  if (!node_) {
    AWARN << "LoopbackJointDriver: no node; use HandleTrajectory/Step";
    return true;
  }
  js_writer_ =
      node_->CreateWriter<automsgs::msgs::sensor_msgs::JointState>(js);
  traj_reader_ = node_->CreateReader<
      automsgs::msgs::trajectory_msgs::JointTrajectory>(
      traj,
      [this](const std::shared_ptr<
             automsgs::msgs::trajectory_msgs::JointTrajectory>& msg) {
        if (msg) HandleTrajectory(*msg);
      });
  cancel_reader_ = node_->CreateReader<automsgs::msgs::std_msgs::Bool>(
      traj + "/cancel",
      [this](const std::shared_ptr<automsgs::msgs::std_msgs::Bool>& msg) {
        if (msg && msg->data()) HandleCancel();
      });
  if (!js_writer_ || !traj_reader_ || !cancel_reader_) {
    AERROR << "LoopbackJointDriver: subscribe/publish failed traj=" << traj
           << " js=" << js;
    return false;
  }
  AINFO << "LoopbackJointDriver listening " << traj << " publishing " << js;
  return true;
}

void LoopbackJointDriver::HandleTrajectory(
    const automsgs::msgs::trajectory_msgs::JointTrajectory& trajectory) {
  std::lock_guard<std::mutex> lock(mutex_);
  trajectory_ = trajectory;
  start_ = Clock::now();
  following_ = trajectory.points_size() > 0;
  canceled_ = false;
}

void LoopbackJointDriver::HandleCancel() {
  std::lock_guard<std::mutex> lock(mutex_);
  following_ = false;
  trajectory_.Clear();
  canceled_ = true;
}

automsgs::msgs::sensor_msgs::JointState LoopbackJointDriver::SampleLocked(
    Clock::time_point now) const {
  automsgs::msgs::sensor_msgs::JointState state;
  SetJointState(&state, names_, positions_);
  if (!following_ || trajectory_.points_size() == 0 || names_.empty()) {
    return state;
  }
  const double t =
      std::chrono::duration<double>(now - start_).count();
  const int n = trajectory_.points_size();
  int hi = 0;
  while (hi + 1 < n && GetTrajectoryPointTimeSeconds(trajectory_, hi + 1) <= t) {
    ++hi;
  }
  const int lo = hi;
  if (hi + 1 >= n || t >= GetTrajectoryPointTimeSeconds(trajectory_, n - 1)) {
    SetJointState(&state, names_,
                  PointPositions(trajectory_, n - 1, names_, positions_));
    return state;
  }
  const double t0 = GetTrajectoryPointTimeSeconds(trajectory_, lo);
  const double t1 = GetTrajectoryPointTimeSeconds(trajectory_, lo + 1);
  const double u = (t1 - t0) > 1e-9 ? (t - t0) / (t1 - t0) : 1.0;
  const auto a = PointPositions(trajectory_, lo, names_, positions_);
  const auto b = PointPositions(trajectory_, lo + 1, names_, positions_);
  SetJointState(&state, names_, Interpolate(a, b, u));
  return state;
}

automsgs::msgs::sensor_msgs::JointState LoopbackJointDriver::Step(
    Clock::time_point now, bool publish) {
  automsgs::msgs::sensor_msgs::JointState state;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    state = SampleLocked(now);
    positions_.assign(state.position().begin(), state.position().end());
    if (following_ && trajectory_.points_size() > 0) {
      const double t = std::chrono::duration<double>(now - start_).count();
      const double end =
          GetTrajectoryPointTimeSeconds(trajectory_, trajectory_.points_size() - 1);
      if (t >= end) following_ = false;
    }
  }
  if (publish) Publish(state);
  return state;
}

automsgs::msgs::sensor_msgs::JointState LoopbackJointDriver::Current() const {
  std::lock_guard<std::mutex> lock(mutex_);
  automsgs::msgs::sensor_msgs::JointState state;
  SetJointState(&state, names_, positions_);
  return state;
}

bool LoopbackJointDriver::Following() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return following_;
}

void LoopbackJointDriver::Publish(
    const automsgs::msgs::sensor_msgs::JointState& state) {
  if (js_writer_) js_writer_->Write(state);
  if (sink_) sink_(state);
}

void LoopbackJointDriver::Start() {
  if (running_.exchange(true)) return;
  worker_ = std::thread([this] {
    while (running_) {
      Step(Clock::now(), true);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });
}

void LoopbackJointDriver::Stop() {
  running_ = false;
  if (worker_.joinable()) worker_.join();
  traj_reader_.reset();
  cancel_reader_.reset();
  js_writer_.reset();
}

}  // namespace execution
}  // namespace automanip
