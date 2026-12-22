/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/motion/execution/joint_state_subscriber.hpp"

#include <automsgs/msgs/sensor_msgs/joint_state.pb.h>

#include <cmath>
#include <unordered_set>
#include <utility>

#include "autolink/node/reader.hpp"
#include "autonomy/common/logging.hpp"

namespace automanip {
namespace execution {

bool JointStateSubscriber::Init(const std::shared_ptr<autolink::Node>& node,
                                const std::string& topic) {
  node_ = node;
  topic_ = topic.empty() ? "/joint_states" : topic;
  if (!node_) {
    AWARN << "JointStateSubscriber: null node; use Update() injection";
    return true;
  }
  reader_ = node_->CreateReader<automsgs::msgs::sensor_msgs::JointState>(
      topic_,
      [this](const std::shared_ptr<automsgs::msgs::sensor_msgs::JointState>&
                 msg) {
        if (!msg) {
          return;
        }
        Update(*msg);
      });
  if (reader_) {
    AINFO << "JointStateSubscriber subscribed topic=" << topic_;
  } else {
    AERROR << "JointStateSubscriber: subscribe failed topic=" << topic_;
    return false;
  }
  return true;
}

void JointStateSubscriber::SetScene(
    std::shared_ptr<scene::PlanningScene> scene) {
  std::lock_guard<std::mutex> lock(mutex_);
  scene_ = std::move(scene);
}

void JointStateSubscriber::SetRequiredJoints(std::vector<std::string> joints) {
  std::lock_guard<std::mutex> lock(mutex_);
  required_joints_ = std::move(joints);
  latest_.Clear();
  received_ = {};
}

void JointStateSubscriber::SetCallback(Callback cb) {
  std::lock_guard<std::mutex> lock(mutex_);
  callback_ = std::move(cb);
}

void JointStateSubscriber::Update(const automsgs::msgs::sensor_msgs::JointState& state) {
  const int count = state.name_size();
  std::unordered_set<std::string> names;
  bool valid = count > 0 && state.position_size() == count &&
               (!state.velocity_size() || state.velocity_size() == count) &&
               (!state.effort_size() || state.effort_size() == count);
  for (int i = 0; valid && i < count; ++i) {
    valid = !state.name(i).empty() && names.insert(state.name(i)).second &&
            std::isfinite(state.position(i)) &&
            (!state.velocity_size() || std::isfinite(state.velocity(i))) &&
            (!state.effort_size() || std::isfinite(state.effort(i)));
  }
  Callback cb;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& joint : required_joints_) {
      if (!names.count(joint)) valid = false;
    }
    if (!valid) {
      latest_.Clear();
      received_ = {};
      return;
    }
    latest_ = state;
    received_ = std::chrono::steady_clock::now();
    if (scene_) scene_->SetCurrentState(state);
    cb = callback_;
  }
  if (cb) {
    cb(state);
  }
}

automsgs::msgs::sensor_msgs::JointState JointStateSubscriber::GetLatestJointState() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return latest_;
}

automsgs::msgs::sensor_msgs::JointState JointStateSubscriber::GetStateSince(
    std::chrono::steady_clock::time_point since) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (received_ < since) {
    return {};
  }
  return latest_;
}

bool JointStateSubscriber::HasFreshState(
    std::chrono::steady_clock::duration max_age) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (latest_.name_size() == 0 ||
      received_ == std::chrono::steady_clock::time_point{}) {
    return false;
  }
  return std::chrono::steady_clock::now() - received_ <= max_age;
}

}  // namespace execution
}  // namespace automanip
