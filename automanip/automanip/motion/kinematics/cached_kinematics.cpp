/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/motion/kinematics/cached_kinematics.hpp"

#include <iomanip>
#include <limits>
#include <sstream>
#include <utility>

#ifdef AUTOMANIP_HAS_KDL
#include "automanip/motion/kinematics/kdl_kinematics.hpp"
#else
#include "automanip/motion/kinematics/null_kinematics.hpp"
#endif

#include "autolink/plugin_manager/plugin_manager.hpp"

namespace automanip {
namespace kinematics {

CachedKinematics::CachedKinematics()
#ifdef AUTOMANIP_HAS_KDL
    : inner_(std::make_shared<KdlKinematics>()), cache_(256)
#else
    : inner_(std::make_shared<NullKinematics>()), cache_(256)
#endif
{
}

CachedKinematics::CachedKinematics(common::KinematicsInterface::SharedPtr inner,
                                   std::size_t cache_size)
    : inner_(std::move(inner)), cache_(cache_size > 0 ? cache_size : 1) {}

bool CachedKinematics::Init(const std::string& group,
                            const std::string& base_frame,
                            const std::string& tip_frame) {
  ClearCache();
  return inner_ && inner_->Init(group, base_frame, tip_frame);
}

bool CachedKinematics::GetJacobian(
    const automsgs::msgs::sensor_msgs::JointState& joints,
    Eigen::MatrixXd* jacobian) const {
  return inner_ && inner_->GetJacobian(joints, jacobian);
}

bool CachedKinematics::GetPositionFK(const automsgs::msgs::sensor_msgs::JointState& joints,
                                     automsgs::msgs::geometry_msgs::Pose* tip_pose) const {
  return inner_ && inner_->GetPositionFK(joints, tip_pose);
}

void CachedKinematics::ClearCache() const {
  std::lock_guard<std::mutex> lock(mutex_);
  cache_.Clear();
}

std::size_t CachedKinematics::CacheSize() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return cache_.size();
}

std::string CachedKinematics::BuildPoseCacheKey(
    const automsgs::msgs::geometry_msgs::Pose& pose,
    const automsgs::msgs::sensor_msgs::JointState& seed,
    const common::InverseKinematicsOptions& options) {
  // Do not let a hit for one elbow configuration mask another IK branch.
  std::ostringstream key;
  key.precision(std::numeric_limits<double>::max_digits10);
  key << pose.position().x() << ',' << pose.position().y() << ','
      << pose.position().z() << ':' << options.position_only();
  if (!options.position_only()) {
    key << ',' << pose.orientation().x() << ',' << pose.orientation().y()
        << ',' << pose.orientation().z() << ',' << pose.orientation().w();
  }
  key << ':';
  for (const auto& name : seed.name()) key << std::quoted(name);
  key << ':';
  for (double value : seed.position()) key << value << ',';
  key << ':';
  for (double value : options.consistency_limits()) key << value << ',';
  return key.str();
}

ErrorCode CachedKinematics::GetPositionIK(const automsgs::msgs::geometry_msgs::Pose& tip_pose,
                                          const automsgs::msgs::sensor_msgs::JointState& seed,
                                          const common::InverseKinematicsOptions& options,
                                          automsgs::msgs::sensor_msgs::JointState* solution) const {
  if (!inner_ || !solution) {
    return ErrorCode::NO_INVERSE_KINEMATICS_SOLUTION;
  }
  const std::string key = BuildPoseCacheKey(tip_pose, seed, options);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (automsgs::msgs::sensor_msgs::JointState* hit = cache_.Get(key)) {
      *solution = *hit;
      return ErrorCode::SUCCESS;
    }
  }
  const ErrorCode code =
      inner_->GetPositionIK(tip_pose, seed, options, solution);
  if (code == ErrorCode::SUCCESS) {
    std::lock_guard<std::mutex> lock(mutex_);
    cache_.Put(key, *solution);
  }
  return code;
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(CachedKinematics, common::KinematicsInterface);

}  // namespace kinematics
}  // namespace automanip
