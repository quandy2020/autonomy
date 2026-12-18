/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/motion/kinematics/kdl_kinematics.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>

#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolverpos_lma.hpp>
#include <kdl/chainiksolverpos_nr_jl.hpp>
#include <kdl/chainiksolvervel_pinv.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/frames.hpp>

#include <Eigen/Core>

#include "autonomy/common/logging.hpp"
#include "autolink/plugin_manager/plugin_manager.hpp"
#include "automanip/model/joint_state_utilities.hpp"

namespace automanip {
namespace kinematics {
namespace {

automsgs::msgs::geometry_msgs::Pose FrameToPose(const KDL::Frame& frame) {
  automsgs::msgs::geometry_msgs::Pose pose;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double w = 1.0;
  frame.M.GetQuaternion(x, y, z, w);
  SetPose(&pose, frame.p.x(), frame.p.y(), frame.p.z(), x, y, z, w);
  return pose;
}

KDL::Frame PoseToFrame(const automsgs::msgs::geometry_msgs::Pose& pose) {
  return KDL::Frame(
      KDL::Rotation::Quaternion(pose.orientation().x(), pose.orientation().y(),
                                pose.orientation().z(), pose.orientation().w()),
      KDL::Vector(pose.position().x(), pose.position().y(),
                  pose.position().z()));
}

}  // namespace

bool KdlKinematics::Init(const std::string& group, const std::string& base_frame,
                         const std::string& tip_frame) {
  group_ = group;
  base_frame_ = base_frame.empty() ? "base_link" : base_frame;
  tip_frame_ = tip_frame.empty() ? "tool0" : tip_frame;
  ready_ = false;
  return true;
}

bool KdlKinematics::LoadUrdf(const std::string& urdf_path) {
  ready_ = false;
  if (urdf_path.empty()) {
    AERROR << "KdlKinematics: empty URDF path";
    return false;
  }
  std::string error;
  if (!model::BuildKdlChainFromUrdfFile(urdf_path, base_frame_, tip_frame_, &model_,
                                   &error)) {
    AERROR << "KdlKinematics: " << error;
    return false;
  }
  ready_ = true;
  AINFO << "KdlKinematics ready group=" << group_
        << " joints=" << model_.joint_names.size() << " " << base_frame_ << "→"
        << tip_frame_;
  return true;
}

bool KdlKinematics::MapJoints(const automsgs::msgs::sensor_msgs::JointState& joints,
                              KDL::JntArray* q) const {
  if (!q || !ready_) {
    return false;
  }
  const int count = static_cast<int>(model_.joint_names.size());
  const auto ordered = joints.name_size()
                           ? GroupPositions(joints, model_.joint_names)
                           : joints;
  if (ordered.position_size() != count) return false;
  q->resize(count);
  for (int i = 0; i < count; ++i) {
    if (!std::isfinite(ordered.position(i))) return false;
    (*q)(i) = ordered.position(i);
  }
  return true;
}

bool KdlKinematics::GetPositionFK(const automsgs::msgs::sensor_msgs::JointState& joints,
                                  automsgs::msgs::geometry_msgs::Pose* tip_pose) const {
  if (!tip_pose || !ready_) {
    return false;
  }
  KDL::JntArray q;
  if (!MapJoints(joints, &q)) {
    return false;
  }
  KDL::ChainFkSolverPos_recursive fk(model_.chain);
  KDL::Frame tip;
  if (fk.JntToCart(q, tip) < 0) {
    return false;
  }
  *tip_pose = FrameToPose(tip);
  return true;
}

bool KdlKinematics::GetJacobian(
    const automsgs::msgs::sensor_msgs::JointState& joints,
    Eigen::MatrixXd* jacobian) const {
  KDL::JntArray q;
  if (!jacobian || !MapJoints(joints, &q) || !q.rows() ||
      joints.position_size() != static_cast<int>(q.rows()))
    return false;
  KDL::Jacobian chain(q.rows());
  KDL::ChainJntToJacSolver solver(model_.chain);
  if (solver.JntToJac(q, chain) < 0 || !chain.data.allFinite()) return false;
  Eigen::MatrixXd result = chain.data;
  const auto& names = model_.joint_names;
  for (int i = 0; i < joints.name_size(); ++i) {
    const auto it = std::find(names.begin(), names.end(), joints.name(i));
    if (it == names.end()) return false;
    result.col(i) = chain.data.col(it - names.begin());
  }
  jacobian->swap(result);
  return true;
}

bool KdlKinematics::SolveOnce(const automsgs::msgs::geometry_msgs::Pose& tip_pose, const KDL::JntArray& q_seed,
                              bool position_only, KDL::JntArray* q_out) const {
  KDL::Frame target = PoseToFrame(tip_pose);
  if (position_only) {
    Eigen::Matrix<double, 6, 1> weights;
    weights << 1.0, 1.0, 1.0, 1e-5, 1e-5, 1e-5;
    KDL::ChainIkSolverPos_LMA ik(model_.chain, weights, /*eps=*/1e-4,
                                 /*maxiter=*/200);
    return ik.CartToJnt(q_seed, target, *q_out) >= 0;
  }

  KDL::ChainFkSolverPos_recursive fk(model_.chain);
  KDL::ChainIkSolverVel_pinv vik(model_.chain);
  KDL::ChainIkSolverPos_NR_JL ik(model_.chain, model_.position_lower_bounds, model_.position_upper_bounds, fk,
                                 vik, /*maxiter=*/200, /*eps=*/1e-5);
  return ik.CartToJnt(q_seed, target, *q_out) >= 0;
}

ErrorCode KdlKinematics::GetPositionIK(const automsgs::msgs::geometry_msgs::Pose& tip_pose,
                                       const automsgs::msgs::sensor_msgs::JointState& seed,
                                       const common::InverseKinematicsOptions& options,
                                       automsgs::msgs::sensor_msgs::JointState* solution) const {
  if (!solution || !ready_) {
    return ErrorCode::NO_INVERSE_KINEMATICS_SOLUTION;
  }

  const auto start = std::chrono::steady_clock::now();
  if (!std::isfinite(options.timeout()) || options.timeout() < 0) {
    return ErrorCode::INVALID_GOAL_CONSTRAINTS;
  }
  const auto timeout = std::chrono::duration<double>(
      options.timeout() > 0 ? options.timeout() : 0.05);

  KDL::JntArray q_seed;
  if (!MapJoints(seed, &q_seed)) {
    return ErrorCode::INVALID_ROBOT_STATE;
  }

  const int count = options.consistency_limits_size();
  if ((count && count != static_cast<int>(q_seed.rows())) ||
      !std::all_of(options.consistency_limits().begin(),
                   options.consistency_limits().end(),
                   [](double x) { return std::isfinite(x) && x >= 0; })) {
    return ErrorCode::INVALID_GOAL_CONSTRAINTS;
  }
  KDL::JntArray q_out(model_.chain.getNrOfJoints());
  std::mt19937 rng;
  if (options.max_attempts() > 1) rng.seed(std::random_device{}());

  const int attempts = std::max(1, options.max_attempts());
  for (int attempt = 0; attempt < attempts; ++attempt) {
    if (std::chrono::steady_clock::now() - start >= timeout) {
      return ErrorCode::TIMED_OUT;
    }
    KDL::JntArray seed_try = q_seed;
    if (attempt > 0) {
      for (unsigned int i = 0; i < seed_try.rows(); ++i) {
        std::uniform_real_distribution<double> dist(model_.position_lower_bounds(i),
                                                    model_.position_upper_bounds(i));
        seed_try(i) = dist(rng);
        if (options.consistency_limits_size() > 0 &&
            static_cast<int>(i) < options.consistency_limits_size()) {
          const double lim = options.consistency_limits(static_cast<int>(i));
          seed_try(i) =
              std::clamp(seed_try(i), q_seed(i) - lim, q_seed(i) + lim);
        }
      }
    }
    if (SolveOnce(tip_pose, seed_try, options.position_only(), &q_out)) {
      if (std::chrono::steady_clock::now() - start >= timeout) {
        return ErrorCode::TIMED_OUT;
      }
      bool consistent = true;
      for (int i = 0; i < count; ++i) {
        if (std::abs(q_out(i) - q_seed(i)) > options.consistency_limits(i)) {
          consistent = false;
          break;
        }
      }
      if (!consistent) continue;
      std::vector<double> positions(model_.joint_names.size());
      for (std::size_t i = 0; i < model_.joint_names.size(); ++i) {
        positions[i] = q_out(static_cast<unsigned int>(i));
      }
      SetJointState(solution, model_.joint_names, positions);
      return ErrorCode::SUCCESS;
    }
  }
  AWARN << "KdlKinematics: IK failed after " << attempts << " attempts";
  return ErrorCode::NO_INVERSE_KINEMATICS_SOLUTION;
}


AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(KdlKinematics, common::KinematicsInterface);

}  // namespace kinematics
}  // namespace automanip
