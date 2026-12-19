/*
 * Copyright 2026 The Openbot Authors
 *
 * Dynamics solver stub (MoveIt dynamics_solver lite / optional Pinocchio hook).
 */

#pragma once

#include <automsgs/msgs/geometry_msgs/inertia.pb.h>
#include <automsgs/msgs/moveit_msgs/attached_collision_object.pb.h>
#include <automsgs/msgs/sensor_msgs/joint_state.pb.h>
#include <automsgs/msgs/trajectory_msgs/joint_trajectory.pb.h>

#include <memory>
#include <string>
#include <vector>

#include "autonomy/common/macros.hpp"
#include "automanip/model/robot_model.hpp"

namespace automanip {
namespace dynamics {

struct EffortContext {
  // Joints absent from the trajectory hold these positions at zero velocity
  // and acceleration. An absent position is an error, never an implicit zero.
  automsgs::msgs::sensor_msgs::JointState reference;
  struct Payload {
    automsgs::msgs::moveit_msgs::AttachedCollisionObject attachment;
    automsgs::msgs::geometry_msgs::Inertia inertia;
  };
  std::vector<Payload> payloads;
};

/**
 * @brief Inverse-dynamics / gravity lite interface.
 *
 * Full MoveIt uses KDL ChainIdSolver / optional Pinocchio. This stub returns
 * zero torques unless a FEATURE backend is linked later.
 */
class DynamicsSolver {
 public:
  /**
   * @brief Define DynamicsSolver::SharedPtr type
   */
  AUTONOMY_SMART_PTR_DEFINITIONS(DynamicsSolver)

  virtual ~DynamicsSolver() = default;

  virtual bool Init(const std::string& /*group*/) { return true; }

  /** @brief Check all actuator limits. On overload a backend can suggest
   * a uniform time multiplier > 1. The caller must revalidate the result.
   */
  virtual bool CheckEffortLimits(
      const automsgs::msgs::trajectory_msgs::JointTrajectory&,
      std::string* error, const EffortContext& = {},
      double* suggested_stretch = nullptr) const {
    if (suggested_stretch) *suggested_stretch = 1;
    if (error) *error = "Inverse dynamics backend unavailable";
    return false;
  }

  /** @brief Fill missing gravity and velocity bias in trajectory joint order.
   * The context supplies held joint positions and attached loads. Existing
   * commands are preserved and failure leaves the trajectory unchanged.
   */
  virtual bool ApplyBiasTorques(
      automsgs::msgs::trajectory_msgs::JointTrajectory*,
      const EffortContext& = {}) const {
    return false;
  }

  /** @brief Fill missing commands from positions, velocities and accelerations.
   * Never substitute velocity bias when full inverse dynamics was requested.
   */
  virtual bool ApplyInverseDynamics(
      automsgs::msgs::trajectory_msgs::JointTrajectory*,
      const EffortContext& = {}) const {
    return false;
  }

  /**
   * @brief Gravity compensation torques at @p positions (Nm).
   * Pinocchio vector queries take one scalar per joint in model velocity
   * order, including one angle per continuous joint.
   * @return true if @p torques filled (may be zeros in stub).
   */
  virtual bool GetGravityTorques(const std::vector<double>& positions,
                                 std::vector<double>* torques) const {
    if (!torques) {
      return false;
    }
    torques->assign(positions.size(), 0.0);
    return true;
  }

  /**
   * @brief Coriolis + gravity (stub: zeros).
   */
  virtual bool GetCoriolisTorques(const std::vector<double>& positions,
                                  const std::vector<double>& /*velocities*/,
                                  std::vector<double>* torques) const {
    return GetGravityTorques(positions, torques);
  }
};

}  // namespace dynamics
}  // namespace automanip
