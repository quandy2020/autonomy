/*
 * Copyright 2026 The Openbot Authors
 *
 * DynamicsSolver factory: Pinocchio when FEATURE, else zero-torque stub.
 */

#include "automanip/motion/dynamics/dynamics_solver_factory.hpp"

#include <algorithm>
#include <cmath>
#include <exception>

#include "autonomy/common/logging.hpp"

#if defined(AUTOMANIP_HAS_PINOCCHIO)
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <optional>
#include <pinocchio/config.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/motion/scene/collision_object_helpers.hpp"
#endif

namespace automanip {
namespace dynamics {
namespace {

#if defined(AUTOMANIP_HAS_PINOCCHIO)
// Attach only to a per-query model. The shared URDF model stays unloaded.
bool AddPayload(const EffortContext::Payload& payload,
                pinocchio::Model* model) {
  const auto& body = payload.attachment;
  const auto& inertia = payload.inertia;
  const auto& c = inertia.com();
  const Eigen::Vector3d com(c.x(), c.y(), c.z());
  Eigen::Matrix3d tensor;
  tensor << inertia.ixx(), inertia.ixy(), inertia.ixz(), inertia.ixy(),
      inertia.iyy(), inertia.iyz(), inertia.ixz(), inertia.iyz(), inertia.izz();
  if (!std::isfinite(inertia.m()) || inertia.m() <= 0 || !com.allFinite() ||
      !tensor.allFinite() || !model->existBodyName(body.link_name()))
    return false;
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(
      tensor, Eigen::EigenvaluesOnly);
  const auto& moments = eigen.eigenvalues();
  if (eigen.info() != Eigen::Success || !moments.allFinite() ||
      moments[0] <= 0 || moments[2] > (moments[0] + moments[1]) * (1.0 + 1e-10))
    return false;

  const auto pose = scene::GetObjectPose(body.object());
  const auto& p = pose.position();
  const auto& r = pose.orientation();
  const Eigen::Quaterniond rotation(r.w(), r.x(), r.y(), r.z());
  const Eigen::Vector3d translation(p.x(), p.y(), p.z());
  if (!translation.allFinite() || !rotation.coeffs().allFinite() ||
      std::abs(rotation.norm() - 1.0) > 1e-6)
    return false;
  const auto& frame = model->frames[model->getBodyId(body.link_name())];
#if PINOCCHIO_VERSION_AT_LEAST(3, 0, 0)
  const auto parent = frame.parentJoint;
#else
  const auto parent = frame.parent;
#endif
  // The tool can be a fixed child of the last actuated joint.
  const pinocchio::SE3 link_to_body(rotation.normalized().toRotationMatrix(),
                                    translation);
  model->appendBodyToJoint(parent, pinocchio::Inertia(inertia.m(), com, tensor),
                           frame.placement * link_to_body);
  return true;
}

// Pinocchio uses a unit circle for an unbounded revolute joint.
template <typename Joint>
void SetPosition(const Joint& joint, double position, Eigen::VectorXd& q) {
  if (joint.nq() == 2) {
    q[joint.idx_q()] = std::cos(position);
    q[joint.idx_q() + 1] = std::sin(position);
  } else {
    q[joint.idx_q()] = position;
  }
}

class PinocchioDynamicsSolver : public DynamicsSolver {
 public:
  explicit PinocchioDynamicsSolver(std::string urdf_path)
      : urdf_path_(std::move(urdf_path)) {}

  bool Init(const std::string& /*group*/) override {
    try {
      pinocchio::urdf::buildModel(urdf_path_, model_);
      ready_ = model_.nq > 0;
      if (ready_) {
        AINFO << "PinocchioDynamicsSolver nq=" << model_.nq << " from "
              << urdf_path_;
      }
      return ready_;
    } catch (const std::exception& e) {
      AERROR << "Pinocchio buildModel failed: " << e.what();
      ready_ = false;
      return false;
    }
  }

  bool CheckEffortLimits(
      const automsgs::msgs::trajectory_msgs::JointTrajectory& path,
      std::string* error, const EffortContext& context,
      double* suggested_stretch) const override {
    return EvaluatePath(path, context, error, suggested_stretch, nullptr);
  }

  bool ApplyBiasTorques(automsgs::msgs::trajectory_msgs::JointTrajectory* path,
                        const EffortContext& context) const override {
    return FillEffort(path, context, false);
  }

  bool ApplyInverseDynamics(
      automsgs::msgs::trajectory_msgs::JointTrajectory* path,
      const EffortContext& context) const override {
    return FillEffort(path, context, true);
  }

 private:
  bool FillEffort(automsgs::msgs::trajectory_msgs::JointTrajectory* path,
                  const EffortContext& context, bool use_acceleration) const {
    if (!path) return false;
    auto candidate = *path;
    if (!EvaluatePath(*path, context, nullptr, nullptr, &candidate,
                      use_acceleration))
      return false;
    path->Swap(&candidate);
    return true;
  }

  // All modes use the same joint mapping, held state and payload transform.
  // Bias compensation evaluates RNEA at zero acceleration.
  bool EvaluatePath(
      const automsgs::msgs::trajectory_msgs::JointTrajectory& path,
      const EffortContext& context, std::string* error,
      double* suggested_stretch,
      automsgs::msgs::trajectory_msgs::JointTrajectory* output,
      bool use_acceleration = true) const {
    if (suggested_stretch) *suggested_stretch = 1;
    double stretch = 1;
    std::string violation;
    if (error) error->clear();
    const auto fail = [&](const std::string& reason) {
      if (error) *error = reason;
      return false;
    };
    const int n = path.joint_names_size();
    if (!ready_ || !path.points_size() || !n || n > model_.nv ||
        model_.nv != model_.njoints - 1)
      return fail("Effort check requires single-axis joints");
    std::optional<pinocchio::Model> loaded;
    if (!context.payloads.empty()) {
      loaded.emplace(model_);
      for (const auto& payload : context.payloads) {
        if (!AddPayload(payload, &*loaded))
          return fail("Invalid payload inertia, link or transform for " +
                      payload.attachment.object().id());
      }
    }
    const auto& robot = loaded ? *loaded : model_;
    // Map by joint name, independent of URDF traversal and controller order.
    std::vector<int> column(robot.njoints, -1);
    for (int j = 0; j < n; ++j) {
      const auto& name = path.joint_names(j);
      if (!robot.existJointName(name))
        return fail("Unknown dynamics joint " + name);
      const auto id = robot.getJointId(name);
      if (!id || column[id] >= 0)
        return fail("Invalid or duplicate dynamics joint " + name);
      column[id] = j;
    }
    pinocchio::Data data(robot);
    Eigen::VectorXd q(robot.nq);
    Eigen::VectorXd v = Eigen::VectorXd::Zero(robot.nv);
    Eigen::VectorXd a = Eigen::VectorXd::Zero(robot.nv);
    for (int id = 1; id < robot.njoints; ++id) {
      const auto& joint = robot.joints[id];
      const auto& name = robot.names[id];
      if (joint.nv() != 1 || (joint.nq() != 1 && joint.nq() != 2))
        return fail("Unsupported dynamics joint " + name);
      const double cap = robot.effortLimit[joint.idx_v()];
      if (!std::isfinite(cap) || cap <= 0)
        return fail("Missing effort limit for " + name);
      if (column[id] < 0) {
        const auto fixed = GroupPositions(context.reference, {name});
        if (!fixed.position_size())
          return fail("Missing held joint position for " + name);
        SetPosition(joint, fixed.position(0), q);
      }
    }
    for (int i = 0; i < path.points_size(); ++i) {
      const auto& point = path.points(i);
      if (point.positions_size() != n ||
          (point.velocities_size() != n &&
           (use_acceleration || point.velocities_size())) ||
          (use_acceleration && point.accelerations_size() != n))
        return fail("Missing inverse dynamics samples at waypoint " +
                    std::to_string(i));
      for (int id = 1; id < robot.njoints; ++id) {
        const int j = column[id];
        if (j < 0) continue;
        const auto& joint = robot.joints[id];
        SetPosition(joint, point.positions(j), q);
        v[joint.idx_v()] = point.velocities_size() ? point.velocities(j) : 0;
        if (use_acceleration) a[joint.idx_v()] = point.accelerations(j);
      }
      if (!q.allFinite() || !v.allFinite() || !a.allFinite())
        return fail("Nonfinite inverse dynamics sample");
      const bool explicit_effort = point.effort_size() != 0;
      if (explicit_effort && point.effort_size() != n)
        return fail("Invalid effort command size");
      if (explicit_effort && !use_acceleration) {
        for (double e : point.effort())
          if (!std::isfinite(e)) return false;
        continue;
      }
      try {
        const Eigen::VectorXd tau = pinocchio::rnea(robot, data, q, v, a);
        if (output && !explicit_effort) {
          auto* sample = output->mutable_points(i);
          for (int j = 0; j < n; ++j) sample->add_effort(0);
        }
        Eigen::VectorXd gravity;
        if (suggested_stretch)
          gravity = pinocchio::computeGeneralizedGravity(robot, data, q);
        for (int id = 1; id < robot.njoints; ++id) {
          const auto k = robot.joints[id].idx_v();
          const double cap = robot.effortLimit[k];
          if (!std::isfinite(tau[k]))
            return fail("Nonfinite effort for " + robot.names[id]);
          if (column[id] >= 0) {
            const int j = column[id];
            if (explicit_effort) {
              if (!std::isfinite(point.effort(j)) ||
                  std::abs(point.effort(j)) > cap)
                return fail("Invalid effort command for " + robot.names[id]);
            } else if (output) {
              output->mutable_points(i)->set_effort(j, tau[k]);
            }
          }
          if (suggested_stretch &&
              (!std::isfinite(gravity[k]) || std::abs(gravity[k]) > cap))
            return fail("Static load exceeds effort limit for " +
                        robot.names[id] + " at waypoint " + std::to_string(i));
          if (std::abs(tau[k]) <= cap) continue;
          violation = "Effort limit violated by " + robot.names[id] +
                      " at waypoint " + std::to_string(i);
          if (!suggested_stretch) return fail(violation);
          // For rigid-body RNEA with fixed payloads, stretching time by s
          // gives tau(s) = g + (tau(1) - g) / s².
          const double margin = cap - (tau[k] > 0 ? gravity[k] : -gravity[k]);
          if (!(margin > 0)) return fail(violation);
          const double scale =
              std::sqrt(std::abs(tau[k] - gravity[k]) / margin);
          if (!std::isfinite(scale)) return fail(violation);
          stretch = std::max(stretch, scale);
        }
      } catch (const std::exception& e) {
        return fail(std::string("Inverse dynamics failed: ") + e.what());
      }
    }
    if (!violation.empty()) {
      if (suggested_stretch) *suggested_stretch = stretch;
      return fail(violation);
    }
    return true;
  }

 public:
  bool GetGravityTorques(const std::vector<double>& positions,
                         std::vector<double>* torques) const override {
    if (!ready_) return false;
    pinocchio::Data data(model_);
    return ComputeBias(data, positions, nullptr, torques);
  }

  bool GetCoriolisTorques(const std::vector<double>& positions,
                          const std::vector<double>& velocities,
                          std::vector<double>* torques) const override {
    if (!ready_) return false;
    pinocchio::Data data(model_);
    return ComputeBias(data, positions, &velocities, torques);
  }

 private:
  bool ComputeBias(pinocchio::Data& data, const std::vector<double>& positions,
                   const std::vector<double>* velocities,
                   std::vector<double>* torques) const {
    if (!torques || positions.size() != static_cast<std::size_t>(model_.nv) ||
        (velocities && velocities->size() != positions.size()))
      return false;
    Eigen::VectorXd q(model_.nq);
    Eigen::VectorXd v = Eigen::VectorXd::Zero(model_.nv);
    for (int id = 1; id < model_.njoints; ++id) {
      const auto& joint = model_.joints[id];
      if (joint.nv() != 1 || (joint.nq() != 1 && joint.nq() != 2)) return false;
      const int k = joint.idx_v();
      if (!std::isfinite(positions[k])) return false;
      SetPosition(joint, positions[k], q);
      if (velocities) v[k] = (*velocities)[k];
    }
    if (!v.allFinite()) return false;
    try {
      const auto& tau = pinocchio::nonLinearEffects(model_, data, q, v);
      if (!tau.allFinite()) return false;
      torques->assign(tau.data(), tau.data() + tau.size());
      return true;
    } catch (const std::exception& e) {
      AERROR << "Pinocchio bias calculation failed: " << e.what();
      return false;
    }
  }

  std::string urdf_path_;
  pinocchio::Model model_;
  bool ready_ = false;
};
#endif

}  // namespace

bool HasPinocchioDynamics() {
#if defined(AUTOMANIP_HAS_PINOCCHIO)
  return true;
#else
  return false;
#endif
}

std::shared_ptr<DynamicsSolver> CreateDynamicsSolver(
    const std::string& urdf_path, bool allow_stub) {
#if defined(AUTOMANIP_HAS_PINOCCHIO)
  if (!urdf_path.empty()) {
    auto solver = std::make_shared<PinocchioDynamicsSolver>(urdf_path);
    if (solver->Init("")) {
      return solver;
    }
  }
#else
  (void)urdf_path;
#endif
  return allow_stub ? std::make_shared<DynamicsSolver>() : nullptr;
}

}  // namespace dynamics
}  // namespace automanip
