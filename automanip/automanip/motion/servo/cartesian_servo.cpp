/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/motion/servo/cartesian_servo.hpp"

#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <unordered_map>

#include "automanip/motion/servo/damped_least_squares.hpp"

namespace automanip {
namespace servo {
namespace {

Eigen::Quaterniond Rotation(const automsgs::msgs::geometry_msgs::Pose& pose) {
  const auto& q = pose.orientation();
  return Eigen::Quaterniond(q.w(), q.x(), q.y(), q.z());
}

automsgs::msgs::geometry_msgs::Twist PoseErrorTwist(const automsgs::msgs::geometry_msgs::Pose& cur, const automsgs::msgs::geometry_msgs::Pose& goal, double kp_linear,
                     double kp_angular) {
  automsgs::msgs::geometry_msgs::Twist t;
  t.mutable_linear()->set_x(kp_linear *
                            (goal.position().x() - cur.position().x()));
  t.mutable_linear()->set_y(kp_linear *
                            (goal.position().y() - cur.position().y()));
  t.mutable_linear()->set_z(kp_linear *
                            (goal.position().z() - cur.position().z()));

  const Eigen::AngleAxisd error(Rotation(goal).normalized() *
                                 Rotation(cur).normalized().conjugate());
  const Eigen::Vector3d angular = kp_angular * error.angle() * error.axis();
  t.mutable_angular()->set_x(angular.x());
  t.mutable_angular()->set_y(angular.y());
  t.mutable_angular()->set_z(angular.z());
  return t;
}

void AssignZeroVelocities(automsgs::msgs::sensor_msgs::JointState* state, int n) {
  if (!state) {
    return;
  }
  state->clear_velocity();
  for (int i = 0; i < n; ++i) {
    state->add_velocity(0.0);
  }
}

}  // namespace

void DampedLeastSquaresCartesianServo::SetKinematics(
    common::KinematicsInterface::SharedPtr kin) {
  std::lock_guard<std::mutex> lock(mutex_);
  kinematics_ = std::move(kin);
}

void DampedLeastSquaresCartesianServo::SetScene(
    std::shared_ptr<scene::PlanningScene> scene) {
  std::lock_guard<std::mutex> lock(mutex_);
  scene_ = std::move(scene);
}

void DampedLeastSquaresCartesianServo::SetModel(
    std::shared_ptr<const model::SimpleRobotModel> model) {
  std::lock_guard<std::mutex> lock(mutex_);
  model_ = std::move(model);
}

void DampedLeastSquaresCartesianServo::SetState(const automsgs::msgs::sensor_msgs::JointState& state) {
  std::lock_guard<std::mutex> lock(mutex_);
  state_ = state;
}

bool DampedLeastSquaresCartesianServo::Init() {
  std::lock_guard<std::mutex> lock(mutex_);
  halted_ = false;
  status_ = CartesianServoStatus::kOk;
  return kinematics_ != nullptr && GetJointStateDegreesOfFreedom(state_) > 0;
}

bool DampedLeastSquaresCartesianServo::SetSingularityLimits(
    double lower, double stop, double leaving_multiplier) {
  if (!std::isfinite(lower) || !std::isfinite(stop) ||
      !std::isfinite(leaving_multiplier) || lower < 1 || stop <= lower ||
      leaving_multiplier < 1)
    return false;
  std::lock_guard<std::mutex> lock(mutex_);
  condition_lower_ = lower;
  condition_stop_ = stop;
  leaving_multiplier_ = leaving_multiplier;
  return true;
}

bool DampedLeastSquaresCartesianServo::NumericJacobian(
    const automsgs::msgs::sensor_msgs::JointState& q,
    Eigen::MatrixXd* J) const {
  if (!kinematics_ || !J || GetJointStateDegreesOfFreedom(q) <= 0) {
    return false;
  }
  automsgs::msgs::geometry_msgs::Pose p0;
  if (!kinematics_->GetPositionFK(q, &p0)) {
    return false;
  }
  const double eps = 1e-4;
  const int n = GetJointStateDegreesOfFreedom(q);
  if (!(Rotation(p0).norm() > 1e-12)) return false;
  J->resize(6, n);
  for (int j = 0; j < n; ++j) {
    auto perturbed = q;
    perturbed.set_position(j, q.position(j) + eps);
    automsgs::msgs::geometry_msgs::Pose p1;
    if (!kinematics_->GetPositionFK(perturbed, &p1) ||
        !(Rotation(p1).norm() > 1e-12)) return false;
    const auto delta = PoseErrorTwist(p0, p1, 1.0 / eps, 1.0 / eps);
    J->col(j) << delta.linear().x(), delta.linear().y(), delta.linear().z(),
        delta.angular().x(), delta.angular().y(), delta.angular().z();
  }
  return J->allFinite();
}

automsgs::msgs::geometry_msgs::Twist DampedLeastSquaresCartesianServo::FilterTwist(const automsgs::msgs::geometry_msgs::Twist& twist) {
  const double a = std::clamp(twist_alpha_, 0.0, 1.0);
  auto* fl = filtered_twist_.mutable_linear();
  auto* fa = filtered_twist_.mutable_angular();
  const auto& l = twist.linear();
  const auto& ang = twist.angular();
  fl->set_x(a * l.x() + (1.0 - a) * fl->x());
  fl->set_y(a * l.y() + (1.0 - a) * fl->y());
  fl->set_z(a * l.z() + (1.0 - a) * fl->z());
  fa->set_x(a * ang.x() + (1.0 - a) * fa->x());
  fa->set_y(a * ang.y() + (1.0 - a) * fa->y());
  fa->set_z(a * ang.z() + (1.0 - a) * fa->z());
  return filtered_twist_;
}

double DampedLeastSquaresCartesianServo::CollisionApproachScale(
    const automsgs::msgs::sensor_msgs::JointState& q) const {
  if (!scene_) {
    return 1.0;
  }
  const auto dinfo = scene_->DistanceRobotWorld(q);
  if (dinfo.collision()) {
    return 0.0;
  }
  const double halt = std::max(0.0, collision_halt_threshold_);
  const double prox =
      std::max(halt + 1e-6, collision_proximity_threshold_);
  if (dinfo.distance() <= halt) {
    return 0.0;
  }
  if (dinfo.distance() >= prox) {
    return 1.0;
  }
  // Linear ramp halt → proximity (MoveIt decelerate-for-collision lite).
  return std::clamp((dinfo.distance() - halt) / (prox - halt), 0.05, 1.0);
}

bool DampedLeastSquaresCartesianServo::IntegrateVelocity(
    const Eigen::VectorXd& velocity, double collision_scale,
    automsgs::msgs::sensor_msgs::JointState* command,
    double singularity_scale) {
  const auto reject = [&] {
    status_ = CartesianServoStatus::kHalted;
    *command = state_;
    return false;
  };
  const int n = state_.position_size();
  if (velocity.size() != n || !velocity.allFinite() || !(dt_ > 0) ||
      !std::isfinite(dt_) || !(max_qdot_ > 0) || !std::isfinite(max_qdot_) ||
      !std::isfinite(collision_scale) || (model_ && state_.name_size() != n))
    return reject();

  double scale = 1.0;
  for (int j = 0; j < n; ++j) {
    double bound = max_qdot_;
    const auto* limits =
        model_ ? model_->GetJointLimits(state_.name(j)) : nullptr;
    if (limits &&
        (limits->has_velocity_limits() || limits->max_velocity() != 0)) {
      if (!std::isfinite(limits->max_velocity()) || limits->max_velocity() <= 0)
        return reject();
      bound = std::min(bound, limits->max_velocity());
    }
    if (std::abs(velocity[j]) > bound)
      scale = std::min(scale, bound / std::abs(velocity[j]));
  }
  auto next = state_;
  AssignZeroVelocities(&next, n);
  for (int j = 0; j < n; ++j) {
    const double v = velocity[j] * scale * collision_scale * singularity_scale;
    const double q = state_.position(j) + v * dt_;
    if (!std::isfinite(q)) return reject();
    next.set_position(j, q);
    next.set_velocity(j, v);
  }
  const bool ok = CommitState(next, command);
  if (ok && collision_scale < 1 && status_ == CartesianServoStatus::kOk)
    status_ = CartesianServoStatus::kDecelerateForCollision;
  return ok;
}

bool DampedLeastSquaresCartesianServo::CommitState(const automsgs::msgs::sensor_msgs::JointState& next,
                                          automsgs::msgs::sensor_msgs::JointState* joint_command) {
  if (model_) {
    const int n = std::min(next.position_size(), next.name_size());
    for (int j = 0; j < n; ++j) {
      const auto* lim = model_->GetJointLimits(next.name(j));
      if (!lim || !lim->has_position_limits()) {
        continue;
      }
      if (next.position(j) < lim->min_position() ||
          next.position(j) > lim->max_position()) {
        status_ = CartesianServoStatus::kJointLimit;
        *joint_command = state_;
        return false;
      }
    }
  }

  automsgs::msgs::sensor_msgs::JointState candidate = next;
  bool decelerated = false;
  if (scene_) {
    if (scene_->CheckCollision(candidate)) {
      // Binary-search largest step fraction that stays collision-free.
      double lo = 0.0;
      double hi = 1.0;
      automsgs::msgs::sensor_msgs::JointState best = state_;
      const int n = GetJointStateDegreesOfFreedom(candidate);
      for (int it = 0; it < 8; ++it) {
        const double mid = 0.5 * (lo + hi);
        automsgs::msgs::sensor_msgs::JointState trial = state_;
        if (GetJointStateDegreesOfFreedom(trial) != n) {
          break;
        }
        AssignZeroVelocities(&trial, n);
        for (int j = 0; j < n; ++j) {
          trial.set_position(
              j, state_.position(j) +
                     mid * (candidate.position(j) - state_.position(j)));
          if (j < candidate.velocity_size()) {
            trial.set_velocity(j, mid * candidate.velocity(j));
          }
        }
        if (scene_->CheckCollision(trial)) {
          hi = mid;
        } else {
          lo = mid;
          best = trial;
        }
      }
      if (lo < 1e-3) {
        status_ = CartesianServoStatus::kCollision;
        *joint_command = state_;
        return false;
      }
      candidate = best;
      decelerated = true;
    }
  }

  state_ = candidate;
  status_ = decelerated ? CartesianServoStatus::kDecelerateForCollision
                        : CartesianServoStatus::kOk;
  *joint_command = state_;
  return true;
}

bool DampedLeastSquaresCartesianServo::Update(const automsgs::msgs::geometry_msgs::Twist& twist,
                                     automsgs::msgs::sensor_msgs::JointState* joint_command) {
  if (!joint_command) {
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!kinematics_ || GetJointStateDegreesOfFreedom(state_) <= 0 || halted_) {
    status_ = halted_ ? CartesianServoStatus::kHalted : CartesianServoStatus::kOk;
    *joint_command = state_;
    return !halted_;
  }

  const auto& linear = twist.linear();
  const auto& angular = twist.angular();
  if (!std::isfinite(linear.x()) || !std::isfinite(linear.y()) ||
      !std::isfinite(linear.z()) || !std::isfinite(angular.x()) ||
      !std::isfinite(angular.y()) || !std::isfinite(angular.z())) {
    status_ = CartesianServoStatus::kHalted;
    return false;
  }
  const auto cmd = FilterTwist(twist);
  Eigen::MatrixXd J;
  if (!NumericJacobian(state_, &J)) {
    status_ = CartesianServoStatus::kHalted;
    return false;
  }

  // Soft decelerate approaching collision (clearance band).
  const double cscale = CollisionApproachScale(state_);
  if (cscale <= 0.0) {
    status_ = CartesianServoStatus::kCollision;
    *joint_command = state_;
    return false;
  }
  Eigen::VectorXd velocity(6);
  velocity << cmd.linear().x(), cmd.linear().y(), cmd.linear().z(),
      cmd.angular().x(), cmd.angular().y(), cmd.angular().z();
  const auto halt = [&] {
    status_ = CartesianServoStatus::kSingularity;
    *joint_command = state_;
    AssignZeroVelocities(joint_command, state_.position_size());
    filtered_twist_.Clear();
    return false;
  };
  Eigen::VectorXd qdot;
  SingularityInfo info;
  if (!SolveDampedLeastSquares(J, velocity, lambda_, singularity_threshold_,
                               &qdot, &info) ||
      info.condition >= condition_stop_)
    return halt();
  if (info.condition <= condition_lower_ || qdot.isZero())
    return IntegrateVelocity(qdot, cscale, joint_command);

  // Probe FK only. The trial configuration is never sent to the controller.
  auto trial = state_;
  for (int j = 0; j < trial.position_size(); ++j) {
    trial.set_position(j, state_.position(j) + 0.01 * info.probe_direction[j]);
  }
  Eigen::MatrixXd probe;
  if (!NumericJacobian(trial, &probe)) return halt();
  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(probe);
  if (svd.info() != Eigen::Success) return halt();
  const auto& values = svd.singularValues();
  const bool leaving = values.minCoeff() > 0 &&
                       values.maxCoeff() / values.minCoeff() < info.condition;
  const double width = (condition_stop_ - condition_lower_) *
                       (leaving ? leaving_multiplier_ : 1.0);
  const double factor = 1.0 - (info.condition - condition_lower_) / width;
  const bool ok = IntegrateVelocity(qdot, cscale, joint_command, factor);
  if (ok && status_ == CartesianServoStatus::kOk) {
    status_ = leaving ? CartesianServoStatus::kLeavingSingularity
                      : CartesianServoStatus::kApproachingSingularity;
  }
  return ok;
}

bool DampedLeastSquaresCartesianServo::UpdateJointJog(const automsgs::msgs::control_msgs::JointJog& jog,
                                             automsgs::msgs::sensor_msgs::JointState* joint_command) {
  if (!joint_command) {
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (GetJointStateDegreesOfFreedom(state_) <= 0 || halted_) {
    status_ = halted_ ? CartesianServoStatus::kHalted : CartesianServoStatus::kOk;
    *joint_command = state_;
    return !halted_;
  }

  std::unordered_map<std::string, double> vmap;
  const int njog = jog.joint_names_size();
  if (njog == 0 || njog != jog.velocities_size()) {
    status_ = CartesianServoStatus::kHalted;
    return false;
  }
  for (int i = 0; i < njog; ++i) {
    if (!std::isfinite(jog.velocities(i)) || vmap.count(jog.joint_names(i)) ||
        std::find(state_.name().begin(), state_.name().end(),
                  jog.joint_names(i)) == state_.name().end()) {
      status_ = CartesianServoStatus::kHalted;
      return false;
    }
    vmap[jog.joint_names(i)] = jog.velocities(i);
  }

  const double cscale = CollisionApproachScale(state_);
  if (cscale <= 0.0) {
    status_ = CartesianServoStatus::kCollision;
    *joint_command = state_;
    return false;
  }
  Eigen::VectorXd velocity = Eigen::VectorXd::Zero(state_.position_size());
  for (int j = 0; j < state_.name_size() && j < velocity.size(); ++j) {
    const auto it = vmap.find(state_.name(j));
    if (it != vmap.end()) velocity[j] = it->second;
  }
  return IntegrateVelocity(velocity, cscale, joint_command);
}

bool DampedLeastSquaresCartesianServo::UpdatePose(const automsgs::msgs::geometry_msgs::PoseStamped& cmd,
                                         automsgs::msgs::sensor_msgs::JointState* joint_command) {
  if (!joint_command) {
    return false;
  }
  automsgs::msgs::geometry_msgs::Pose cur;
  double kp_l = 1.0;
  double kp_a = 1.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!kinematics_ || GetJointStateDegreesOfFreedom(state_) <= 0 || halted_) {
      status_ = halted_ ? CartesianServoStatus::kHalted : CartesianServoStatus::kOk;
      *joint_command = state_;
      return !halted_;
    }
    if (!kinematics_->GetPositionFK(state_, &cur) ||
        !(Rotation(cur).norm() > 1e-12) || !(Rotation(cmd.pose()).norm() > 1e-12)) {
      status_ = CartesianServoStatus::kHalted;
      return false;
    }
    kp_l = kp_linear_;
    kp_a = kp_angular_;
  }
  // Re-enter Update without holding mutex (Update locks again).
  return Update(PoseErrorTwist(cur, cmd.pose(), kp_l, kp_a), joint_command);
}

void DampedLeastSquaresCartesianServo::ResetFilter() {
  std::lock_guard<std::mutex> lock(mutex_);
  filtered_twist_.Clear();
}

void DampedLeastSquaresCartesianServo::Stop() {
  std::lock_guard<std::mutex> lock(mutex_);
  halted_ = true;
  status_ = CartesianServoStatus::kHalted;
  filtered_twist_.Clear();
}

void CartesianServoNode::SetServo(std::shared_ptr<CartesianServo> servo) {
  std::lock_guard<std::mutex> lock(mutex_);
  servo_ = std::move(servo);
}

void CartesianServoNode::SetCommandType(CommandType type) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (type != command_type_) received_ = {};
  command_type_ = type;
}

void CartesianServoNode::SetCommand(const automsgs::msgs::geometry_msgs::Twist& twist) {
  std::lock_guard<std::mutex> lock(mutex_);
  received_ = std::chrono::steady_clock::now();
  twist_ = twist;
  command_type_ = CommandType::kTwist;
}

void CartesianServoNode::SetJointJog(const automsgs::msgs::control_msgs::JointJog& jog) {
  std::lock_guard<std::mutex> lock(mutex_);
  received_ = std::chrono::steady_clock::now();
  joint_jog_ = jog;
  command_type_ = CommandType::kJointJog;
}

void CartesianServoNode::SetPose(const automsgs::msgs::geometry_msgs::PoseStamped& pose) {
  std::lock_guard<std::mutex> lock(mutex_);
  received_ = std::chrono::steady_clock::now();
  pose_ = pose;
  command_type_ = CommandType::kPose;
}

void CartesianServoNode::SetCommandPublisher(CommandPublisher pub) {
  std::lock_guard<std::mutex> lock(mutex_);
  publisher_ = std::move(pub);
}

void CartesianServoNode::SetStatusPublisher(StatusPublisher pub) {
  std::lock_guard<std::mutex> lock(mutex_);
  status_publisher_ = std::move(pub);
}

void CartesianServoNode::SetWatchdog(std::function<bool()> ready,
                                     std::function<void()> stop) {
  ready_ = std::move(ready);
  stop_ = std::move(stop);
}

void CartesianServoNode::Start() {
  if (running_.exchange(true)) {
    return;
  }
  thread_ = std::thread([this] { Loop(); });
}

void CartesianServoNode::Stop() {
  running_.store(false);
  if (thread_.joinable()) {
    thread_.join();
  }
  std::lock_guard<std::mutex> lock(mutex_);
  received_ = {};
  if (servo_) {
    servo_->Stop();
  }
}

void CartesianServoNode::Loop() {
  using Clock = std::chrono::steady_clock;
  constexpr auto timeout = std::chrono::milliseconds(100);
  bool publishing = false;
  while (running_.load()) {
    Clock::time_point received;
    CommandType type = CommandType::kTwist;
    automsgs::msgs::geometry_msgs::Twist twist;
    automsgs::msgs::control_msgs::JointJog jog;
    automsgs::msgs::geometry_msgs::PoseStamped pose;
    std::shared_ptr<CartesianServo> servo;
    CommandPublisher publisher;
    StatusPublisher status_publisher;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      received = received_;
      type = command_type_;
      twist = twist_;
      jog = joint_jog_;
      pose = pose_;
      servo = servo_;
      publisher = publisher_;
      status_publisher = status_publisher_;
    }
    const bool fresh = received != Clock::time_point{} &&
                       Clock::now() - received < timeout;
    const bool ready = fresh && (!ready_ || ready_());
    bool sent = false;
    if (servo && ready) {
      automsgs::msgs::sensor_msgs::JointState out;
      bool ok = false;
      switch (type) {
        case CommandType::kJointJog:
          ok = servo->UpdateJointJog(jog, &out);
          break;
        case CommandType::kPose:
          ok = servo->UpdatePose(pose, &out);
          break;
        case CommandType::kTwist:
        default:
          ok = servo->Update(twist, &out);
          break;
      }
      if (ok && publisher && out.position_size() > 0 &&
          Clock::now() - received < timeout && running_.load()) {
        publisher(out);
        sent = true;
      }
      if (status_publisher) {
        status_publisher(servo->GetStatus());
      }
    } else if (received != Clock::time_point{}) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (received_ == received) received_ = {};
      }
      if (status_publisher) {
        status_publisher(fresh ? CartesianServoStatus::kStateStale
                               : CartesianServoStatus::kCommandTimeout);
      }
    }
    if (!sent && publishing) {
      if (servo) servo->ResetFilter();
      if (stop_) stop_();
    }
    publishing = sent;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  if (publishing && stop_) stop_();
}

}  // namespace servo
}  // namespace automanip
