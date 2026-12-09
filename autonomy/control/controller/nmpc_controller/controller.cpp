/*
 * Copyright 2025 The Openbot Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file controller.cpp
 * @brief Implementation of nmpc_controller::NMPCController
 */

#include "autonomy/control/controller/nmpc_controller/controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

#include "autolink/class_loader/class_loader_register_macro.hpp"
#include "autolink/common/log.hpp"
#include "autonomy/control/controller/nmpc_controller/parameter_defaults.hpp"
#include "autonomy/control/proto/controller_options.pb.h"
#include "autonomy/map/costmap_2d/filters/filter_values.hpp"

namespace autonomy {
namespace control {
namespace controller {
namespace nmpc_controller {

/** Planar half turn, radians. */
constexpr double kPi = 3.14159265358979323846;


namespace {

/**
 * @brief Extract yaw from a geometry_msgs quaternion (Z-up, planar robot).
 */
double YawFromPose(const automsgs::msgs::geometry_msgs::Pose& pose) {
    const auto& q = pose.orientation();
    return std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                      1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
}

/**
 * @brief Publish zero linear/angular velocity.
 */
void SetZeroVelocity(automsgs::msgs::geometry_msgs::TwistStamped& cmd_vel) {
    cmd_vel.mutable_twist()->mutable_linear()->set_x(0.0);
    cmd_vel.mutable_twist()->mutable_linear()->set_y(0.0);
    cmd_vel.mutable_twist()->mutable_linear()->set_z(0.0);
    cmd_vel.mutable_twist()->mutable_angular()->set_x(0.0);
    cmd_vel.mutable_twist()->mutable_angular()->set_y(0.0);
    cmd_vel.mutable_twist()->mutable_angular()->set_z(0.0);
}

/**
 * @brief Map NMPC command [v, omega] to TwistStamped.
 */
void ApplyCommand(const NmpcOptimizer::SolveResult& result,
                  automsgs::msgs::geometry_msgs::TwistStamped& cmd_vel) {
    cmd_vel.mutable_twist()->mutable_linear()->set_x(result.cmd(0));
    cmd_vel.mutable_twist()->mutable_linear()->set_y(0.0);
    cmd_vel.mutable_twist()->mutable_linear()->set_z(0.0);
    cmd_vel.mutable_twist()->mutable_angular()->set_x(0.0);
    cmd_vel.mutable_twist()->mutable_angular()->set_y(0.0);
    cmd_vel.mutable_twist()->mutable_angular()->set_z(result.cmd(1));
}
}  // namespace

double NMPCController::NormalizeAngle(double yaw) {
    while (yaw > M_PI) {
        yaw -= 2.0 * M_PI;
    }
    while (yaw < -M_PI) {
        yaw += 2.0 * M_PI;
    }
    return yaw;
}

void NMPCController::Configure(const proto::ControllerOptions& options,
                               std::string name,
                               std::shared_ptr<transform::Buffer> tf_buffer,
                               std::shared_ptr<map::costmap_2d::Costmap2DWrapper>
                                   costmap_wrapper) {
    plugin_name_ = std::move(name);
    tf_buffer_ = std::move(tf_buffer);
    costmap_wrapper_ = std::move(costmap_wrapper);
    base_options_ = ApplyDefaults(options.nmpc_controller_options());
    options_ = base_options_;
    initial_max_linear_vel_ = base_options_.max_linear_vel();

    path_transformer_.Configure(tf_buffer_, costmap_wrapper_, options_);
    collision_checker_.Configure(costmap_wrapper_, options_);
    optimizer_ = std::make_unique<NmpcOptimizer>(options_);

    AINFO << "Configured NMPC controller: " << plugin_name_
          << " solver=" << optimizer_->solver_type()
          << " horizon=" << options_.horizon_steps()
          << " dt=" << options_.model_dt()
          << " collision_check=" << (options_.enable_collision_check() ? "on"
                                                                        : "off");
}

void NMPCController::Cleanup() {
    optimizer_.reset();
    has_control_state_ = false;
}

void NMPCController::Activate() {}

void NMPCController::Deactivate() {
    AINFO << "Deactivating NMPC controller: " << plugin_name_;
}

void NMPCController::Reset() {
    path_progress_s_ = 0.0;
    has_control_state_ = false;
    last_goal_checker_ = nullptr;
    last_dist_to_goal_ = std::numeric_limits<double>::infinity();
    last_angle_to_goal_ = std::numeric_limits<double>::infinity();
    if (optimizer_) {
        optimizer_->Reset();
    }
}

void NMPCController::SetPlan(const automsgs::msgs::nav_msgs::Path& plan) {
    global_plan_ = plan;
    path_transformer_.SetPlan(global_plan_);
    path_progress_s_ = 0.0;
    has_control_state_ = false;
    last_dist_to_goal_ = std::numeric_limits<double>::infinity();
    last_angle_to_goal_ = std::numeric_limits<double>::infinity();
    if (optimizer_) {
        optimizer_->Reset();
    }
}

void NMPCController::SetSpeedLimit(const double& speed_limit,
                                     const bool& percentage) {
    speed_limit_ = speed_limit;
    speed_limit_percentage_ = percentage;
    options_ = base_options_;
    if (speed_limit == map::costmap_2d::NO_SPEED_LIMIT) {
        // Restore defaults from base options.
    } else if (percentage) {
        options_.set_max_linear_vel(
            std::max(initial_max_linear_vel_ * speed_limit / 100.0,
                     options_.min_linear_vel()));
    } else if (speed_limit > 0.0) {
        options_.set_max_linear_vel(
            std::max(speed_limit, options_.min_linear_vel()));
    }
    if (optimizer_) {
        optimizer_->UpdateOptions(options_);
    }
}

bool NMPCController::UpdateLocalPath(
    const automsgs::msgs::geometry_msgs::PoseStamped& pose) {
    const auto local_plan = path_transformer_.Transform(pose);
    if (local_plan.poses().empty()) {
        return false;
    }
    path_.SetPlan(local_plan);
    return true;
}

void NMPCController::CacheControlState(
    const automsgs::msgs::geometry_msgs::PoseStamped& pose,
    const automsgs::msgs::geometry_msgs::TwistStamped& velocity,
    common::GoalChecker* goal_checker) {
    last_robot_pose_ = pose;
    last_robot_velocity_ = velocity.twist();
    last_goal_pose_ = path_.GoalPose();
    last_goal_checker_ = goal_checker;
    has_control_state_ = true;

    const auto goal = path_.Goal();
    const double dx = pose.pose().position().x() - goal.x;
    const double dy = pose.pose().position().y() - goal.y;
    last_dist_to_goal_ = std::hypot(dx, dy);
    last_angle_to_goal_ =
        NormalizeAngle(YawFromPose(pose.pose()) - goal.yaw);
}

bool NMPCController::IsGoalReached(double dist_tolerance,
                                   double angle_tolerance) {
    if (has_control_state_ && last_goal_checker_ != nullptr) {
        return last_goal_checker_->IsGoalReached(
            last_robot_pose_.pose(), last_goal_pose_, last_robot_velocity_);
    }
    if (!std::isfinite(last_dist_to_goal_) ||
        !std::isfinite(last_angle_to_goal_)) {
        return false;
    }
    return last_dist_to_goal_ <= dist_tolerance &&
           std::fabs(last_angle_to_goal_) <= angle_tolerance;
}

double NMPCController::UpdatePathProgress(
    const automsgs::msgs::geometry_msgs::Pose& pose) {
    if (path_.empty()) {
        return 0.0;
    }

    const double search_behind = options_.path_search_window() > 0.0
                                     ? options_.path_search_window()
                                     : 1.0;
    const auto closest = path_.ClosestPointOnPath(
        pose.position().x(), pose.position().y(), path_progress_s_,
        search_behind);
    path_progress_s_ = std::max(path_progress_s_, closest.arc_length);

    const double lookahead =
        options_.lookahead_dist() > 0.0 ? options_.lookahead_dist() : 0.5;
    return std::min(path_.PathLength(), path_progress_s_ + lookahead);
}

bool NMPCController::SolveAndValidate(
    const DifferentialDriveProblem::StateVector& state, double ref_s,
    NmpcOptimizer::SolveResult* result) {
    if (!optimizer_->Solve(state, path_, ref_s, result)) {
        return false;
    }
    return collision_checker_.IsTrajectoryFree(result->predicted_states);
}

uint32 NMPCController::ComputeVelocityCommands(
    const automsgs::msgs::geometry_msgs::PoseStamped& pose,
    const automsgs::msgs::geometry_msgs::TwistStamped& velocity,
    automsgs::msgs::geometry_msgs::TwistStamped& cmd_vel,
    common::GoalChecker* goal_checker, std::string& message) {
    if (!optimizer_ || global_plan_.poses().empty()) {
        message = "NMPC: empty plan";
        return proto::CONTROLLER_RESULT_INVALID_PATH;
    }

    if (!UpdateLocalPath(pose)) {
        message = "NMPC: failed to transform path";
        return proto::CONTROLLER_RESULT_TF_ERROR;
    }

    CacheControlState(pose, velocity, goal_checker);
    if (goal_checker != nullptr &&
        goal_checker->IsGoalReached(pose.pose(), path_.GoalPose(),
                                    velocity.twist())) {
        SetZeroVelocity(cmd_vel);
        message.clear();
        return proto::CONTROLLER_RESULT_SUCCESS;
    }

    DifferentialDriveProblem::StateVector state;
    state(0) = pose.pose().position().x();
    state(1) = pose.pose().position().y();
    state(2) = YawFromPose(pose.pose());

    const double ref_s = UpdatePathProgress(pose.pose());

    /*
     * The optimizer always rolls out horizon_steps * model_dt seconds. At the
     * configured top speed that rollout is about a metre long, so a goal or a
     * corridor end closer than that makes every candidate collide and the
     * controller refuses to move at all. Cap the tracked speed so the rollout
     * stays inside the distance still to be driven.
     */
    proto::NMPCControllerOptions solve_options = options_;
    const double remaining = path_.PathLength() - path_progress_s_;
    const double horizon_seconds =
        static_cast<double>(std::max(options_.horizon_steps(), 1)) *
        (options_.model_dt() > 0.0 ? options_.model_dt() : 0.05);
    const double min_vel =
        std::max(options_.min_approach_linear_vel(), options_.min_linear_vel());
    if (horizon_seconds > 0.0 && remaining > 0.0) {
        /* 0.8 leaves room for tracking error without probing the wall ahead. */
        const double rollout_cap = 0.8 * remaining / horizon_seconds;
        const double approach_dist = options_.approach_velocity_scaling_dist();
        double cap = rollout_cap;
        if (approach_dist > 0.0 && remaining < approach_dist) {
            const double scale = std::max(remaining / approach_dist, 0.0);
            cap = std::min(cap, options_.max_linear_vel() * scale);
        }
        solve_options.set_max_linear_vel(
            std::max(min_vel, std::min(options_.max_linear_vel(), cap)));
        optimizer_->UpdateOptions(solve_options);
    }

    /*
     * Align with the local reference before optimizing. When the robot is
     * stationary and the path starts behind it, DDP routinely fails to find a
     * solution that turns first and drives later; a deterministic in-place
     * rotation toward the reference removes that failure mode. The rotation is
     * still certified against the costmap before it is issued.
     */
    {
        const auto ahead = path_.SampleAlongPath(ref_s + 0.30, 0.10, 0);
        const double bearing =
            std::atan2(ahead.y - state(1), ahead.x - state(0));
        double error = bearing - state(2);
        while (error > kPi) error -= 2.0 * kPi;
        while (error < -kPi) error += 2.0 * kPi;
        if (std::fabs(error) > 0.6) {
            const double rate = std::copysign(
                std::min(options_.max_angular_vel(),
                         std::fabs(error) * 1.5),
                error);
            std::vector<DifferentialDriveProblem::StateVector> rollout;
            DifferentialDriveProblem::StateVector probe = state;
            const double dt =
                options_.model_dt() > 0.0 ? options_.model_dt() : 0.05;
            for (int i = 0; i < 10; ++i) {
                probe(2) += rate * dt;
                rollout.push_back(probe);
            }
            if (options_.enable_collision_check() &&
                !collision_checker_.IsTrajectoryFree(rollout)) {
                AINFO_EVERY(20) << "NMPC align blocked by geometry error="
                                << error;
            } else {
                cmd_vel.mutable_twist()->mutable_linear()->set_x(0.0);
                cmd_vel.mutable_twist()->mutable_angular()->set_z(rate);
                *cmd_vel.mutable_header() = pose.header();
                message.clear();
                AINFO_EVERY(20) << "NMPC align rotate error=" << error
                                << " rate=" << rate;
                return proto::CONTROLLER_RESULT_SUCCESS;
            }
        }
    }

    NmpcOptimizer::SolveResult result;
    /*
     * Keep solver failure and collision rejection apart. Both used to surface
     * as "no collision-free command", which hid an infeasible QP behind a
     * geometry message.
     */
    bool solver_ok = optimizer_->Solve(state, path_, ref_s, &result);
    bool collision_free =
        solver_ok && collision_checker_.IsTrajectoryFree(result.predicted_states);
    // Retry once at half speed if the rollout collides.
    if (solver_ok && !collision_free && options_.enable_collision_check()) {
        proto::NMPCControllerOptions reduced = solve_options;
        reduced.set_max_linear_vel(std::max(
            options_.min_linear_vel(), solve_options.max_linear_vel() * 0.5));
        reduced.set_max_angular_vel(solve_options.max_angular_vel() * 0.5);
        optimizer_->UpdateOptions(reduced);
        solver_ok = optimizer_->Solve(state, path_, ref_s, &result);
        collision_free =
            solver_ok && collision_checker_.IsTrajectoryFree(result.predicted_states);
        optimizer_->UpdateOptions(solve_options);
    }
    /*
     * Behind an obstacle the optimal rollout wants to turn first, but DDP can
     * converge to a forward-only solution that collides. Re-solve with
     * translation effectively disabled so the solver is free to produce a pure
     * in-place rotation toward the plan; that is how a differential-drive robot
     * leaves a wall it is facing.
     */
    if (solver_ok && !collision_free && options_.enable_collision_check()) {
        proto::NMPCControllerOptions rotate_only = solve_options;
        rotate_only.set_max_linear_vel(0.02);
        optimizer_->UpdateOptions(rotate_only);
        const bool rotate_ok = optimizer_->Solve(state, path_, ref_s, &result);
        const bool rotate_free =
            rotate_ok && collision_checker_.IsTrajectoryFree(result.predicted_states);
        optimizer_->UpdateOptions(solve_options);
        if (rotate_ok && rotate_free) {
            solver_ok = true;
            collision_free = true;
        }
    }
    const bool solved = solver_ok && collision_free;

    /* Restore the configured speed limits after this cycle's solve. */
    optimizer_->UpdateOptions(options_);

    if (!solved) {
        /*
         * Last resort: an analytic pure-pursuit command along the same
         * reference. Both optimizers can return an infeasible or colliding
         * rollout on a trivial path after a large heading change, and stalling
         * there strands the robot. The pursuit command is certified with the
         * same collision check before it is issued.
         */
        const auto try_pursuit = [&]() -> bool {
            const auto look = path_.SampleAlongPath(ref_s + 0.5, 0.0, 0);
            double alpha =
                std::atan2(look.y - state(1), look.x - state(0)) - state(2);
            while (alpha > kPi) alpha -= 2.0 * kPi;
            while (alpha < -kPi) alpha += 2.0 * kPi;
            const double max_v = std::max(0.0, options_.max_linear_vel());
            const double v = std::clamp(
                max_v * (1.0 - std::fabs(alpha) / 1.2), 0.05, max_v);
            const double w = std::clamp(1.8 * alpha,
                                        -options_.max_angular_vel(),
                                        options_.max_angular_vel());
            std::vector<DifferentialDriveProblem::StateVector> rollout;
            DifferentialDriveProblem::StateVector probe = state;
            const double dt =
                options_.model_dt() > 0.0 ? options_.model_dt() : 0.05;
            for (int i = 0; i < 12; ++i) {
                probe(0) += v * std::cos(probe(2)) * dt;
                probe(1) += v * std::sin(probe(2)) * dt;
                probe(2) += w * dt;
                rollout.push_back(probe);
            }
            if (options_.enable_collision_check() &&
                !collision_checker_.IsTrajectoryFree(rollout)) {
                return false;
            }
            cmd_vel.mutable_twist()->mutable_linear()->set_x(v);
            cmd_vel.mutable_twist()->mutable_angular()->set_z(w);
            *cmd_vel.mutable_header() = pose.header();
            message.clear();
            AINFO_EVERY(20) << "NMPC pursuit fallback v=" << v << " w=" << w
                            << " alpha=" << alpha << " reason="
                            << (solver_ok ? "collision" : "infeasible");
            return true;
        };
        if (try_pursuit()) {
            return proto::CONTROLLER_RESULT_SUCCESS;
        }
        if (!solver_ok) {
            message = "NMPC: solver infeasible";
            return proto::CONTROLLER_RESULT_NO_VALID_CMD;
        }
        std::ostringstream detail;
        detail.setf(std::ios::fixed);
        detail.precision(3);
        detail << "NMPC: predicted trajectory collides states="
               << result.predicted_states.size() << " pose=(" << state(0) << ","
               << state(1) << "," << state(2) << ")";
        message = detail.str();
        return proto::CONTROLLER_RESULT_COLLISION;
    }

    ApplyCommand(result, cmd_vel);
    message.clear();
    return proto::CONTROLLER_RESULT_SUCCESS;
}

}  // namespace nmpc_controller
}  // namespace controller
}  // namespace control
}  // namespace autonomy

// Plugins
CLASS_LOADER_REGISTER_CLASS(
    autonomy::control::controller::nmpc_controller::NMPCController,
    autonomy::control::common::ControllerInterface)
