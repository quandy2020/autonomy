/*
 * Copyright 2025 The Openbot Authors (duyongquan)
 */

/**
 * @file runtime.hpp
 * @brief Encode → infer → decode without ControllerServer wiring.
 */

#pragma once

#include <future>
#include <memory>
#include <string>
#include <vector>

#include <automsgs/msgs/geometry_msgs/twist.pb.h>
#include <automsgs/msgs/sensor_msgs/joint_state.pb.h>
#include <Eigen/Core>

#include "autonomy/common/network/common/tensor.hpp"
#include "autonomy/control/controller/policy_controller/model.hpp"
#include "autonomy/control/controller/policy_controller/types.hpp"

namespace autonomy {
namespace control {
namespace controller {
namespace policy_controller {

/**
 * @brief Reusable hot-path buffers for @ref PredictTwist.
 */
struct PolicyRuntimeBuffers {
    ::autonomy::common::network::FloatTensorMap inputs;
    ::autonomy::common::network::FloatTensorMap outputs;
    std::vector<float> action_sequence;
    /** @brief Complete selected robot-frame spline controls, retained for native tracking. */
    std::vector<Eigen::Vector3d> selected_sand_controls;
    /** @brief All finite SanD candidate splines (robot frame) for Autoviz. */
    std::vector<std::vector<Eigen::Vector3d>> sand_candidate_controls;
    /** @brief Set only while the native controller reference is reusable. */
    bool reuse_sand_reference{false};
    /**
     * @brief Previous selected-plan velocity (SanD v_prev); robot frame.
     */
    Eigen::Vector3d previous_plan_heading{Eigen::Vector3d::Zero()};
    bool has_previous_plan_heading{false};
    automsgs::msgs::sensor_msgs::JointState joint_command;
    bool has_joint_command{false};
    std::vector<float> last_joint_action;
    std::vector<float> proprio_history;
};

/**
 * @brief Tracks at most one abandoned async forward after infer_timeout.
 *
 * Keeps the model + heap buffers alive until ORT finishes so hot-path buffers
 * are never raced. Next ticks that see @c Busy() force zero until reaped.
 */
struct InferWatchdog {
    std::future<bool> pending;
    PolicyModel::ConstSharedPointer model;
    std::shared_ptr<PolicyRuntimeBuffers> buffers;
    std::shared_ptr<automsgs::msgs::geometry_msgs::Twist> action;
    std::shared_ptr<std::string> error;

    void ReapIfReady();
    bool Busy() const;
    void Reset();
};

/**
 * @brief Run one policy inference tick; SanD retains spline geometry for native tracking.
 *
 * Pass a non-null @p watchdog with @c budget.Enabled() to enforce
 * single-shot forward via @c wait_for (abandoned late results stay in the
 * watchdog). Diffusion still uses step-level soft budget checks.
 *
 * @return true on success.
 */
bool PredictTwist(PolicyModel::ConstSharedPointer model,
                  const ObservationSnapshot& snapshot,
                  const ObservationEncodeContext& encode_context,
                  PolicyRuntimeBuffers* buffers,
                  automsgs::msgs::geometry_msgs::Twist* action,
                  std::string* error = nullptr, bool* zero_filled = nullptr,
                  InferBudget* budget = nullptr,
                  InferWatchdog* watchdog = nullptr);

}  // namespace policy_controller
}  // namespace controller
}  // namespace control
}  // namespace autonomy
