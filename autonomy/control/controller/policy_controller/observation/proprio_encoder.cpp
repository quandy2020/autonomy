/*
 * Copyright 2026 The Openbot Authors (duyongquan)
 */

#include "autonomy/control/controller/policy_controller/observation/proprio_encoder.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace autonomy {
namespace control {
namespace controller {
namespace policy_controller {
namespace {

float SafeScale(float value, float fallback) {
    return value > 0.0f ? value : fallback;
}

void GravityBody(const automsgs::msgs::geometry_msgs::Quaternion& q,
                 float* gx, float* gy, float* gz) {
    const float x = static_cast<float>(q.x());
    const float y = static_cast<float>(q.y());
    const float z = static_cast<float>(q.z());
    const float w = static_cast<float>(q.w());
    *gx = 2.0f * (x * z - w * y);
    *gy = 2.0f * (y * z + w * x);
    *gz = 1.0f - 2.0f * (x * x + y * y);
    *gz = -*gz;
}

}  // namespace

bool EncodeProprio(const ObservationSnapshot& snapshot,
                   const proto::ObservationInput& input,
                   const ObservationEncodeContext& context,
                   std::vector<float>* output, std::string* error) {
    if (output == nullptr) {
        return false;
    }
    if (snapshot.joint_state == nullptr) {
        if (error != nullptr) {
            *error = "Proprio modality requires /joint_states";
        }
        return false;
    }

    const proto::JointAction& joint = context.joint_action;
    // Qinzx03/DreamWaQ_Lab: 45-D proprio (no base lin vel) × H=5 history.
    const int num_obs = joint.num_obs() > 0 ? joint.num_obs() : 45;
    const int history = joint.history_steps() > 0 ? joint.history_steps() : 5;
    const int n_joints = joint.joint_names_size() > 0 ? joint.joint_names_size()
                                                      : 12;
    std::vector<float> tick(static_cast<std::size_t>(num_obs), 0.0f);

    const float ang_s = SafeScale(joint.ang_vel_scale(), 0.2f);
    const float pos_s = SafeScale(joint.dof_pos_scale(), 1.0f);
    const float vel_s = SafeScale(joint.dof_vel_scale(), 0.05f);
    const float cmd_lin = SafeScale(joint.cmd_lin_scale(), 1.0f);
    const float cmd_ang = SafeScale(joint.cmd_ang_scale(), 1.0f);

    if (snapshot.imu != nullptr) {
        tick[0] = static_cast<float>(snapshot.imu->angular_velocity().x()) * ang_s;
        tick[1] = static_cast<float>(snapshot.imu->angular_velocity().y()) * ang_s;
        tick[2] = static_cast<float>(snapshot.imu->angular_velocity().z()) * ang_s;
        GravityBody(snapshot.imu->orientation(), &tick[3], &tick[4], &tick[5]);
    } else if (snapshot.pose.has_value()) {
        GravityBody(snapshot.pose->pose().orientation(), &tick[3], &tick[4],
                    &tick[5]);
        if (snapshot.velocity.has_value()) {
            tick[2] = static_cast<float>(
                          snapshot.velocity->twist().angular().z()) *
                      ang_s;
        }
    }

    if (snapshot.command.has_value()) {
        const auto& cmd = snapshot.command->twist();
        tick[6] = static_cast<float>(cmd.linear().x()) * cmd_lin;
        tick[7] = static_cast<float>(cmd.linear().y()) * cmd_lin;
        tick[8] = static_cast<float>(cmd.angular().z()) * cmd_ang;
    }

    std::unordered_map<std::string, int> index;
    for (int i = 0; i < snapshot.joint_state->name_size(); ++i) {
        index[snapshot.joint_state->name(i)] = i;
    }
    for (int j = 0; j < n_joints; ++j) {
        const std::string name =
            j < joint.joint_names_size()
                ? joint.joint_names(j)
                : ("joint_" + std::to_string(j));
        const auto it = index.find(name);
        float q = 0.0f;
        float dq = 0.0f;
        if (it != index.end()) {
            const int i = it->second;
            if (i < snapshot.joint_state->position_size()) {
                q = static_cast<float>(snapshot.joint_state->position(i));
            }
            if (i < snapshot.joint_state->velocity_size()) {
                dq = static_cast<float>(snapshot.joint_state->velocity(i));
            }
        }
        const float home =
            j < joint.default_pos_size() ? joint.default_pos(j) : 0.0f;
        if (9 + j < num_obs) {
            tick[static_cast<std::size_t>(9 + j)] = (q - home) * pos_s;
        }
        if (9 + n_joints + j < num_obs) {
            tick[static_cast<std::size_t>(9 + n_joints + j)] = dq * vel_s;
        }
    }
    const int prev_off = 9 + 2 * n_joints;
    for (int j = 0; j < n_joints && prev_off + j < num_obs; ++j) {
        if (j < static_cast<int>(context.previous_joint_action.size())) {
            tick[static_cast<std::size_t>(prev_off + j)] =
                context.previous_joint_action[static_cast<std::size_t>(j)];
        }
    }

    std::size_t need = static_cast<std::size_t>(num_obs) *
                       static_cast<std::size_t>(history);
    if (input.shape_size() > 0) {
        std::size_t shaped = 1;
        for (int i = 0; i < input.shape_size(); ++i) {
            if (input.shape(i) > 0) {
                shaped *= static_cast<std::size_t>(input.shape(i));
            }
        }
        if (shaped > 0) {
            need = shaped;
        }
    }
    const bool current_only =
        need == static_cast<std::size_t>(num_obs) || input.name() == "current_obs";
    if (current_only) {
        *output = tick;
        if (output->size() != need) {
            output->resize(need, 0.0f);
        }
        return true;
    }

    // Frame-major history (oldest → newest), matching DreamWaQ_Lab CENet.
    output->assign(need, 0.0f);
    const std::size_t tick_n = static_cast<std::size_t>(num_obs);
    const std::size_t frames = need / tick_n;
    if (frames == 0) {
        return true;
    }
    const std::size_t keep_prev = (frames - 1) * tick_n;
    if (context.proprio_history.size() >= tick_n && keep_prev > 0) {
        const std::size_t take =
            std::min(keep_prev, context.proprio_history.size());
        std::copy(context.proprio_history.end() -
                      static_cast<std::ptrdiff_t>(take),
                  context.proprio_history.end(),
                  output->begin() + static_cast<std::ptrdiff_t>(keep_prev - take));
    }
    std::copy(tick.begin(), tick.end(),
              output->begin() + static_cast<std::ptrdiff_t>((frames - 1) * tick_n));
    return true;
}

}  // namespace policy_controller
}  // namespace controller
}  // namespace control
}  // namespace autonomy
