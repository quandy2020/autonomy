/*
 * Copyright 2026 Autodriver contributors duyongquan (quandy2020@126.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file config_loader_chassis.cpp
 * @brief YAML parsing for the top-level chassis: section.
 */

#include <string>

#include "autodriver/config_loader_internal.hpp"

namespace autodriver {
namespace config_detail {
namespace {

std::string ReadTriStateString(const YAML::Node& node, const char* key) {
    std::string out = ReadString(node, key);
    if (out.empty() && node[key] && node[key].IsScalar()) {
        try {
            out = node[key].as<bool>() ? "true" : "false";
        } catch (const YAML::Exception&) {
        }
    }
    return out;
}

}  // namespace

void ParseChassisConfig(const YAML::Node& ch,
                        const std::string& config_search_root,
                        Config::Chassis* out) {
    if (!ch || out == nullptr) {
        return;
    }

    out->enable = ReadBool(ch, "enable", out->enable);

    const std::string id = ReadString(ch, "id");
    if (!id.empty()) {
        out->id = id;
    } else {
        const std::string name = ReadString(ch, "name");
        if (!name.empty()) {
            out->id = "chassis/" + name;
        }
    }

    const std::string backend = ReadString(ch, "backend");
    if (!backend.empty()) {
        out->backend = backend;
    }

    const std::string cmd = ReadString(ch, "cmd_vel_channel");
    if (!cmd.empty()) {
        out->cmd_vel_channel = cmd;
    }
    const std::string state = ReadString(ch, "state_channel");
    if (!state.empty()) {
        out->state_channel = state;
    }
    if (ch["event_channel"]) {
        out->event_channel = ReadString(ch, "event_channel");
    }
    if (ch["odom_channel"]) {
        out->odom_channel = ReadString(ch, "odom_channel");
    }
    if (ch["capability_channel"]) {
        out->capability_channel = ReadString(ch, "capability_channel");
    }
    if (ch["mode_cmd_channel"]) {
        out->mode_cmd_channel = ReadString(ch, "mode_cmd_channel");
    }
    if (ch["mode_state_channel"]) {
        out->mode_state_channel = ReadString(ch, "mode_state_channel");
    }
    if (ch["tool_cmd_channel"]) {
        out->tool_cmd_channel = ReadString(ch, "tool_cmd_channel");
    }

    out->watchdog_ms = ReadInt(ch, "watchdog_ms", out->watchdog_ms);
    out->command_max_age_ms =
        ReadInt(ch, "command_max_age_ms", out->command_max_age_ms);
    out->odom_period_ms = ReadInt(ch, "odom_period_ms", out->odom_period_ms);
    out->capability_period_ticks =
        ReadInt(ch, "capability_period_ticks", out->capability_period_ticks);

    const std::string odom_frame = ReadString(ch, "odom_frame_id");
    if (!odom_frame.empty()) {
        out->odom_frame_id = odom_frame;
    }
    const std::string base_frame = ReadString(ch, "base_frame_id");
    if (!base_frame.empty()) {
        out->base_frame_id = base_frame;
    }

    out->max_linear_speed =
        ReadDouble(ch, "max_linear_speed", out->max_linear_speed);
    out->max_angular_speed =
        ReadDouble(ch, "max_angular_speed", out->max_angular_speed);
    out->max_linear_accel =
        ReadDouble(ch, "max_linear_accel", out->max_linear_accel);
    out->min_turning_radius =
        ReadDouble(ch, "min_turning_radius", out->min_turning_radius);

    const std::string locomotion = ReadString(ch, "locomotion");
    if (!locomotion.empty()) {
        out->locomotion = locomotion;
    }
    if (ch["supports_lateral"]) {
        out->supports_lateral = ReadTriStateString(ch, "supports_lateral");
    }
    if (ch["supports_inplace_turn"]) {
        out->supports_inplace_turn =
            ReadTriStateString(ch, "supports_inplace_turn");
    }

    out->require_arm = ReadBool(ch, "require_arm", out->require_arm);
    out->has_dock = ReadBool(ch, "has_dock", out->has_dock);
    out->has_joint_bypass =
        ReadBool(ch, "has_joint_bypass", out->has_joint_bypass);

    if (ch["tools"] && ch["tools"].IsSequence()) {
        out->tools.clear();
        for (const auto& tool : ch["tools"]) {
            if (!tool.IsScalar()) {
                continue;
            }
            try {
                const std::string name = tool.as<std::string>();
                if (!name.empty()) {
                    out->tools.push_back(name);
                }
            } catch (const YAML::Exception&) {
            }
        }
    }

    ReadParamsMap(ch["params"], &out->params);
    MergeParamsFile(config_search_root, ReadParamsFileField(ch), &out->params);
    out->params.erase("params_file");
    ApplyHardwareShorthand(ch, out->backend, &out->params);
}

}  // namespace config_detail
}  // namespace autodriver
