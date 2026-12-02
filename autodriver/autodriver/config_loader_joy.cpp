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
 * @file config_loader_joy.cpp
 * @brief YAML parsing for the top-level joy: section.
 */

#include <string>

#include "autodriver/config_loader_internal.hpp"
#include "autodriver/joy/dualsense_profile.hpp"

namespace autodriver {
namespace config_detail {

void ParseJoyConfig(const YAML::Node& jy, Config::Joy* out) {
    if (!jy || out == nullptr) {
        return;
    }

    out->enable = ReadBool(jy, "enable", out->enable);
    const std::string profile = ReadString(jy, "profile");
    if (!profile.empty()) {
        out->profile = profile;
    }

    // Profile defaults first, then explicit YAML keys override.
    (void)autodriver::joy::ApplyJoyProfile(out->profile, out);

    const std::string device = ReadString(jy, "device");
    if (!device.empty()) {
        out->device = device;
    }
    const std::string joy_ch = ReadString(jy, "joy_channel");
    if (!joy_ch.empty()) {
        out->joy_channel = joy_ch;
    }
    if (jy["cmd_vel_channel"]) {
        out->cmd_vel_channel = ReadString(jy, "cmd_vel_channel");
    }
    const std::string frame = ReadString(jy, "frame_id");
    if (!frame.empty()) {
        out->frame_id = frame;
    }

    out->publish_hz = ReadDouble(jy, "publish_hz", out->publish_hz);
    if (jy["linear_axis"]) {
        out->linear_axis = ReadInt(jy, "linear_axis", out->linear_axis);
    }
    if (jy["angular_axis"]) {
        out->angular_axis = ReadInt(jy, "angular_axis", out->angular_axis);
    }
    if (jy["invert_linear"]) {
        out->invert_linear = ReadBool(jy, "invert_linear", out->invert_linear);
    }
    if (jy["invert_angular"]) {
        out->invert_angular =
            ReadBool(jy, "invert_angular", out->invert_angular);
    }

    out->deadzone = ReadFloat(jy, "deadzone", out->deadzone);
    out->max_linear = ReadDouble(jy, "max_linear", out->max_linear);
    out->max_angular = ReadDouble(jy, "max_angular", out->max_angular);

    if (jy["require_enable"]) {
        out->require_enable =
            ReadBool(jy, "require_enable", out->require_enable);
    }
    if (jy["enable_button"]) {
        out->enable_button = ReadInt(jy, "enable_button", out->enable_button);
    }

    out->max_linear_acc = ReadDouble(jy, "max_linear_acc", out->max_linear_acc);
    out->max_angular_acc =
        ReadDouble(jy, "max_angular_acc", out->max_angular_acc);

    if (jy["bluetooth_connect"]) {
        out->bluetooth_connect =
            ReadBool(jy, "bluetooth_connect", out->bluetooth_connect);
    }
    if (jy["bluetooth_timeout_sec"]) {
        out->bluetooth_timeout_sec =
            ReadInt(jy, "bluetooth_timeout_sec", out->bluetooth_timeout_sec);
    }
}

}  // namespace config_detail
}  // namespace autodriver
