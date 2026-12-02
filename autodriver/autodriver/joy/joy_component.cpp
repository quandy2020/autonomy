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
 * @file joy_component.cpp
 * @brief JoyComponent (implementation).
 */

#include "autodriver/joy/joy_component.hpp"

#include "autodriver/config_loader.hpp"
#include "autolink/common/log.hpp"

namespace autodriver {
namespace joy {

bool JoyComponent::Init() {
  Config config;
  try {
    config = ConfigFilePath().empty() ? LoadConfig()
                                      : LoadConfig({}, ConfigFilePath());
  } catch (const std::exception& ex) {
    AERROR << "JoyComponent: load config failed: " << ex.what();
    return false;
  }
  if (!teleop_.Start(node_.get(), config)) {
    AERROR << "JoyComponent: JoyTeleop::Start failed";
    return false;
  }
  AINFO << "JoyComponent init ok enable="
        << (config.joy.enable ? "true" : "false")
        << " cmd=" << config.joy.cmd_vel_channel;
  return true;
}

void JoyComponent::Clear() { teleop_.Stop(); }

}  // namespace joy
}  // namespace autodriver

AUTOLINK_REGISTER_COMPONENT(autodriver::joy::JoyComponent)
