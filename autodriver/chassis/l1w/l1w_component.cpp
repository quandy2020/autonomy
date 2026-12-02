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
 * @file l1w_component.cpp
 * @brief L1wComponent (implementation).
 */

#include "chassis/l1w/l1w_component.hpp"

#include "chassis/l1w/driver.hpp"
#include "autolink/common/log.hpp"

namespace autodriver {
namespace chassis {
namespace l1w {

void L1wComponent::CustomizeConfig(Config* config) {
  (void)&CreateL1wChassisDriver;
  if (config == nullptr) {
    return;
  }
  config->chassis.enable = true;
  if (config->chassis.backend.empty() || config->chassis.backend == "stub" ||
      config->chassis.backend == "sim" || config->chassis.backend == "fake") {
    config->chassis.backend = "l1w";
  }
  if (config->chassis.locomotion.empty() ||
      config->chassis.locomotion == "differential") {
    config->chassis.locomotion = "wheel_legged";
  }
  if (config->chassis.tools.empty()) {
    config->chassis.tools = {
        "lie",         "passive",     "stand",       "cancel_crawl",
        "cancel_climb", "climb",      "crawl",       "move",
        "attitude",    "shake_hand",  "rear_squat"};
  }
  if (config->chassis.tool_cmd_channel.empty()) {
    config->chassis.tool_cmd_channel = "/chassis/tool";
  }
  if (config->chassis.supports_lateral.empty()) {
    config->chassis.supports_lateral = "true";
  }
}

void L1wComponent::OnStarted(const Config& config) {
  const auto& p = config.chassis.params;
  const auto host_it = p.find("host");
  AINFO << "L1wComponent detail locomotion=" << config.chassis.locomotion
        << " host=" << (host_it != p.end() ? host_it->second : "(default)")
#if defined(AUTODRIVER_HAVE_GENISOM_L1W)
        << " sdk=linked";
#else
        << " sdk=simulate-only";
#endif
}

}  // namespace l1w
}  // namespace chassis
}  // namespace autodriver

AUTOLINK_REGISTER_COMPONENT(autodriver::chassis::l1w::L1wComponent)
