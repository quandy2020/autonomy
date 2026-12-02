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
 * @file chassis_component.hpp
 * @brief Autolink Component<> wrapping ChassisManager (DAG / mainboard).
 */

#ifndef AUTODRIVER_CHASSIS_CHASSIS_COMPONENT_HPP_
#define AUTODRIVER_CHASSIS_CHASSIS_COMPONENT_HPP_

#include <string>

#include "chassis/chassis_manager.hpp"
#include "autolink/component/component.hpp"

namespace autodriver {
namespace chassis {

/**
 * @class autodriver::chassis::ChassisComponent
 * @brief Zero-reader Autolink Component<> that loads YAML and starts ChassisManager.
 *
 * DAG components class_name: "autodriver::chassis::ChassisComponent"
 * config_file_path: YAML with chassis: block (e.g. chassis/jetauto.yaml).
 * Vendor chassis components (JetAutoComponent, L1wComponent) subclass this
 * and override DefaultConfigPath() / CustomizeConfig() / OnStarted().
 */
class ChassisComponent : public autolink::Component<> {
public:
  bool Init() override;

protected:
  void Clear() override;

  /** @brief Fallback YAML basename when DAG config_file_path is empty. */
  virtual std::string DefaultConfigPath() const { return {}; }

  /** @brief Optional hook to link backend factory and apply vendor defaults. */
  virtual void CustomizeConfig(Config* /*config*/) {}

  /** @brief Optional hook called after ChassisManager::Start succeeds. */
  virtual void OnStarted(const Config& /*config*/) {}

  /** @brief Human-readable component tag for logs. */
  virtual const char* ComponentTag() const { return "ChassisComponent"; }

  ChassisManager& manager() { return manager_; }
  const ChassisManager& manager() const { return manager_; }

private:
  ChassisManager manager_;
};

}  // namespace chassis
}  // namespace autodriver

#endif  // AUTODRIVER_CHASSIS_CHASSIS_COMPONENT_HPP_
