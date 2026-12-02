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
 * @file sensor_component.hpp
 * @brief Autolink Component<> hosting SensorManager + Publisher (+ optional
 *        JoyTeleop / PoseFeeder) for mainboard DAG deployment, plus
 *        per-modality subclasses sharing one hardware YAML.
 */

#ifndef AUTODRIVER_BRIDGE_SENSOR_COMPONENT_HPP_
#define AUTODRIVER_BRIDGE_SENSOR_COMPONENT_HPP_

#include <memory>

#include "autodriver/bridge/pose_feeder.hpp"
#include "autodriver/bridge/publisher.hpp"
#include "autodriver/joy/joy_teleop.hpp"
#include "autodriver/sensor_manager.hpp"
#include "autolink/component/component.hpp"

namespace autodriver {
namespace bridge {

/**
 * @class autodriver::bridge::SensorComponent
 * @brief Zero-reader Autolink Component<> for all enabled sensors from YAML.
 *
 * DAG components class_name: "autodriver::bridge::SensorComponent"
 * module_library: "libautodriver.so"
 * config_file_path: YAML under AUTODRIVER_PATH/config/ (e.g.
 *   "autodriver_hardware.yaml").
 *
 * Reuses ComponentBase::node_ directly for Publisher, PoseFeeder, and optional
 * JoyTeleop. Chassis runs in its own ChassisComponent / JetAutoComponent /
 * L1wComponent for fault isolation.
 */
class SensorComponent : public autolink::Component<> {
public:
  bool Init() override;

  SensorManager* manager() { return manager_.get(); }
  Publisher* publisher() { return publisher_.get(); }

protected:
  void Clear() override;

  /** @brief Filter hook for per-modality subclasses sharing one YAML. */
  virtual bool AcceptsSensor(const Config::Sensor& /*sensor*/) const {
    return true;
  }

  /** @brief Whether this component should also start JoyTeleop when enabled. */
  virtual bool EnableJoy() const { return true; }

  /** @brief Whether this component should start PoseFeeder (for 3D lidar). */
  virtual bool EnablePoseFeeder() const { return true; }

  /** @brief Human-readable tag for logs. */
  virtual const char* ComponentTag() const { return "SensorComponent"; }

private:
  std::unique_ptr<Publisher> publisher_;
  std::unique_ptr<joy::JoyTeleop> joy_teleop_;
  std::unique_ptr<SensorManager> manager_;
  std::unique_ptr<PoseFeeder> pose_feeder_;
};

/**
 * @class autodriver::bridge::LidarComponent
 * @brief Runs only 2D/3D lidar entries (+ PoseFeeder) from a shared YAML.
 */
class LidarComponent : public SensorComponent {
protected:
  bool AcceptsSensor(const Config::Sensor& sensor) const override;
  bool EnableJoy() const override { return false; }
  bool EnablePoseFeeder() const override { return true; }
  const char* ComponentTag() const override { return "LidarComponent"; }
};

/**
 * @class autodriver::bridge::CameraComponent
 * @brief Runs only camera, point-cloud, and camera-embedded IMU entries so
 *        multi-stream USB DeviceHubs stay inside one process.
 */
class CameraComponent : public SensorComponent {
protected:
  bool AcceptsSensor(const Config::Sensor& sensor) const override;
  bool EnableJoy() const override { return false; }
  bool EnablePoseFeeder() const override { return false; }
  const char* ComponentTag() const override { return "CameraComponent"; }
};

/**
 * @class autodriver::bridge::PeripheralsComponent
 * @brief Runs lightweight serial/CAN/USB peripherals (standalone IMU, GPS,
 *        Radar, Microphone, Range) from a shared YAML.
 */
class PeripheralsComponent : public SensorComponent {
protected:
  bool AcceptsSensor(const Config::Sensor& sensor) const override;
  bool EnableJoy() const override { return false; }
  bool EnablePoseFeeder() const override { return false; }
  const char* ComponentTag() const override { return "PeripheralsComponent"; }
};

}  // namespace bridge
}  // namespace autodriver

#endif  // AUTODRIVER_BRIDGE_SENSOR_COMPONENT_HPP_
