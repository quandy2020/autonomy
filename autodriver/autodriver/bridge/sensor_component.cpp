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
 * @file sensor_component.cpp
 * @brief SensorComponent and per-modality subclasses (implementation).
 */

#include "autodriver/bridge/sensor_component.hpp"

#include <algorithm>

#include "autodriver/config_loader.hpp"
#include "autolink/common/log.hpp"

namespace autodriver {
namespace bridge {
namespace {

Config LoadSensorComponentConfig(const std::string& config_path) {
  if (config_path.empty()) {
    return LoadConfig();
  }
  return LoadConfig({}, config_path);
}

bool IsCameraEmbeddedImu(const Config::Sensor& sensor) {
  if (sensor.module != "ImuModule") {
    return false;
  }
  return sensor.backend == "realsense" || sensor.backend == "orbbec" ||
         sensor.id.rfind("camera/", 0) == 0;
}

}  // namespace

bool SensorComponent::Init() {
  Config config;
  try {
    config = LoadSensorComponentConfig(ConfigFilePath());
  } catch (const std::exception& ex) {
    AERROR << ComponentTag() << ": load config failed: " << ex.what();
    return false;
  }

  config.sensors.erase(
      std::remove_if(config.sensors.begin(), config.sensors.end(),
                     [this](const Config::Sensor& s) {
                       return !AcceptsSensor(s);
                     }),
      config.sensors.end());

  publisher_ = std::make_unique<Publisher>(node_);
  if (!publisher_->Initialize()) {
    AERROR << ComponentTag() << ": Publisher::Initialize failed";
    Clear();
    return false;
  }

  // Start joy teleop before sensors so /cmd_vel is ready even if a sensor SDK
  // blocks during startup.
  if (EnableJoy() && config.joy.enable) {
    joy_teleop_ = std::make_unique<joy::JoyTeleop>();
    if (!joy_teleop_->Start(publisher_->GetNode(), config)) {
      AERROR << ComponentTag() << ": JoyTeleop::Start failed";
      Clear();
      return false;
    }
  }

  manager_ = std::make_unique<SensorManager>(config);
  manager_->SetSampleSink(publisher_.get());
  if (!manager_->Initialize() || !manager_->Start()) {
    AERROR << ComponentTag() << ": SensorManager start failed";
    Clear();
    return false;
  }

  if (EnablePoseFeeder()) {
    pose_feeder_ = std::make_unique<PoseFeeder>();
    if (!pose_feeder_->Start(publisher_->GetNode(), manager_.get(), config)) {
      AERROR << ComponentTag() << ": PoseFeeder::Start failed";
      Clear();
      return false;
    }
  }

  AINFO << ComponentTag() << " init ok name=" << node_->Name()
        << " sensors=" << config.sensors.size()
        << " attached=" << manager_->AttachedCount()
        << " joy=" << ((EnableJoy() && config.joy.enable) ? "true" : "false");
  return true;
}

void SensorComponent::Clear() {
  if (pose_feeder_) {
    pose_feeder_->Stop();
    pose_feeder_.reset();
  }
  if (manager_) {
    manager_->Stop();
    manager_.reset();
  }
  if (joy_teleop_) {
    joy_teleop_->Stop();
    joy_teleop_.reset();
  }
  publisher_.reset();
}

bool LidarComponent::AcceptsSensor(const Config::Sensor& sensor) const {
  return sensor.module == "Lidar2dModule" || sensor.module == "Lidar3dModule" ||
         sensor.module == "LidarModule";
}

bool CameraComponent::AcceptsSensor(const Config::Sensor& sensor) const {
  return sensor.module == "CameraModule" ||
         sensor.module == "PointCloudModule" || IsCameraEmbeddedImu(sensor);
}

bool PeripheralsComponent::AcceptsSensor(const Config::Sensor& sensor) const {
  if (IsCameraEmbeddedImu(sensor)) {
    return false;
  }
  return sensor.module == "ImuModule" || sensor.module == "GpsModule" ||
         sensor.module == "RadarModule" ||
         sensor.module == "MicrophoneModule" || sensor.module == "RangeModule";
}

}  // namespace bridge
}  // namespace autodriver

AUTOLINK_REGISTER_COMPONENT(autodriver::bridge::SensorComponent)
AUTOLINK_REGISTER_COMPONENT(autodriver::bridge::LidarComponent)
AUTOLINK_REGISTER_COMPONENT(autodriver::bridge::CameraComponent)
AUTOLINK_REGISTER_COMPONENT(autodriver::bridge::PeripheralsComponent)
