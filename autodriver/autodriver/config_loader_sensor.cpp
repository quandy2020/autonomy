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
 * @file config_loader_sensor.cpp
 * @brief Sensor, folded camera, lidar, and legacy flat sensor YAML parsing.
 */

#include <cctype>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#include "autodriver/config_loader_internal.hpp"
#include "autolink/common/log.hpp"

namespace autodriver {
namespace config_detail {
namespace {

DeviceMatch ReadMatch(const YAML::Node& node) {
    DeviceMatch out;
    if (!node || !node.IsMap()) {
        return out;
    }
    out.subsystem = ReadString(node, "subsystem");
    out.device = ReadString(node, "device");
    out.vendor = ReadString(node, "vendor");
    out.product = ReadString(node, "product");
    out.serial = ReadString(node, "serial");
    return out;
}

void FinalizeSensor(Config::Sensor* sensor) {
    const auto device_it = sensor->params.find("device");
    if (device_it != sensor->params.end() && !device_it->second.empty() &&
        sensor->match.device.empty() &&
        (sensor->backend == "serial" || sensor->backend.empty())) {
        sensor->match.subsystem = "tty";
        sensor->match.device = device_it->second;
    }
}

std::string QualifySensorId(const std::string& name, const char* prefix) {
    if (name.empty()) {
        return {};
    }
    if (name.find('/') != std::string::npos) {
        return name;
    }
    return std::string(prefix) + name;
}

void ReadChannels(const YAML::Node& node, std::vector<std::string>* channels) {
    if (!node || !node["channel"] || channels == nullptr) {
        return;
    }
    const YAML::Node ch = node["channel"];
    if (ch.IsSequence()) {
        for (const auto& item : ch) {
            const std::string value = ScalarToString(item);
            if (!value.empty()) {
                channels->push_back(value);
            }
        }
        return;
    }
    const std::string value = ScalarToString(ch);
    if (!value.empty()) {
        channels->push_back(value);
    }
}

void ApplyPublisherShorthand(const YAML::Node& publisher,
                             std::vector<std::string>* channels,
                             hardware::DriverParams* params) {
    if (!publisher) {
        return;
    }
    if (channels != nullptr && channels->empty()) {
        ReadChannels(publisher, channels);
    }
    int rate = ReadInt(publisher, "rate");
    if (rate <= 0) {
        rate = ReadInt(publisher, "fps");
    }
    SetParamIfAbsent(params, "publish_rate_hz", rate);
}

void ApplyFlatDeviceFields(const YAML::Node& node, const std::string& backend,
                           const std::string& module,
                           hardware::DriverParams* params,
                           std::vector<std::string>* channels) {
    ApplyHardwareShorthand(node, backend, params);
    if (node["hardware"]) {
        ApplyHardwareShorthand(node["hardware"], backend, params);
    }

    ReadChannels(node, channels);
    ApplyPublisherShorthand(node["publisher"], channels, params);

    int fps = ReadInt(node, "fps");
    if (module == "CameraModule" || module == "PointCloudModule") {
        SetParamIfAbsent(params, "fps", fps);
        SetParamIfAbsent(params, "width", ReadInt(node, "width"));
        SetParamIfAbsent(params, "height", ReadInt(node, "height"));
        SetParamIfAbsent(params, "model", ReadString(node, "model"));
        SetParamIfAbsent(params, "stream", ReadString(node, "stream"));
        SetParamIfAbsent(params, "frame_id", ReadString(node, "frame_id"));
    } else {
        int rate = ReadInt(node, "rate");
        if (rate <= 0) {
            rate = fps;
        }
        SetParamIfAbsent(params, "publish_rate_hz", rate);
    }
}

struct DeviceKind {
    const char* module;
    const char* id_prefix;
    const char* default_backend;
};

bool IsDeviceEnabled(const YAML::Node& node) {
    if (ReadBool(node, "enable", false)) {
        return true;
    }
    // Legacy alias.
    return ReadBool(node, "attach_on_start", false);
}

Config::Sensor TypedDeviceFromYaml(const YAML::Node& node,
                                   const DeviceKind& kind,
                                   const std::string& config_search_root) {
    Config::Sensor out;
    out.module = kind.module;
    out.backend = ReadString(node, "backend");
    if (out.backend.empty()) {
        out.backend = kind.default_backend;
    }
    out.id = QualifySensorId(ReadString(node, "name"), kind.id_prefix);
    out.autostart = true;
    out.match = ReadMatch(node["match"]);
    ReadParamsMap(node["params"], &out.params);
    MergeParamsFile(config_search_root, ReadParamsFileField(node), &out.params);
    out.params.erase("params_file");
    ApplyFlatDeviceFields(node, out.backend, out.module, &out.params,
                          &out.channels);
    FinalizeSensor(&out);
    return out;
}

void AppendTypedList(const YAML::Node& devices, const DeviceKind& kind,
                     const std::string& config_search_root,
                     std::vector<Config::Sensor>* sensors) {
    if (!devices || !devices.IsSequence()) {
        return;
    }
    for (const auto& device : devices) {
        if (!IsDeviceEnabled(device)) {
            continue;
        }
        sensors->push_back(
            TypedDeviceFromYaml(device, kind, config_search_root));
    }
}

bool IsChildEnabled(const YAML::Node& node) {
    if (!node || !node.IsMap()) {
        return true;
    }
    if (node["enable"]) {
        return ReadBool(node, "enable", true);
    }
    if (node["attach_on_start"]) {
        return ReadBool(node, "attach_on_start", true);
    }
    return true;
}

bool IsFoldedCameraDevice(const YAML::Node& device) {
    return device["streams"] || device["point_clouds"] || device["imu"];
}

Config::Sensor CameraChildFromYaml(const YAML::Node& parent,
                                   const YAML::Node& child,
                                   const DeviceKind& kind,
                                   const std::string& resolved_name,
                                   const std::string& config_search_root) {
    Config::Sensor out;
    out.module = kind.module;
    out.backend = ReadString(child, "backend");
    if (out.backend.empty()) {
        out.backend = ReadString(parent, "backend");
    }
    if (out.backend.empty()) {
        out.backend = kind.default_backend;
    }

    out.id = QualifySensorId(resolved_name, kind.id_prefix);
    out.autostart = true;

    out.match = ReadMatch(parent["match"]);
    if (child["match"] && child["match"].IsMap()) {
        const DeviceMatch child_match = ReadMatch(child["match"]);
        if (!child_match.subsystem.empty()) {
            out.match.subsystem = child_match.subsystem;
        }
        if (!child_match.device.empty()) {
            out.match.device = child_match.device;
        }
        if (!child_match.vendor.empty()) {
            out.match.vendor = child_match.vendor;
        }
        if (!child_match.product.empty()) {
            out.match.product = child_match.product;
        }
        if (!child_match.serial.empty()) {
            out.match.serial = child_match.serial;
        }
    }

    ReadParamsMap(parent["params"], &out.params);
    OverlayParamsMap(child["params"], &out.params);

    std::string params_file = ReadParamsFileField(child);
    if (params_file.empty()) {
        params_file = ReadParamsFileField(parent);
    }
    MergeParamsFile(config_search_root, params_file, &out.params);
    out.params.erase("params_file");

    // Child flat fields win; parent fills gaps (width/height/fps/channel/...).
    ApplyFlatDeviceFields(child, out.backend, out.module, &out.params,
                          &out.channels);
    ApplyFlatDeviceFields(parent, out.backend, out.module, &out.params,
                          &out.channels);

    // Top-level frame_id on imu / children (not only CameraModule paths).
    SetParamIfAbsent(&out.params, "frame_id", ReadString(child, "frame_id"));
    SetParamIfAbsent(&out.params, "frame_id", ReadString(parent, "frame_id"));

    FinalizeSensor(&out);
    return out;
}

std::string QualifyChildLeafName(const std::string& device_name,
                                 const std::string& leaf) {
    if (leaf.empty()) {
        return device_name;
    }
    if (leaf.rfind(device_name + "_", 0) == 0 || leaf == device_name) {
        return leaf;
    }
    return device_name + "_" + leaf;
}

void ExpandFoldedCameraDevice(const YAML::Node& device,
                              const std::string& config_search_root,
                              std::vector<Config::Sensor>* sensors) {
    static constexpr DeviceKind kCamera{"CameraModule", "camera/", "realsense"};
    static constexpr DeviceKind kPointCloud{"PointCloudModule", "camera/",
                                            "realsense"};
    static constexpr DeviceKind kImu{"ImuModule", "imu/", "realsense"};

    const std::string device_name = ReadString(device, "name");
    if (device_name.empty()) {
        AINFO << "folded camera device missing name; skipped";
        return;
    }

    const YAML::Node streams = device["streams"];
    if (streams && streams.IsSequence()) {
        for (const auto& stream : streams) {
            if (!IsChildEnabled(stream)) {
                continue;
            }
            std::string leaf = ReadString(stream, "name");
            if (leaf.empty()) {
                leaf = ReadString(stream, "stream");
            }
            const std::string resolved =
                QualifyChildLeafName(device_name, leaf);
            sensors->push_back(CameraChildFromYaml(
                device, stream, kCamera, resolved, config_search_root));
        }
    }

    const YAML::Node clouds = device["point_clouds"];
    if (clouds && clouds.IsSequence()) {
        for (const auto& cloud : clouds) {
            if (!IsChildEnabled(cloud)) {
                continue;
            }
            std::string leaf = ReadString(cloud, "name");
            if (leaf.empty()) {
                leaf = "points";
            }
            const std::string resolved =
                QualifyChildLeafName(device_name, leaf);
            sensors->push_back(CameraChildFromYaml(
                device, cloud, kPointCloud, resolved, config_search_root));
        }
    }

    const YAML::Node imu = device["imu"];
    if (imu && imu.IsMap() && IsChildEnabled(imu)) {
        std::string leaf = ReadString(imu, "name");
        if (leaf.empty()) {
            leaf = "imu";
        }
        const std::string resolved = QualifyChildLeafName(device_name, leaf);
        sensors->push_back(CameraChildFromYaml(device, imu, kImu, resolved,
                                               config_search_root));
    }
}

void AppendCameraList(const YAML::Node& devices,
                      const std::string& config_search_root,
                      std::vector<Config::Sensor>* sensors) {
    static constexpr DeviceKind kCamera{"CameraModule", "camera/", "realsense"};
    if (!devices || !devices.IsSequence()) {
        return;
    }
    for (const auto& device : devices) {
        if (!IsDeviceEnabled(device)) {
            continue;
        }
        if (IsFoldedCameraDevice(device)) {
            ExpandFoldedCameraDevice(device, config_search_root, sensors);
        } else {
            sensors->push_back(
                TypedDeviceFromYaml(device, kCamera, config_search_root));
        }
    }
}

bool IsLidar3d(const YAML::Node& node) {
    std::string dim = ReadString(node, "dimension");
    if (dim.empty()) {
        dim = ReadString(node, "type");
    }
    for (char& c : dim) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return dim == "3d" || dim == "lidar3d" || dim == "pointcloud";
}

void AppendLidarList(const YAML::Node& devices,
                     const std::string& config_search_root,
                     std::vector<Config::Sensor>* sensors) {
    if (!devices || !devices.IsSequence()) {
        return;
    }
    static constexpr DeviceKind kLidar2d{"Lidar2dModule", "lidar/", "rplidar"};
    static constexpr DeviceKind kLidar3d{"Lidar3dModule", "lidar/", "velodyne"};
    for (const auto& device : devices) {
        if (!IsDeviceEnabled(device)) {
            continue;
        }
        const DeviceKind& kind = IsLidar3d(device) ? kLidar3d : kLidar2d;
        sensors->push_back(TypedDeviceFromYaml(device, kind, config_search_root));
    }
}

void AppendSensorGroups(const YAML::Node& groups,
                        const std::string& config_search_root,
                        std::vector<Config::Sensor>* sensors) {
    static constexpr DeviceKind kImu{"ImuModule", "imu/", "serial"};
    static constexpr DeviceKind kGps{"GpsModule", "gps/", "serial"};
    static constexpr DeviceKind kLidar2d{"Lidar2dModule", "lidar/", "rplidar"};
    static constexpr DeviceKind kLidar3d{"Lidar3dModule", "lidar/", "velodyne"};
    static constexpr DeviceKind kRange{"RangeModule", "range/", "serial"};
    static constexpr DeviceKind kPointCloud{"PointCloudModule", "camera/",
                                            "realsense"};
    static constexpr DeviceKind kRadar{"RadarModule", "radar/", "conti"};
    static constexpr DeviceKind kMicrophone{"MicrophoneModule", "mic/",
                                            "respeaker"};

    AppendTypedList(groups["lidar_2d"], kLidar2d, config_search_root, sensors);
    AppendTypedList(groups["lidar_3d"], kLidar3d, config_search_root, sensors);
    AppendLidarList(groups["lidar"], config_search_root, sensors);
    AppendTypedList(groups["point_cloud"], kPointCloud, config_search_root,
                    sensors);
    AppendTypedList(groups["imu"], kImu, config_search_root, sensors);
    AppendTypedList(groups["imu_devices"], kImu, config_search_root, sensors);
    AppendTypedList(groups["gps"], kGps, config_search_root, sensors);
    AppendTypedList(groups["gps_devices"], kGps, config_search_root, sensors);
    AppendCameraList(groups["camera"], config_search_root, sensors);
    AppendTypedList(groups["range"], kRange, config_search_root, sensors);
    AppendTypedList(groups["radar"], kRadar, config_search_root, sensors);
    AppendTypedList(groups["microphone"], kMicrophone, config_search_root,
                    sensors);
}

Config::Sensor SensorFromYaml(const YAML::Node& node,
                              const std::string& config_search_root) {
    if (!IsDeviceEnabled(node)) {
        return {};
    }
    Config::Sensor out;
    out.module = ReadString(node, "module");
    out.library = ReadString(node, "library");
    out.id = ReadString(node, "sensor_id");
    out.backend = ReadString(node, "backend");
    out.autostart = true;
    ReadChannels(node, &out.channels);
    out.match = ReadMatch(node["match"]);
    ReadParamsMap(node["params"], &out.params);
    MergeParamsFile(config_search_root, ReadParamsFileField(node), &out.params);
    out.params.erase("params_file");

    SetParamIfAbsent(&out.params, "device", ReadString(node, "device"));
    SetParamIfAbsent(&out.params, "baud", ReadInt(node, "baud"));
    SetParamIfAbsent(&out.params, "interface", ReadString(node, "interface"));
    SetParamIfAbsent(&out.params, "model", ReadString(node, "model"));
    SetParamIfAbsent(&out.params, "stream", ReadString(node, "stream"));
    SetParamIfAbsent(&out.params, "frame_id", ReadString(node, "frame_id"));
    SetParamIfAbsent(&out.params, "width", ReadInt(node, "width"));
    SetParamIfAbsent(&out.params, "height", ReadInt(node, "height"));
    SetParamIfAbsent(&out.params, "fps", ReadInt(node, "fps"));
    SetParamIfAbsent(&out.params, "accel_can_id",
                     ReadString(node, "accel_can_id"));
    SetParamIfAbsent(&out.params, "gyro_can_id",
                     ReadString(node, "gyro_can_id"));
    SetParamIfAbsent(&out.params, "can_id", ReadString(node, "can_id"));
    SetParamIfAbsent(&out.params, "accel_scale",
                     ReadString(node, "accel_scale"));
    SetParamIfAbsent(&out.params, "gyro_scale", ReadString(node, "gyro_scale"));

    FinalizeSensor(&out);
    return out;
}

}  // namespace

void ParseSensorsConfig(const YAML::Node& root,
                        const std::string& config_search_root,
                        std::vector<Config::Sensor>* sensors) {
    if (sensors == nullptr) {
        return;
    }
    const YAML::Node sensors_node = root["sensors"];
    if (sensors_node && sensors_node.IsMap()) {
        AppendSensorGroups(sensors_node, config_search_root, sensors);
    } else {
        AppendSensorGroups(root, config_search_root, sensors);
    }
    if (sensors_node && sensors_node.IsSequence()) {
        sensors->reserve(sensors->size() +
                         static_cast<std::size_t>(sensors_node.size()));
        for (const auto& sensor_node : sensors_node) {
            Config::Sensor sensor =
                SensorFromYaml(sensor_node, config_search_root);
            if (sensor.id.empty()) {
                continue;
            }
            sensors->push_back(std::move(sensor));
        }
    }
}

}  // namespace config_detail
}  // namespace autodriver
