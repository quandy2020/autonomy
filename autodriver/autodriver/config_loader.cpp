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
 * @file config_loader.cpp
 * @brief YAML config path resolution, shared scalar helpers, and LoadConfig.
 */

#include "autodriver/config_loader.hpp"

#include <cstdint>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "autodriver/common/environment.hpp"
#include "autodriver/conf/conf.hpp"
#include "autodriver/config_loader_internal.hpp"
#include "autolink/common/file.hpp"
#include "autolink/common/log.hpp"
#include "autolink/time/duration.hpp"

namespace autodriver {
namespace config_detail {

using autolink::common::DirectoryExists;
using autolink::common::GetAbsolutePath;
using autolink::common::PathExists;

std::string ScalarToString(const YAML::Node& node) {
    if (!node || node.IsNull() || !node.IsScalar()) {
        return {};
    }
    try {
        return node.as<std::string>();
    } catch (const YAML::Exception&) {
    }
    try {
        return std::to_string(node.as<int>());
    } catch (const YAML::Exception&) {
    }
    try {
        return std::to_string(node.as<double>());
    } catch (const YAML::Exception&) {
    }
    try {
        return node.as<bool>() ? "true" : "false";
    } catch (const YAML::Exception&) {
    }
    return {};
}

std::string ReadString(const YAML::Node& node, const char* key) {
    return ScalarToString(node[key]);
}

int ReadInt(const YAML::Node& node, const char* key, int default_value) {
    const YAML::Node value = node[key];
    if (!value || value.IsNull()) {
        return default_value;
    }
    if (value.IsScalar()) {
        try {
            return value.as<int>();
        } catch (const YAML::Exception&) {
            return default_value;
        }
    }
    return default_value;
}

bool ReadBool(const YAML::Node& node, const char* key, bool default_value) {
    const YAML::Node value = node[key];
    if (!value || value.IsNull()) {
        return default_value;
    }
    try {
        return value.as<bool>();
    } catch (const YAML::Exception&) {
        return default_value;
    }
}

double ReadDouble(const YAML::Node& node, const char* key,
                  double default_value) {
    const YAML::Node value = node[key];
    if (!value || value.IsNull() || !value.IsScalar()) {
        return default_value;
    }
    try {
        return value.as<double>();
    } catch (const YAML::Exception&) {
        return default_value;
    }
}

float ReadFloat(const YAML::Node& node, const char* key, float default_value) {
    const YAML::Node value = node[key];
    if (!value || value.IsNull() || !value.IsScalar()) {
        return default_value;
    }
    try {
        return value.as<float>();
    } catch (const YAML::Exception&) {
        return default_value;
    }
}

void SetParamIfAbsent(hardware::DriverParams* params, const std::string& key,
                      const std::string& value) {
    if (value.empty() || params->count(key) != 0) {
        return;
    }
    (*params)[key] = value;
}

void SetParamIfAbsent(hardware::DriverParams* params, const std::string& key,
                      int value) {
    if (value <= 0 || params->count(key) != 0) {
        return;
    }
    (*params)[key] = std::to_string(value);
}

void ReadParamsMap(const YAML::Node& node, hardware::DriverParams* params) {
    if (!node || !node.IsMap() || params == nullptr) {
        return;
    }
    for (const auto& entry : node) {
        params->emplace(ScalarToString(entry.first),
                        ScalarToString(entry.second));
    }
}

void OverlayParamsMap(const YAML::Node& node, hardware::DriverParams* params) {
    if (!node || !node.IsMap() || params == nullptr) {
        return;
    }
    for (const auto& entry : node) {
        (*params)[ScalarToString(entry.first)] = ScalarToString(entry.second);
    }
}

std::string ReadParamsFileField(const YAML::Node& node) {
    if (!node || !node.IsMap()) {
        return {};
    }
    std::string params_file = ReadString(node, "params_file");
    if (!params_file.empty()) {
        return params_file;
    }
    const YAML::Node params = node["params"];
    if (params && params.IsMap()) {
        return ReadString(params, "params_file");
    }
    return {};
}

void MergeParamsFile(const std::string& config_search_root,
                     const std::string& params_file,
                     hardware::DriverParams* params) {
    if (params_file.empty() || params == nullptr) {
        return;
    }
    const std::string path =
        ResolveConfigPath(config_search_root, params_file);
    if (!PathExists(path)) {
        AINFO << "params_file not found: " << params_file << " (" << path
              << ")";
        return;
    }
    try {
        const YAML::Node root = YAML::LoadFile(path);
        if (!root) {
            return;
        }
        hardware::DriverParams file_params;
        if (root.IsMap() && root["params"] && root["params"].IsMap()) {
            ReadParamsMap(root["params"], &file_params);
        } else if (root.IsMap() && !root["sensors"]) {
            ReadParamsMap(root, &file_params);
        } else {
            AINFO << "params_file ignored (expected flat map or params:): "
                  << path;
            return;
        }
        for (const auto& entry : file_params) {
            if (params->count(entry.first) == 0) {
                (*params)[entry.first] = entry.second;
            }
        }
    } catch (const YAML::Exception& ex) {
        AINFO << "failed to load params_file " << path << ": " << ex.what();
    }
}

void ApplyHardwareShorthand(const YAML::Node& hardware,
                            const std::string& backend,
                            hardware::DriverParams* params) {
    if (!hardware) {
        return;
    }
    if (backend == "serial" || backend.empty() || backend == "rplidar" ||
        backend == "slamtec" || backend == "jetauto" ||
        backend == "hiwonder") {
        std::string port = ReadString(hardware, "port");
        if (port.empty()) {
            port = ReadString(hardware, "device");
        }
        SetParamIfAbsent(params, "device", port);
        int baud = ReadInt(hardware, "baudrate");
        if (baud <= 0) {
            baud = ReadInt(hardware, "baud");
        }
        SetParamIfAbsent(params, "baud", baud);
        if (backend == "rplidar" || backend == "slamtec") {
            SetParamIfAbsent(params, "model", ReadString(hardware, "model"));
            SetParamIfAbsent(params, "frame_id",
                             ReadString(hardware, "frame_id"));
        }
        return;
    }
    if (backend == "can") {
        SetParamIfAbsent(params, "interface", ReadString(hardware, "interface"));
        SetParamIfAbsent(params, "accel_can_id",
                         ReadString(hardware, "accel_can_id"));
        SetParamIfAbsent(params, "gyro_can_id",
                         ReadString(hardware, "gyro_can_id"));
        SetParamIfAbsent(params, "can_id", ReadString(hardware, "can_id"));
        SetParamIfAbsent(params, "accel_scale",
                         ReadString(hardware, "accel_scale"));
        SetParamIfAbsent(params, "gyro_scale",
                         ReadString(hardware, "gyro_scale"));
        return;
    }
    if (backend == "realsense") {
        SetParamIfAbsent(params, "model", ReadString(hardware, "model"));
        SetParamIfAbsent(params, "stream", ReadString(hardware, "stream"));
        SetParamIfAbsent(params, "width", ReadInt(hardware, "width"));
        SetParamIfAbsent(params, "height", ReadInt(hardware, "height"));
        SetParamIfAbsent(params, "fps", ReadInt(hardware, "fps"));
    }
}

namespace {

std::string ResolveDirectoryConfig(const std::string& dir) {
    if (!DirectoryExists(dir)) {
        return {};
    }
    namespace fs = std::filesystem;
    const fs::path preferred = fs::path(dir) / "autodriver.yaml";
    if (fs::is_regular_file(preferred)) {
        return preferred.string();
    }
    std::vector<fs::path> yamls;
    std::error_code ec;
    for (const auto& entry : fs::directory_iterator(dir, ec)) {
        if (ec || !entry.is_regular_file()) {
            continue;
        }
        const auto ext = entry.path().extension().string();
        if (ext == ".yaml" || ext == ".yml") {
            yamls.push_back(entry.path());
        }
    }
    if (yamls.size() == 1) {
        return yamls.front().string();
    }
    if (yamls.size() > 1) {
        AINFO << "config directory has multiple YAML files, prefer "
                 "autodriver.yaml or pass an explicit file under: "
              << dir;
    }
    return {};
}

std::string NormalizeConfigBasename(std::string basename) {
    if (basename.size() >= 2 && basename[0] == '.' && basename[1] == '/') {
        basename.erase(0, 2);
    }
    constexpr const char kConfigPrefix[] = "config/";
    if (basename.rfind(kConfigPrefix, 0) == 0) {
        basename.erase(0, sizeof(kConfigPrefix) - 1);
    }
    // Vendor shorthand: "orbbec" -> "camera/orbbec"
    if (basename.find('/') == std::string::npos &&
        basename.find('.') == std::string::npos) {
        basename = std::string("camera/") + basename;
    }
    return basename;
}

}  // namespace

std::string ResolveConfigPath(const std::string& configuration_directory,
                              const std::string& config_basename) {
    std::string basename = config_basename.empty() ? kDefaultConfigBasename
                                                   : config_basename;
    if (!basename.empty() && basename.front() == '/') {
        if (DirectoryExists(basename)) {
            const std::string from_dir = ResolveDirectoryConfig(basename);
            if (!from_dir.empty()) {
                return from_dir;
            }
        }
        return basename;
    }

    basename = NormalizeConfigBasename(std::move(basename));

    std::string root = configuration_directory.empty()
                           ? common::WorkRoot()
                           : configuration_directory;
    while (!root.empty() && (root.back() == '/' || root.back() == '\\')) {
        root.pop_back();
    }

    auto try_candidate = [](const std::string& candidate) -> std::string {
        if (candidate.empty()) {
            return {};
        }
        if (DirectoryExists(candidate)) {
            return ResolveDirectoryConfig(candidate);
        }
        if (PathExists(candidate)) {
            return candidate;
        }
        return {};
    };

    // Prefer package root/config/<basename>. Also accept --config-dir pointing
    // directly at the config/ folder (common when copying help examples).
    const bool root_is_config_dir =
        root.size() >= 7 &&
        (root.compare(root.size() - 7, 7, "/config") == 0 || root == "config");
    const std::string under_config = GetAbsolutePath(root, "config/" + basename);
    const std::string under_root = GetAbsolutePath(root, basename);
    if (std::string hit = try_candidate(
            root_is_config_dir ? under_root : under_config);
        !hit.empty()) {
        AINFO << "config_path: " << hit;
        return hit;
    }
    if (!root_is_config_dir) {
        if (std::string hit = try_candidate(under_root); !hit.empty()) {
            AINFO << "config_path: " << hit;
            return hit;
        }
    } else {
        if (std::string hit = try_candidate(under_config); !hit.empty()) {
            AINFO << "config_path: " << hit;
            return hit;
        }
    }

    const std::string install_relative = GetAbsolutePath(
        conf::kDefaultDistributionHome, "share/autodriver/config/" + basename);
    if (std::string hit = try_candidate(install_relative); !hit.empty()) {
        AINFO << "config_path: " << hit << " (install-tree fallback)";
        return hit;
    }

    const std::string preferred =
        root_is_config_dir ? under_root : under_config;
    AINFO << "config_path: " << preferred;
    return preferred;
}

}  // namespace config_detail

namespace {

Config FromYaml(const YAML::Node& root,
                const std::string& config_search_root) {
    using namespace config_detail;

    Config config;
    const std::string node_name = ReadString(root, "node_name");
    if (!node_name.empty()) {
        config.node_name = node_name;
    }
    config.plugins = ReadString(root, "plugin_dir");

    if (root["hotplug"]) {
        config.hotplug.udev =
            ReadBool(root["hotplug"], "enable_udev", config.hotplug.udev);
    }

    if (root["alignment"]) {
        const YAML::Node alignment = root["alignment"];
        config.alignment.enable =
            ReadBool(alignment, "enable", config.alignment.enable);
        config.alignment.publish_raw =
            ReadBool(alignment, "publish_raw", config.alignment.publish_raw);
        config.alignment.publish_aligned = ReadBool(
            alignment, "publish_aligned", config.alignment.publish_aligned);
        const int alignment_window_ms =
            ReadInt(alignment, "alignment_window_ms");
        if (alignment_window_ms > 0) {
            config.alignment.options.alignment_window = autolink::Duration(
                static_cast<int64_t>(alignment_window_ms) * 1'000'000);
        }
        const int publish_period_ms = ReadInt(alignment, "publish_period_ms");
        if (publish_period_ms > 0) {
            config.alignment.options.publish_period = autolink::Duration(
                static_cast<int64_t>(publish_period_ms) * 1'000'000);
        }
        const int buffer_capacity = ReadInt(alignment, "buffer_capacity");
        if (buffer_capacity > 0) {
            config.alignment.options.buffer_capacity =
                static_cast<std::size_t>(buffer_capacity);
        }
    }

    if (root["compensator"]) {
        config.compensator.pose_channel =
            ReadString(root["compensator"], "pose_channel");
    }

    if (root["chassis"]) {
        ParseChassisConfig(root["chassis"], config_search_root,
                           &config.chassis);
    }

    if (root["joy"]) {
        ParseJoyConfig(root["joy"], &config.joy);
    }

    ParseSensorsConfig(root, config_search_root, &config.sensors);
    if (config.sensors.empty()) {
        AINFO << "autodriver config: no enabled sensors";
    }
    return config;
}

Config LoadFromPath(const std::string& path,
                    const std::string& configuration_directory) {
    try {
        return FromYaml(YAML::LoadFile(path), configuration_directory);
    } catch (const YAML::Exception& ex) {
        throw std::runtime_error("failed to load autodriver config: " + path +
                                 " (" + ex.what() +
                                 "; optional override: export "
                                 "AUTODRIVER_PATH=<config parent>)");
    }
}

}  // namespace

Config LoadConfig() { return LoadConfig(kDefaultConfigBasename); }

Config LoadConfig(const std::string& config_basename) {
    return LoadConfig({}, config_basename);
}

Config LoadConfig(const std::string& configuration_directory,
                  const std::string& config_basename) {
    return LoadFromPath(
        config_detail::ResolveConfigPath(configuration_directory,
                                         config_basename),
        configuration_directory);
}

}  // namespace autodriver
