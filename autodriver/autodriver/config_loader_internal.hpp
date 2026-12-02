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
 * @file config_loader_internal.hpp
 * @brief Internal shared YAML parsing helpers for config_loader*.cpp.
 */

#pragma once

#include <string>
#include <vector>

#include "autodriver/config.hpp"
#include "autodriver/driver_params.hpp"
#include "autodriver/yaml.hpp"

namespace autodriver {
namespace config_detail {

std::string ScalarToString(const YAML::Node& node);
std::string ReadString(const YAML::Node& node, const char* key);
int ReadInt(const YAML::Node& node, const char* key, int default_value = 0);
bool ReadBool(const YAML::Node& node, const char* key, bool default_value);
double ReadDouble(const YAML::Node& node, const char* key,
                  double default_value);
float ReadFloat(const YAML::Node& node, const char* key, float default_value);

void SetParamIfAbsent(hardware::DriverParams* params, const std::string& key,
                      const std::string& value);
void SetParamIfAbsent(hardware::DriverParams* params, const std::string& key,
                      int value);

void ReadParamsMap(const YAML::Node& node, hardware::DriverParams* params);
void OverlayParamsMap(const YAML::Node& node, hardware::DriverParams* params);
std::string ReadParamsFileField(const YAML::Node& node);
void MergeParamsFile(const std::string& config_search_root,
                     const std::string& params_file,
                     hardware::DriverParams* params);

void ApplyHardwareShorthand(const YAML::Node& hardware,
                            const std::string& backend,
                            hardware::DriverParams* params);

std::string ResolveConfigPath(const std::string& configuration_directory,
                              const std::string& config_basename);

// Domain-specific section parsers (implemented in sibling translation units).
void ParseSensorsConfig(const YAML::Node& root,
                        const std::string& config_search_root,
                        std::vector<Config::Sensor>* sensors);
void ParseChassisConfig(const YAML::Node& ch,
                        const std::string& config_search_root,
                        Config::Chassis* out);
void ParseJoyConfig(const YAML::Node& jy, Config::Joy* out);

}  // namespace config_detail
}  // namespace autodriver
