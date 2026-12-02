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
 * @file backend_plugin_loader.hpp
 * @brief On-demand dlopen loader for optional vendor backend plugin .so files.
 */

#pragma once

#include <string>

namespace autodriver {

/**
 * @brief Returns the plugin shared library filename for a known vendor backend,
 *        or empty string when the backend is built into libautodriver.so.
 * @param[in] backend Backend name (e.g. "hesai", "orbbec", "realsense").
 * @return Plugin library basename (e.g. "libautodriver_hesai.so"), or empty.
 */
std::string BackendPluginLibraryName(const std::string& backend);

/**
 * @brief Ensures the optional vendor plugin .so for @p backend is loaded into
 *        the current process so its static backend registrations are active.
 *
 * Safe to call concurrently and repeatedly; each plugin library is loaded at
 * most once and kept resident for the process lifetime.
 *
 * @param[in] backend Backend name from YAML config (case-insensitive).
 * @param[in] plugin_dir Optional explicit directory from YAML `plugin_dir`.
 * @return True if no external plugin is needed or the plugin loaded (or was
 *         already loaded); false if the plugin could not be opened.
 */
bool EnsureBackendPluginLoaded(const std::string& backend,
                               const std::string& plugin_dir = {});

}  // namespace autodriver
