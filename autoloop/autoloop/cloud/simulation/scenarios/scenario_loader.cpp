/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file scenario_loader.cpp
 * @brief Deterministic simulation scenario loader and validator.
 */

#include "cloud/simulation/scenarios/scenario_loader.hpp"

#include <sstream>

#include "common/base/json_util.hpp"
#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {

common::Status ScenarioLoader::Init() {
    ok_ = true;
    return common::Status::OK();
}

common::Status ScenarioLoader::Add(const SimScenario& scenario) {
    if (scenario.scene_id.empty() || scenario.seed.empty()) {
        return common::Status::Error("missing scene_id or seed");
    }
    scenarios_.push_back(scenario);
    ok_ = true;
    return common::Status::OK();
}

common::Status ScenarioLoader::LoadJsonl(const std::string& path) {
    std::string content;
    if (!common::ReadFile(path, &content)) {
        return common::Status::Error("read scenarios");
    }
    scenarios_.clear();
    std::istringstream in(content);
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        SimScenario s;
        if (!common::JsonGetString(line, "scene_id", &s.scene_id) ||
            !common::JsonGetString(line, "seed", &s.seed)) {
            continue;
        }
        common::JsonGetString(line, "map_id", &s.map_id);
        common::JsonGetString(line, "episode_path", &s.episode_path);
        auto st = Add(s);
        if (!st.ok()) {
            return st;
        }
    }
    ok_ = true;
    return common::Status::OK();
}

}  // namespace cloud
}  // namespace autoloop
