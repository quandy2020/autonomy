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

#pragma once

/**
 * @file scenario_loader.hpp
 * @brief Deterministic simulation scenario loader and validator.
 */

#include <string>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

struct SimScenario {
    std::string scene_id;
    std::string map_id;
    std::string seed;
    std::string episode_path;
};

class ScenarioLoader {
public:
    common::Status Init();
    common::Status LoadJsonl(const std::string& path);
    common::Status Add(const SimScenario& scenario);
    const std::vector<SimScenario>& Scenarios() const { return scenarios_; }
    bool ok() const { return ok_; }

private:
    bool ok_{false};
    std::vector<SimScenario> scenarios_;
};

}  // namespace cloud
}  // namespace autoloop
