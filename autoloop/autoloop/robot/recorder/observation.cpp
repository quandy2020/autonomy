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
 * @file observation.cpp
 * @brief Accept observations bound to evidence_node_id; JSONL append.
 */

#include "robot/recorder/observation.hpp"

#include <algorithm>
#include <cctype>
#include <fstream>

#include "nlohmann/json.hpp"

namespace autoloop {
namespace robot {
namespace recorder {
namespace {

bool HasNonWhitespace(const std::string& s) {
    return std::any_of(s.begin(), s.end(), [](unsigned char c) {
        return !std::isspace(c);
    });
}

}  // namespace

bool AcceptObservation(const proto::Observation& observation) {
    if (!HasNonWhitespace(observation.description())) {
        return false;
    }
    for (const auto& id : observation.evidence_node_ids()) {
        if (HasNonWhitespace(id)) {
            return true;
        }
    }
    return false;
}

bool AppendObservationJsonl(const std::string& path,
                            const proto::Observation& observation) {
    if (!AcceptObservation(observation)) {
        return false;
    }
    nlohmann::json ids = nlohmann::json::array();
    for (const auto& id : observation.evidence_node_ids()) {
        if (HasNonWhitespace(id)) {
            ids.push_back(id);
        }
    }
    nlohmann::json j = {{"observation_id", observation.observation_id()},
                        {"description", observation.description()},
                        {"bt_node", observation.bt_node()},
                        {"start_monotonic_ns", observation.start_monotonic_ns()},
                        {"end_monotonic_ns", observation.end_monotonic_ns()},
                        {"evidence_node_ids", ids}};
    std::ofstream out(path, std::ios::app);
    if (!out) {
        return false;
    }
    out << j.dump() << '\n';
    return static_cast<bool>(out);
}

}  // namespace recorder
}  // namespace robot
}  // namespace autoloop
