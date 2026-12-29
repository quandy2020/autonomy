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
 * @file bt_attribution.cpp
 * @brief L3: attribute failure to the last FAILURE BT transition.
 */

#include "robot/recorder/bt_attribution.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>

namespace autoloop {
namespace robot {
namespace recorder {
namespace {

bool ContainsIgnoreCase(const std::string& haystack, const std::string& needle) {
    if (needle.empty() || haystack.size() < needle.size()) {
        return false;
    }
    auto it = std::search(haystack.begin(), haystack.end(), needle.begin(),
                          needle.end(), [](char a, char b) {
                              return std::tolower(static_cast<unsigned char>(a)) ==
                                     std::tolower(static_cast<unsigned char>(b));
                          });
    return it != haystack.end();
}

bool IsContainerNode(const std::string& name) {
    return ContainsIgnoreCase(name, "NavigateTo") ||
           ContainsIgnoreCase(name, "NavigateThrough") ||
           ContainsIgnoreCase(name, "Sequence") ||
           ContainsIgnoreCase(name, "Fallback") ||
           ContainsIgnoreCase(name, "RecoveryNode") ||
           ContainsIgnoreCase(name, "RoundRobin") ||
           ContainsIgnoreCase(name, "Parallel");
}

proto::BtFailure MakeBtFailure(const BtTransition& t) {
    proto::BtFailure fail;
    fail.set_node_name(t.node_name);
    fail.set_previous_status(t.previous);
    fail.set_current_status(t.current);
    *fail.mutable_clock() = t.clock;
    fail.set_condition(t.previous == "RUNNING" ? "post" : "pre");
    return fail;
}

}  // namespace

std::optional<proto::BtFailure> AttributeBtFailure(
    const std::vector<BtTransition>& transitions) {
    const BtTransition* last_failure = nullptr;
    for (auto it = transitions.rbegin(); it != transitions.rend(); ++it) {
        if (it->current != "FAILURE") {
            continue;
        }
        if (last_failure == nullptr) {
            last_failure = &(*it);
            if (!IsContainerNode(last_failure->node_name)) {
                return MakeBtFailure(*last_failure);
            }
            continue;
        }
        // Unwind failure bubbling from container/root to the triggering leaf
        // within a 500 ms propagation window.
        constexpr int64_t kBubbleWindowNs = 500'000'000;
        const int64_t dt = std::llabs(last_failure->clock.monotonic_ns() -
                                      it->clock.monotonic_ns());
        if (dt <= kBubbleWindowNs && !IsContainerNode(it->node_name)) {
            return MakeBtFailure(*it);
        }
    }
    if (last_failure != nullptr) {
        return MakeBtFailure(*last_failure);
    }
    return std::nullopt;
}

}  // namespace recorder
}  // namespace robot
}  // namespace autoloop
