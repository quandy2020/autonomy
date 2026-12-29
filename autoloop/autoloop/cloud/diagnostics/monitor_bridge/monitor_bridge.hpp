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
 * @file monitor_bridge.hpp
 * @brief Diagnostic alert bridge with bounded history and critical-alert tracking.
 */

#include <cstddef>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

enum class AlertSeverity {
    kInfo = 0,
    kWarn = 1,
    kCritical = 2,
};

struct DiagnosticAlert {
    AlertSeverity severity{AlertSeverity::kInfo};
    std::string source;
    std::string episode_id;
    std::string message;
};

class MonitorBridge {
public:
    common::Status Init();

    void Emit(const DiagnosticAlert& alert);
    bool HasCriticalAlert() const;
    std::vector<DiagnosticAlert> Alerts() const;
    void Clear();
    bool ok() const { return ok_; }

private:
    bool ok_{false};
    mutable std::mutex mu_;
    std::deque<DiagnosticAlert> alerts_;
};

}  // namespace cloud
}  // namespace autoloop
