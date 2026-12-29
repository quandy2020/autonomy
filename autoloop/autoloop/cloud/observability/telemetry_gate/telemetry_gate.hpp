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
 * @file telemetry_gate.hpp
 * @brief Online fleet telemetry health gate.
 */

#include <cstdint>
#include <string>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

struct FleetTelemetrySnapshot {
    double drop_rate{0.0};
    double error_rate{0.0};
    double p95_latency_sec{0.0};
    uint64_t buffer_overflows{0};
};

struct TelemetryThresholds {
    double max_drop_rate{0.01};
    double max_error_rate{0.01};
    double max_p95_latency_sec{1.0};
    uint64_t max_buffer_overflows{0};
};

struct TelemetryGateDecision {
    bool healthy{false};
    std::string reason;
};

class TelemetryGate {
public:
    common::Status Init();

    TelemetryGateDecision Evaluate(
        const FleetTelemetrySnapshot& snapshot,
        const TelemetryThresholds& thresholds = {}) const;

    bool ok() const { return ok_; }

private:
    bool ok_{false};
};

}  // namespace cloud
}  // namespace autoloop
