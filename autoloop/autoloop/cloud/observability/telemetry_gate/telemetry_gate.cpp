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
 * @file telemetry_gate.cpp
 * @brief Online fleet telemetry health gate.
 */

#include "cloud/observability/telemetry_gate/telemetry_gate.hpp"

#include <cmath>

namespace autoloop {
namespace cloud {

common::Status TelemetryGate::Init() {
    ok_ = true;
    return common::Status::OK();
}

TelemetryGateDecision TelemetryGate::Evaluate(
    const FleetTelemetrySnapshot& snapshot,
    const TelemetryThresholds& thresholds) const {
    TelemetryGateDecision d;
    if (!std::isfinite(snapshot.drop_rate) ||
        !std::isfinite(snapshot.error_rate) ||
        !std::isfinite(snapshot.p95_latency_sec)) {
        d.healthy = false;
        d.reason = "non_finite_metric;";
        return d;
    }
    if (snapshot.drop_rate > thresholds.max_drop_rate) {
        d.reason += "drop_rate;";
    }
    if (snapshot.error_rate > thresholds.max_error_rate) {
        d.reason += "error_rate;";
    }
    if (snapshot.p95_latency_sec > thresholds.max_p95_latency_sec) {
        d.reason += "p95_latency;";
    }
    if (snapshot.buffer_overflows > thresholds.max_buffer_overflows) {
        d.reason += "buffer_overflow;";
    }
    d.healthy = d.reason.empty();
    return d;
}

}  // namespace cloud
}  // namespace autoloop
