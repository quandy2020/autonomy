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
 * @file monitor_bridge.cpp
 * @brief Diagnostic alert bridge operating natively on automsgs DiagnosticStatus/DiagnosticArray.
 */

#include "cloud/diagnostics/monitor_bridge/monitor_bridge.hpp"

namespace autoloop {
namespace cloud {

common::Status MonitorBridge::Init() {
    std::lock_guard<std::mutex> lock(mu_);
    ok_ = true;
    return common::Status::OK();
}

void MonitorBridge::Emit(
    const automsgs::msgs::diagnostic_msgs::DiagnosticStatus& status) {
    std::lock_guard<std::mutex> lock(mu_);
    alerts_.push_back(status);
    constexpr size_t kMaxAlerts = 1024;
    while (alerts_.size() > kMaxAlerts) {
        alerts_.pop_front();
    }
    ok_ = true;
}

bool MonitorBridge::HasCriticalAlert() const {
    std::lock_guard<std::mutex> lock(mu_);
    for (const auto& a : alerts_) {
        if (a.level() ==
            automsgs::msgs::diagnostic_msgs::DiagnosticStatus::ERROR) {
            return true;
        }
    }
    return false;
}

automsgs::msgs::diagnostic_msgs::DiagnosticArray MonitorBridge::Snapshot()
    const {
    std::lock_guard<std::mutex> lock(mu_);
    automsgs::msgs::diagnostic_msgs::DiagnosticArray arr;
    for (const auto& a : alerts_) {
        *arr.add_status() = a;
    }
    return arr;
}

void MonitorBridge::Clear() {
    std::lock_guard<std::mutex> lock(mu_);
    alerts_.clear();
}

}  // namespace cloud
}  // namespace autoloop
