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
 * @brief Diagnostic alert bridge operating natively on automsgs::msgs::diagnostic_msgs::DiagnosticStatus
 *        and DiagnosticArray.
 */

#include <cstddef>
#include <deque>
#include <mutex>
#include <string>

#include "automsgs/msgs/diagnostic_msgs/diagnostic_array.pb.h"
#include "automsgs/msgs/diagnostic_msgs/diagnostic_status.pb.h"
#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

class MonitorBridge {
public:
    common::Status Init();

    void Emit(const automsgs::msgs::diagnostic_msgs::DiagnosticStatus& status);
    bool HasCriticalAlert() const;
    automsgs::msgs::diagnostic_msgs::DiagnosticArray Snapshot() const;
    void Clear();
    bool ok() const { return ok_; }

private:
    bool ok_{false};
    mutable std::mutex mu_;
    std::deque<automsgs::msgs::diagnostic_msgs::DiagnosticStatus> alerts_;
};

}  // namespace cloud
}  // namespace autoloop
