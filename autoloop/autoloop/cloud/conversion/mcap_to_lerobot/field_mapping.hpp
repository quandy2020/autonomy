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
 * @file field_mapping.hpp
 * @brief Channel-to-LeRobot feature mapping table.
 */

#include <map>
#include <string>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

class FieldMapping {
public:
    common::Status Init();

    void LoadDefaultNavigation();
    void MapChannel(const std::string& channel, const std::string& feature);
    std::string Resolve(const std::string& channel) const;
    const std::map<std::string, std::string>& Mappings() const { return map_; }

    bool ok() const { return ok_; }

private:
    bool ok_{false};
    std::map<std::string, std::string> map_;
};

}  // namespace cloud
}  // namespace autoloop
