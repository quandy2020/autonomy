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
 * @file field_mapping.cpp
 * @brief Channel-to-LeRobot feature mapping table.
 */

#include "cloud/conversion/mcap_to_lerobot/field_mapping.hpp"

namespace autoloop {
namespace cloud {

common::Status FieldMapping::Init() {
    if (map_.empty()) {
        LoadDefaultNavigation();
    }
    ok_ = true;
    return common::Status::OK();
}

void FieldMapping::LoadDefaultNavigation() {
    map_["/odom"] = "observation.state";
    map_["/cmd_vel"] = "action";
    map_["/camera/image_raw"] = "observation.images.front";
    map_["/scan"] = "observation.lidar";
    map_["/imu"] = "observation.imu";
    map_["/plan"] = "observation.plan";
}

void FieldMapping::MapChannel(const std::string& channel,
                              const std::string& feature) {
    if (!channel.empty() && !feature.empty()) {
        map_[channel] = feature;
    }
}

std::string FieldMapping::Resolve(const std::string& channel) const {
    auto it = map_.find(channel);
    if (it != map_.end()) {
        return it->second;
    }
    return {};
}

}  // namespace cloud
}  // namespace autoloop
