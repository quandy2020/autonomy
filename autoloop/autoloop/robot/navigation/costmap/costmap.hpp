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
 * @file costmap.hpp
 * @brief L0 2D occupancy & Euclidean inflation costmap with O(1) cell access.
 */

#include <cstdint>
#include <vector>

#include "automsgs/msgs/nav_msgs/costmap.pb.h"
#include "common/base/status.hpp"

namespace autoloop {
namespace robot {

class Costmap {
public:
    static constexpr uint8_t kFree = 0;
    static constexpr uint8_t kInscribed = 253;
    static constexpr uint8_t kLethal = 254;
    static constexpr uint8_t kUnknown = 255;

    common::Status Init();
    common::Status Init(int width, int height, double resolution_m,
                        double origin_x = 0.0, double origin_y = 0.0);

    bool WorldToGrid(double wx, double wy, int* gx, int* gy) const;
    void GridToWorld(int gx, int gy, double* wx, double* wy) const;

    void Clear();
    bool SetCost(int gx, int gy, uint8_t cost);
    bool MarkObstacleWorld(double wx, double wy);
    uint8_t GetCost(int gx, int gy) const;
    bool IsLethal(int gx, int gy) const;

    /**
     * @brief Inflate lethal obstacles with exponential decay up to inflation_radius_m.
     */
    void Inflate(double inflation_radius_m, double inscribed_radius_m = 0.25);

    /// Export/import directly to canonical automsgs::msgs::nav_msgs::Costmap.
    automsgs::msgs::nav_msgs::Costmap ToAutomsgsCostmap() const;
    common::Status FromAutomsgsCostmap(
        const automsgs::msgs::nav_msgs::Costmap& msg);

    int width() const { return width_; }
    int height() const { return height_; }
    double resolution_m() const { return resolution_m_; }
    bool ok() const { return ok_; }

private:
    int width_{0};
    int height_{0};
    double resolution_m_{0.1};
    double origin_x_{0.0};
    double origin_y_{0.0};
    std::vector<uint8_t> data_;
    bool ok_{false};
};

}  // namespace robot
}  // namespace autoloop
