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
 * @file costmap.cpp
 * @brief L0 2D occupancy grid and obstacle inflation layer.
 */

#include "robot/navigation/costmap/costmap.hpp"

#include <algorithm>
#include <cmath>

namespace autoloop {
namespace robot {

common::Status Costmap::Init() { return Init(100, 100, 0.1, 0.0, 0.0); }

common::Status Costmap::Init(int width, int height, double resolution_m,
                             double origin_x, double origin_y) {
    if (width <= 0 || height <= 0 || !std::isfinite(resolution_m) ||
        resolution_m <= 0.0) {
        return common::Status::Error("invalid costmap dimensions");
    }
    width_ = width;
    height_ = height;
    resolution_m_ = resolution_m;
    origin_x_ = origin_x;
    origin_y_ = origin_y;
    data_.assign(static_cast<size_t>(width) * static_cast<size_t>(height),
                 kFree);
    ok_ = true;
    return common::Status::OK();
}

bool Costmap::WorldToGrid(double wx, double wy, int* gx, int* gy) const {
    if (!ok_ || gx == nullptr || gy == nullptr) {
        return false;
    }
    const int x = static_cast<int>(std::floor((wx - origin_x_) / resolution_m_));
    const int y = static_cast<int>(std::floor((wy - origin_y_) / resolution_m_));
    if (x < 0 || y < 0 || x >= width_ || y >= height_) {
        return false;
    }
    *gx = x;
    *gy = y;
    return true;
}

void Costmap::GridToWorld(int gx, int gy, double* wx, double* wy) const {
    if (wx) *wx = origin_x_ + (static_cast<double>(gx) + 0.5) * resolution_m_;
    if (wy) *wy = origin_y_ + (static_cast<double>(gy) + 0.5) * resolution_m_;
}

void Costmap::Clear() { std::fill(data_.begin(), data_.end(), kFree); }

bool Costmap::SetCost(int gx, int gy, uint8_t cost) {
    if (gx < 0 || gy < 0 || gx >= width_ || gy >= height_) {
        return false;
    }
    data_[static_cast<size_t>(gy) * width_ + gx] = cost;
    return true;
}

bool Costmap::MarkObstacleWorld(double wx, double wy) {
    int gx = 0, gy = 0;
    if (!WorldToGrid(wx, wy, &gx, &gy)) {
        return false;
    }
    return SetCost(gx, gy, kLethal);
}

uint8_t Costmap::GetCost(int gx, int gy) const {
    if (gx < 0 || gy < 0 || gx >= width_ || gy >= height_) {
        return kLethal;
    }
    return data_[static_cast<size_t>(gy) * width_ + gx];
}

bool Costmap::IsLethal(int gx, int gy) const {
    return GetCost(gx, gy) >= kInscribed;
}

void Costmap::Inflate(double inflation_radius_m, double inscribed_radius_m) {
    if (!ok_ || inflation_radius_m <= 0.0) {
        return;
    }
    const int cell_r =
        static_cast<int>(std::ceil(inflation_radius_m / resolution_m_));
    std::vector<std::pair<int, int>> lethals;
    for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
            if (GetCost(x, y) == kLethal) {
                lethals.emplace_back(x, y);
            }
        }
    }
    for (const auto& [lx, ly] : lethals) {
        for (int dy = -cell_r; dy <= cell_r; ++dy) {
            for (int dx = -cell_r; dx <= cell_r; ++dx) {
                const int nx = lx + dx;
                const int ny = ly + dy;
                if (nx < 0 || ny < 0 || nx >= width_ || ny >= height_) {
                    continue;
                }
                const double dist = std::hypot(dx, dy) * resolution_m_;
                if (dist > inflation_radius_m || dist == 0.0) {
                    continue;
                }
                uint8_t cost = kFree;
                if (dist <= inscribed_radius_m) {
                    cost = kInscribed;
                } else {
                    const double factor = std::exp(-3.0 * (dist - inscribed_radius_m));
                    cost = static_cast<uint8_t>(
                        std::clamp(std::round(factor * 252.0), 1.0, 252.0));
                }
                auto& cell = data_[static_cast<size_t>(ny) * width_ + nx];
                if (cell != kLethal && cost > cell) {
                    cell = cost;
                }
            }
        }
    }
}

automsgs::msgs::nav_msgs::Costmap Costmap::ToAutomsgsCostmap() const {
    automsgs::msgs::nav_msgs::Costmap msg;
    msg.mutable_header()->set_frame_id("map");
    auto* meta = msg.mutable_metadata();
    meta->set_resolution(static_cast<float>(resolution_m_));
    meta->set_size_x(static_cast<uint32_t>(width_));
    meta->set_size_y(static_cast<uint32_t>(height_));
    meta->mutable_origin()->mutable_position()->set_x(origin_x_);
    meta->mutable_origin()->mutable_position()->set_y(origin_y_);
    msg.mutable_data()->assign(reinterpret_cast<const char*>(data_.data()),
                               data_.size());
    return msg;
}

common::Status Costmap::FromAutomsgsCostmap(
    const automsgs::msgs::nav_msgs::Costmap& msg) {
    const auto& meta = msg.metadata();
    const size_t expected =
        static_cast<size_t>(meta.size_x()) * static_cast<size_t>(meta.size_y());
    if (meta.size_x() == 0 || meta.size_y() == 0 || meta.resolution() <= 0.0f ||
        msg.data().size() != expected) {
        return common::Status::Error("invalid automsgs Costmap");
    }
    auto st = Init(static_cast<int>(meta.size_x()),
                   static_cast<int>(meta.size_y()),
                   static_cast<double>(meta.resolution()),
                   meta.origin().position().x(), meta.origin().position().y());
    if (!st.ok()) return st;
    for (size_t i = 0; i < expected; ++i) {
        data_[i] = static_cast<uint8_t>(msg.data()[i]);
    }
    return common::Status::OK();
}

}  // namespace robot
}  // namespace autoloop
