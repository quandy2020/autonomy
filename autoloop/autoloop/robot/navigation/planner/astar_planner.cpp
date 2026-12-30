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
 * @file astar_planner.cpp
 * @brief L0 8-connected A* global planner emitting automsgs::msgs::nav_msgs::Path.
 */

#include "robot/navigation/planner/astar_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

namespace autoloop {
namespace robot {
namespace {

struct OpenNode {
    double f{0.0};
    int idx{0};
    bool operator>(const OpenNode& o) const { return f > o.f; }
};

inline double OctileHeuristic(int x0, int y0, int x1, int y1) {
    const double dx = std::abs(x1 - x0);
    const double dy = std::abs(y1 - y0);
    constexpr double kSqrt2Minus1 = 0.4142135623730950488;
    return std::max(dx, dy) + kSqrt2Minus1 * std::min(dx, dy);
}

}  // namespace

common::Status AstarPlanner::Init() {
    ok_ = true;
    return common::Status::OK();
}

common::Status AstarPlanner::Plan(
    const Costmap& costmap, const automsgs::msgs::geometry_msgs::Point& start,
    const automsgs::msgs::geometry_msgs::Point& goal,
    automsgs::msgs::nav_msgs::Path* out_path, size_t max_expansions) const {
    if (!ok_ || !costmap.ok() || out_path == nullptr) {
        return common::Status::Error("planner or costmap not initialized");
    }
    int sx = 0, sy = 0, gx = 0, gy = 0;
    if (!costmap.WorldToGrid(start.x(), start.y(), &sx, &sy) ||
        !costmap.WorldToGrid(goal.x(), goal.y(), &gx, &gy)) {
        return common::Status::Error("start or goal out of costmap bounds");
    }
    if (costmap.IsLethal(sx, sy) || costmap.IsLethal(gx, gy)) {
        return common::Status::Error("start or goal inside lethal obstacle");
    }

    const int w = costmap.width();
    const int h = costmap.height();
    const int total = w * h;
    const int start_idx = sy * w + sx;
    const int goal_idx = gy * w + gx;

    std::vector<double> g_score(total, std::numeric_limits<double>::infinity());
    std::vector<int> came_from(total, -1);
    std::vector<uint8_t> closed(total, 0);
    std::priority_queue<OpenNode, std::vector<OpenNode>, std::greater<OpenNode>>
        open;

    g_score[start_idx] = 0.0;
    open.push({OctileHeuristic(sx, sy, gx, gy), start_idx});

    static constexpr int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static constexpr int kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    static constexpr double kStep[8] = {1.0, 1.0, 1.0, 1.0,
                                        1.41421356237, 1.41421356237,
                                        1.41421356237, 1.41421356237};

    size_t expansions = 0;
    while (!open.empty() && expansions < max_expansions) {
        const int cur = open.top().idx;
        open.pop();
        if (closed[cur]) continue;
        closed[cur] = 1;
        ++expansions;

        if (cur == goal_idx) {
            std::vector<std::pair<double, double>> pts;
            int node = goal_idx;
            while (node != -1) {
                const int nx = node % w;
                const int ny = node / w;
                double wx = 0.0, wy = 0.0;
                costmap.GridToWorld(nx, ny, &wx, &wy);
                pts.emplace_back(wx, wy);
                node = came_from[node];
            }
            std::reverse(pts.begin(), pts.end());
            out_path->Clear();
            out_path->mutable_header()->set_frame_id("map");
            for (const auto& [wx, wy] : pts) {
                auto* ps = out_path->add_poses();
                ps->mutable_header()->set_frame_id("map");
                ps->mutable_pose()->mutable_position()->set_x(wx);
                ps->mutable_pose()->mutable_position()->set_y(wy);
                ps->mutable_pose()->mutable_orientation()->set_w(1.0);
            }
            return common::Status::OK();
        }

        const int cx = cur % w;
        const int cy = cur / w;
        for (int k = 0; k < 8; ++k) {
            const int nx = cx + kDx[k];
            const int ny = cy + kDy[k];
            if (nx < 0 || ny < 0 || nx >= w || ny >= h) continue;
            if (costmap.IsLethal(nx, ny)) continue;
            const int nidx = ny * w + nx;
            if (closed[nidx]) continue;
            const double penalty =
                static_cast<double>(costmap.GetCost(nx, ny)) / 64.0;
            const double cand_g = g_score[cur] + kStep[k] + penalty;
            if (cand_g < g_score[nidx]) {
                g_score[nidx] = cand_g;
                came_from[nidx] = cur;
                open.push({cand_g + OctileHeuristic(nx, ny, gx, gy), nidx});
            }
        }
    }
    return common::Status::Error("no feasible path found");
}

}  // namespace robot
}  // namespace autoloop
