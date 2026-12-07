/*
 * Copyright (c) 2021, Chao Cao.
 * Native adaptation Copyright 2026 The Openbot Authors.
 *
 * Based on TARE's exploration_path implementation, distributed under BSD terms.
 */

/**
 * @file exploration_path.cpp
 * @brief Manage typed exploration paths and convert them to native messages.
 */
#include "autonomy/planning/planner/tare_planner/exploration_path.hpp"

#include <algorithm>
#include <cstddef>
#include <utility>

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {
namespace {

/*
 * Consecutive waypoints with the same role are equivalent within TARE's
 * original positional tolerance.
 */
constexpr double kDuplicateDistanceMetres = 0.2;

}  // namespace

bool ExplorationPath::Append(const ExplorationNode& node) {
    if (!node.position.allFinite()) return false;
    if (!nodes_.empty() && nodes_.back().type == node.type &&
        (nodes_.back().position - node.position).norm() < kDuplicateDistanceMetres) {
        return false;
    }
    nodes_.push_back(node);
    return true;
}

void ExplorationPath::Append(const ExplorationPath& path) {
    if (&path == this) return;
    nodes_.reserve(nodes_.size() + path.nodes_.size());
    for (const auto& node : path.nodes_) Append(node);
}

void ExplorationPath::Reverse() {
    std::reverse(nodes_.begin(), nodes_.end());
}

double ExplorationPath::Length() const {
    double total_length = 0;
    for (std::size_t i = 1; i < nodes_.size(); ++i) {
        total_length += (nodes_[i].position - nodes_[i - 1].position).norm();
    }
    return total_length;
}

automsgs::msgs::nav_msgs::Path ExplorationPath::ToPath(
    const automsgs::msgs::std_msgs::Header& header) const {
    automsgs::msgs::nav_msgs::Path path;
    path.mutable_header()->CopyFrom(header);
    for (const auto& node : nodes_) {
        auto* pose = path.add_poses();
        pose->mutable_header()->CopyFrom(header);
        auto* position = pose->mutable_pose()->mutable_position();
        position->set_x(node.position.x());
        position->set_y(node.position.y());
        position->set_z(node.position.z());
        pose->mutable_pose()->mutable_orientation()->set_w(1.0);
    }
    return path;
}

bool ExplorationPath::FromPath(const automsgs::msgs::nav_msgs::Path& path) {
    std::vector<ExplorationNode> next;
    next.reserve(static_cast<std::size_t>(path.poses_size()));
    for (const auto& stamped : path.poses()) {
        const auto& frame = stamped.header().frame_id();
        if ((!frame.empty() && frame != path.header().frame_id()) ||
            !stamped.has_pose() || !stamped.pose().has_position()) {
            return false;
        }
        const auto& position = stamped.pose().position();
        ExplorationNode node;
        node.position = {position.x(), position.y(), position.z()};
        if (!node.position.allFinite()) return false;
        next.push_back(std::move(node));
    }
    nodes_.swap(next);
    return true;
}

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
