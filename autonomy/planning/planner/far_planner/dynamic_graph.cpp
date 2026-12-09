/*
 * Copyright 2026 The Openbot Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file dynamic_graph.cpp
 * @brief Vote windows, locality sets and traversed-corridor links.
 */
#include "autonomy/planning/planner/far_planner/dynamic_graph.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

/**
 * @brief Distance from a point to the recorded corridor polyline.
 */
double CorridorDistance(const std::vector<Pose2d>& corridor, const Pose2d& point) {
    if (corridor.empty()) return std::numeric_limits<double>::infinity();
    if (corridor.size() == 1) {
        return std::hypot(corridor.front().x - point.x, corridor.front().y - point.y);
    }
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 1; i < corridor.size(); ++i) {
        const Pose2d& a = corridor[i - 1];
        const Pose2d& b = corridor[i];
        const double dx = b.x - a.x;
        const double dy = b.y - a.y;
        const double length_squared = dx * dx + dy * dy;
        const double t = length_squared <= 1e-12
                             ? 0.0
                             : std::clamp(((point.x - a.x) * dx + (point.y - a.y) * dy) /
                                              length_squared, 0.0, 1.0);
        best = std::min(best, std::hypot(point.x - (a.x + dx * t),
                                         point.y - (a.y + dy * t)));
    }
    return best;
}

}  // namespace

DynamicGraph::DynamicGraph(DynamicGraphOptions options) : options_(options) {
    if (!options_.votes_size || options_.votes_size > kMaximumVoteWindow) {
        throw std::invalid_argument("dynamic graph votes_size must be within [1, 128]");
    }
    if (options_.finalize_votes > options_.votes_size) {
        throw std::invalid_argument("dynamic graph finalize votes exceed the window");
    }
    if (!options_.deletion_votes || options_.deletion_votes > options_.votes_size) {
        throw std::invalid_argument("dynamic graph deletion votes must be within [1, votes_size]");
    }
    // Zero means "unset": callers that build this struct positionally predate
    // the field, so fall back to the documented default instead of failing.
    if (!options_.clear_votes) options_.clear_votes = kDefaultClearVotes;
    if (!std::isfinite(options_.near_distance) || options_.near_distance <= 0 ||
        !std::isfinite(options_.wide_distance) ||
        options_.wide_distance < options_.near_distance ||
        !std::isfinite(options_.trajectory_radius) || options_.trajectory_radius < 0 ||
        !std::isfinite(options_.frontier_perimeter) || options_.frontier_perimeter < 0) {
        throw std::invalid_argument("invalid dynamic graph distances");
    }
}

void DynamicGraph::SetRobotPose(const Pose2d& pose) {
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.yaw))
        throw std::invalid_argument("dynamic graph robot pose must be finite");
    std::lock_guard<std::mutex> lock(mutex_);
    robot_pose_ = pose;
    has_robot_pose_ = true;
}

DynamicGraph::Locality DynamicGraph::SnapshotLocality() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return {has_robot_pose_, robot_pose_, options_.near_distance};
}

bool DynamicGraph::InLocalRange(const Pose2d& point) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return InLocalRangeLocked(point);
}

bool DynamicGraph::InLocalRangeLocked(const Pose2d& point) const {
    if (!has_robot_pose_) return true;
    return std::hypot(point.x - robot_pose_.x, point.y - robot_pose_.y) <=
           options_.near_distance;
}

bool DynamicGraph::InWideRange(const Pose2d& point) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return InWideRangeLocked(point);
}

bool DynamicGraph::InWideRangeLocked(const Pose2d& point) const {
    if (!has_robot_pose_) return true;
    return std::hypot(point.x - robot_pose_.x, point.y - robot_pose_.y) <=
           options_.wide_distance;
}

DynamicGraphStats DynamicGraph::Analyze(const VisibilityGraph& graph) const {
    std::lock_guard<std::mutex> lock(mutex_);
    DynamicGraphStats stats;
    for (const auto& entry : graph.nodes) {
        const VisibilityNode& node = entry.second;
        if (!InWideRangeLocked(node.pose)) continue;
        if (node.active) ++stats.active_nodes;
        if (node.frontier) ++stats.frontier_nodes;
        if (node.near_node) ++stats.near_nodes;
    }
    for (const auto& entry : graph.edges) {
        if (!entry.second.valid) continue;
        if (InTrajectoryCorridorLocked(graph.nodes.at(entry.first.first).pose,
                                       graph.nodes.at(entry.first.second).pose)) {
            ++stats.trajectory_edges;
        }
    }
    return stats;
}

void DynamicGraph::Confirm(VisibilityEdge* edge) const {
    RecordVote(edge, true);
}

void DynamicGraph::Reject(VisibilityEdge* edge) const {
    RecordVote(edge, false);
}

void DynamicGraph::RecordVote(VisibilityEdge* edge, bool valid) const {
    if (!edge) return;
    const std::size_t window = options_.votes_size;
    const std::size_t slot = edge->vote_head;
    if (edge->vote_count == window) {
        edge->vote_sum -= edge->votes[slot];
    } else {
        ++edge->vote_count;
    }
    edge->votes[slot] = valid;
    edge->vote_head = static_cast<unsigned char>((slot + 1) % window);
    if (valid) {
        ++edge->vote_sum;
        edge->blocked_streak = 0;
    } else {
        ++edge->blocked_streak;
    }

    /*
     * Keep the legacy counters in step with the window for diagnostics.
     */
    edge->confirmations = edge->vote_sum;
    edge->rejections = edge->vote_count - edge->vote_sum;
}

bool DynamicGraph::VoteMajority(const VisibilityEdge& edge, bool strict) const {
    if (!edge.vote_count) return false;
    const double factor = strict ? 3.0 : 2.0;
    return static_cast<double>(edge.vote_sum) >
           std::floor(static_cast<double>(edge.vote_count) / factor);
}

bool DynamicGraph::Admitted(const VisibilityEdge& edge) const {
    return VoteMajority(edge, false);
}

bool DynamicGraph::Deleted(const VisibilityEdge& edge) const {
    return edge.vote_count > 0 &&
           edge.blocked_streak >= options_.deletion_votes;
}

void DynamicGraph::RecordTraversal(const std::vector<Pose2d>& path) {
    std::lock_guard<std::mutex> lock(mutex_);
    traversal_.clear();
    if (path.empty()) return;
    for (const auto& pose : path) {
        if (!std::isfinite(pose.x) || !std::isfinite(pose.y)) {
            traversal_.clear();
            return;
        }
    }
    traversal_ = path;
}

bool DynamicGraph::InTrajectoryCorridor(const Pose2d& a, const Pose2d& b) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return InTrajectoryCorridorLocked(a, b);
}

bool DynamicGraph::InTrajectoryCorridorLocked(const Pose2d& a, const Pose2d& b) const {
    if (traversal_.empty()) return false;
    const double radius = options_.trajectory_radius;
    if (CorridorDistance(traversal_, a) > radius) return false;
    if (CorridorDistance(traversal_, b) > radius) return false;
    const Pose2d midpoint{(a.x + b.x) * 0.5, (a.y + b.y) * 0.5, 0.0};
    return CorridorDistance(traversal_, midpoint) <= radius;
}

bool DynamicGraph::UpdateFrontier(NodeId id, bool observed) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto& votes = frontier_votes_[id];
    votes.push_back(observed ? 1 : 0);
    while (votes.size() > options_.finalize_votes) votes.pop_front();
    if (votes.size() < options_.finalize_votes) return false;
    unsigned sum = 0;
    for (const auto vote : votes) sum += vote;
    return sum * 2 > votes.size();
}

void DynamicGraph::RecordContourVote(VisibilityEdge* edge, bool valid) const {
    if (!edge) return;
    const std::size_t window = options_.votes_size;
    const std::size_t slot = edge->contour_head;
    if (edge->contour_count == window) {
        edge->contour_sum -= edge->contour_votes[slot];
    } else {
        ++edge->contour_count;
    }
    edge->contour_votes[slot] = valid;
    edge->contour_head = static_cast<unsigned char>((slot + 1) % window);
    if (valid) ++edge->contour_sum;
}

bool DynamicGraph::ContourMajority(const VisibilityEdge& edge, bool strict) const {
    if (!edge.contour_count) return false;
    const double factor = strict ? 3.0 : 2.0;
    return static_cast<double>(edge.contour_sum) >
           std::floor(static_cast<double>(edge.contour_count) / factor);
}

void DynamicGraph::ClearFrontierVotes() {
    std::lock_guard<std::mutex> lock(mutex_);
    frontier_votes_.clear();
}

void DynamicGraph::ClearTraversal() {
    std::lock_guard<std::mutex> lock(mutex_);
    traversal_.clear();
}

bool DynamicGraph::IsInternavNecessary(double clear_distance) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_robot_pose_ || !std::isfinite(clear_distance) || clear_distance <= 0.0) {
        return false;
    }
    if (!has_internav_) return true;
    return std::hypot(robot_pose_.x - internav_pose_.x,
                      robot_pose_.y - internav_pose_.y) > clear_distance;
}

void DynamicGraph::CommitInternav(const Pose2d& pose, NodeId id) {
    std::lock_guard<std::mutex> lock(mutex_);
    internav_pose_ = pose;
    internav_id_ = id;
    has_internav_ = true;
}

void DynamicGraph::ClearInternav() {
    std::lock_guard<std::mutex> lock(mutex_);
    internav_pose_ = {};
    internav_id_ = 0;
    has_internav_ = false;
}

NodeId DynamicGraph::internav_id() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return internav_id_;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
