/*
 * Copyright 2025 The Openbot Authors (duyongquan)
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
 * @file navigation.cpp
 * @brief FollowPath adapter for the mobile behavior planner (implementation).
 */
#include "autonomy/planning/behavior/navigation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include "autonomy/common/math/line_segment2d.hpp"
#include "autonomy/common/math/vec2d.hpp"
#include "autonomy/planning/behavior/model/scene.hpp"
namespace autonomy::planning::behavior {
Navigation::Navigation(Options options, Snapshot snapshot)
    : options_(ResolveOptions(options)),
      snapshot_(std::move(snapshot)),
      planner_(options_) {}
const Decision& Navigation::LastDecision() const {
    return last_;
}

int Navigation::ConsecutiveBlockedCycles() const {
    return blocked_cycles_;
}

bool Navigation::NeedsGlobalReplan(int threshold) const {
    return threshold >= 1 && blocked_cycles_ >= threshold;
}

void Navigation::SetReplanCallback(ReplanCallback callback, int threshold) {
    replan_callback_ = std::move(callback);
    replan_threshold_ = std::max(1, threshold);
}

BehaviorVisualizer::MarkerArray Navigation::BuildMarkers(
    int samples_per_segment) const {
    return BehaviorVisualizer::ToMarkerArray(last_, frame_,
                                             samples_per_segment);
}

bool Navigation::ExportReferencePath(const Decision& decision,
                                     const std::string& frame_id, Path& out,
                                     int samples_per_segment) {
    out.Clear();
    if (decision.status != kSuccess || decision.branches.empty() ||
        frame_id.empty() || samples_per_segment < 1)
        return false;
    // Pick the highest-probability branch (breaking ties by input order).
    std::size_t best = 0;
    for (std::size_t j = 1; j < decision.branches.size(); ++j) {
        if (decision.branches[j].probability >
            decision.branches[best].probability)
            best = j;
    }
    const auto& branch = decision.branches[best];
    if (branch.trajectory.empty())
        return false;
    out.mutable_header()->set_frame_id(frame_id);
    auto append_pose = [&](double x, double y, double yaw) {
        auto* stamped = out.add_poses();
        stamped->mutable_header()->set_frame_id(frame_id);
        auto* pos = stamped->mutable_pose()->mutable_position();
        pos->set_x(x);
        pos->set_y(y);
        auto* q = stamped->mutable_pose()->mutable_orientation();
        q->set_z(std::sin(0.5 * yaw));
        q->set_w(std::cos(0.5 * yaw));
    };
    if (branch.reference.size() + 1 == branch.trajectory.size()) {
        // Evaluate certified C2 quintic Bezier reference curves.
        for (std::size_t i = 0; i < branch.reference.size(); ++i) {
            const auto& p0 = branch.trajectory[i].position;
            const auto& seg = branch.reference[i];
            const auto& p1 = seg.first;
            const auto& p2 = seg.second;
            const auto& p3 = seg.third;
            const auto& p4 = seg.fourth;
            const auto& p5 = branch.trajectory[i + 1].position;
            const int end_k = (i + 1 == branch.reference.size())
                                  ? samples_per_segment
                                  : samples_per_segment - 1;
            for (int k = 0; k <= end_k; ++k) {
                const double t =
                    static_cast<double>(k) / samples_per_segment;
                const double u = 1.0 - t;
                const double u2 = u * u, u3 = u2 * u, u4 = u3 * u, u5 = u4 * u;
                const double t2 = t * t, t3 = t2 * t, t4 = t3 * t, t5 = t4 * t;
                const double x = u5 * p0.x() + 5 * u4 * t * p1.x() +
                                 10 * u3 * t2 * p2.x() + 10 * u2 * t3 * p3.x() +
                                 5 * u * t4 * p4.x() + t5 * p5.x();
                const double y = u5 * p0.y() + 5 * u4 * t * p1.y() +
                                 10 * u3 * t2 * p2.y() + 10 * u2 * t3 * p3.y() +
                                 5 * u * t4 * p4.y() + t5 * p5.y();
                const double dx =
                    5 * (u4 * (p1.x() - p0.x()) + 4 * u3 * t * (p2.x() - p1.x()) +
                         6 * u2 * t2 * (p3.x() - p2.x()) +
                         4 * u * t3 * (p4.x() - p3.x()) +
                         t4 * (p5.x() - p4.x()));
                const double dy =
                    5 * (u4 * (p1.y() - p0.y()) + 4 * u3 * t * (p2.y() - p1.y()) +
                         6 * u2 * t2 * (p3.y() - p2.y()) +
                         4 * u * t3 * (p4.y() - p3.y()) +
                         t4 * (p5.y() - p4.y()));
                const double yaw = (dx * dx + dy * dy > 1e-12)
                                       ? std::atan2(dy, dx)
                                       : branch.trajectory[i].yaw;
                append_pose(x, y, yaw);
            }
        }
    } else {
        for (const auto& state : branch.trajectory) {
            append_pose(state.position.x(), state.position.y(), state.yaw);
        }
    }
    return true;
}

bool Navigation::ReferencePath(Path& out, int samples_per_segment) const {
    return ExportReferencePath(last_, frame_, out, samples_per_segment);
}

bool Navigation::Target(const Path& path, const Point& robot, double lookahead,
                        Point& goal) {
    if (!path.poses_size())
        return false;
    double best = std::numeric_limits<double>::infinity();
    int index = 0;
    for (int i = 0; i < path.poses_size(); ++i) {
        const auto& sample = path.poses(i);
        const auto& frame = sample.header().frame_id();
        if ((!frame.empty() && frame != path.header().frame_id()) ||
            !sample.pose().has_position() ||
            !detail::Scene::Finite(sample.pose().position()))
            return false;
        // Start the lookahead at the nearest segment projection. Seeding
        // from a sparse waypoint can put the target behind the base.
        const auto& end = sample.pose().position();
        const auto& start = path.poses(std::max(0, i - 1)).pose().position();
        using autonomy::common::math::LineSegment2d;
        using autonomy::common::math::Vec2d;
        const LineSegment2d seg(Vec2d(start.x(), start.y()),
                                Vec2d(end.x(), end.y()));
        Vec2d nearest;
        const double distance =
            seg.DistanceTo(Vec2d(robot.x(), robot.y()), &nearest);
        if (distance < best) {
            index = i;
            best = distance;
            goal.set_x(nearest.x());
            goal.set_y(nearest.y());
        }
    }
    if (!std::isfinite(best))
        return false;
    for (int i = index; i < path.poses_size(); ++i) {
        const auto& end = path.poses(i).pose().position();
        const double length = detail::Scene::Distance(goal, end);
        if (length > lookahead) {
            const double t = lookahead / length;
            goal.set_x(goal.x() + t * (end.x() - goal.x()));
            goal.set_y(goal.y() + t * (end.y() - goal.y()));
            break;
        }
        lookahead -= length;
        goal = end;
    }
    return true;
}

std::optional<double> Navigation::SpeedLimit(const Path& path, const Pose& pose,
                                             const Velocity& velocity) {
    auto ongoing = last_.status == kSuccess ? last_.action : kFollow;
    last_ = Decision{};
    const auto& frame = pose.header().frame_id();
    if (frame != frame_) {
        planner_.Reset();
        frame_ = frame;
        ongoing = kFollow;
        blocked_cycles_ = 0;
    }
    if (!snapshot_ || frame.empty() || frame != path.header().frame_id() ||
        !pose.pose().has_position() || !velocity.twist().has_linear())
        return std::nullopt;
    const auto seconds = [](const auto& stamp) {
        return stamp.sec() + stamp.nanosec() * 1e-9;
    };
    const double now = seconds(pose.header().stamp());
    const double feedback = seconds(velocity.header().stamp());
    if (!(now > 0) || !(feedback > 0) ||
        std::abs(now - feedback) > 2 * options_.dt())
        return std::nullopt;
    Request request;
    auto map = snapshot_(pose, request);
    if ((!request.predictions.empty() || !request.scenarios.empty()) &&
        !request.observation_time.has_value())
        return std::nullopt;
    if (request.observation_time.has_value() &&
        std::abs(now - *request.observation_time) > 2 * options_.dt())
        return std::nullopt;
    if (!map || map->header().frame_id() != frame || !grid_.Update(map))
        return std::nullopt;
    const auto& q = pose.pose().orientation();
    if (!std::isfinite(q.z()) || !std::isfinite(q.w()) ||
        std::abs(std::hypot(q.z(), q.w()) - 1) > 1e-4 || q.x() != 0 ||
        q.y() != 0)
        return std::nullopt;
    auto& state = request.robot;
    state.position = pose.pose().position();
    state.yaw = 2 * std::atan2(q.z(), q.w());
    state.speed = velocity.twist().linear().x();
    if (velocity.twist().has_angular())
        state.yaw_rate = velocity.twist().angular().z();
    // Forward-predict initial pose over sensing-to-actuation latency when set.
    if (options_.latency() > 0.0) {
        const double dt = options_.latency();
        const double turn = state.yaw_rate * dt;
        const double mid_yaw = state.yaw + 0.5 * turn;
        state.position.set_x(state.position.x() +
                             state.speed * dt * std::cos(mid_yaw));
        state.position.set_y(state.position.y() +
                             state.speed * dt * std::sin(mid_yaw));
        state.yaw += turn;
    }
    request.ongoing = ongoing;
    if (!Target(path, state.position,
                options_.dt() * options_.steps() * options_.max_speed(),
                request.local_goal))
        return std::nullopt;
    last_ = planner_.Plan(
        request,
        [this](const Point& a, const Point& b, double radius) {
            return grid_.Free(a, b, radius);
        },
        [this](const Point& p, double range, double& gx, double& gy) {
            Eigen::Vector2d grad;
            const double dist = grid_.Clearance(p, range, grad);
            gx = grad.x();
            gy = grad.y();
            return dist;
        });
    if (last_.status != kSuccess || last_.action == kBrake) {
        if (last_.status == kInfeasible || last_.action == kBrake) {
            ++blocked_cycles_;
            if (replan_callback_ && blocked_cycles_ == replan_threshold_)
                replan_callback_(blocked_cycles_);
        }
        return std::nullopt;
    }
    blocked_cycles_ = 0;
    return last_.branches[0].trajectory[1].speed;
}

}  // namespace autonomy::planning::behavior
