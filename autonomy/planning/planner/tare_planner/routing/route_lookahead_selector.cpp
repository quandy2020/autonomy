/* Copyright 2026 The Openbot Authors. */

/**
 * @file route_lookahead_selector.cpp
 * @brief Select a bounded lookahead on a provenance-checked route.
 */
#include "autonomy/planning/planner/tare_planner/routing/route_lookahead_selector.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

#include "autonomy/planning/planner/far_planner/route_protocol.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {
namespace {

constexpr double kPoseTolerance = 1e-6;

bool SamePose(const autonomy::navigation::Pose2d& lhs,
              const autonomy::navigation::Pose2d& rhs) {
    return autonomy::navigation::Distance(lhs, rhs) <= kPoseTolerance &&
           std::abs(autonomy::navigation::NormalizeAngle(lhs.yaw - rhs.yaw)) <=
               kPoseTolerance;
}

}  // namespace

RouteLookaheadResult RouteLookaheadSelector::Select(
    const planning::planner::far_planner::FarRoute& route,
    const autonomy::navigation::Pose2d& start,
    const autonomy::navigation::Pose2d& goal, double lookahead_distance,
    std::uint64_t expected_epoch, std::uint64_t expected_geometry_revision,
    std::string_view expected_frame, std::uint64_t expected_field_generation,
    const RouteLineOfSightView* line_of_sight,
    const std::function<bool()>& canceled) const {
    RouteLookaheadResult result;
    if (canceled && canceled()) {
        result.status = RouteLookaheadStatus::kCanceled;
        return result;
    }
    if (!route.success || route.canceled || route.attempted ||
        route.execution_verified || !autonomy::navigation::IsFinite(start) ||
        !autonomy::navigation::IsFinite(goal) ||
        !std::isfinite(lookahead_distance) || lookahead_distance <= 0 ||
        !std::isfinite(route.length) || route.length < 0 ||
        expected_epoch == 0 || expected_geometry_revision == 0 ||
        expected_frame.empty() || route.path.poses_size() == 0) {
        return result;
    }
    if (!route.evidence) {
        result.status = RouteLookaheadStatus::kMissingEvidence;
        return result;
    }
    if (route.map_epoch != expected_epoch ||
        route.geometry_revision != expected_geometry_revision ||
        route.evidence->map_epoch() != expected_epoch ||
        route.evidence->geometry_revision() != expected_geometry_revision ||
        planning::planner::far_planner::RouteProtocol::PathFrame(route.path) != expected_frame ||
        route.evidence->frame_id() != expected_frame) {
        result.status = RouteLookaheadStatus::kStaleRoute;
        return result;
    }
    if (line_of_sight &&
        (expected_field_generation == 0 || !line_of_sight->check ||
         line_of_sight->map_epoch != expected_epoch ||
         line_of_sight->geometry_revision != expected_geometry_revision ||
         line_of_sight->field_generation != expected_field_generation ||
         std::string_view(line_of_sight->frame_id) != expected_frame)) {
        result.status = RouteLookaheadStatus::kLineOfSightUnavailable;
        return result;
    }

    const auto poses = planning::planner::far_planner::RouteProtocol::PathPoses(route.path);
    if (!SamePose(poses.back(), goal)) {
        return result;
    }
    std::vector<double> cumulative(poses.size(), 0.0);
    for (std::size_t index = 0; index < poses.size(); ++index) {
        if (canceled && canceled()) {
            result.status = RouteLookaheadStatus::kCanceled;
            return result;
        }
        if (!autonomy::navigation::IsFinite(poses[index])) {
            return result;
        }
        if (index > 0) {
            const double segment =
                autonomy::navigation::Distance(poses[index - 1], poses[index]);
            if (!std::isfinite(segment) ||
                segment > std::numeric_limits<double>::max() -
                              cumulative[index - 1]) {
                return result;
            }
            cumulative[index] = cumulative[index - 1] + segment;
            if (!std::isfinite(cumulative[index])) {
                return result;
            }
        }
    }
    const double total = cumulative.back();
    if (!std::isfinite(total)) {
        return result;
    }
    const double length_tolerance = 1e-8 * std::max({1.0, total, route.length});
    if (!std::isfinite(length_tolerance) ||
        std::abs(total - route.length) > length_tolerance) {
        return result;
    }

    /*
     * A bounded lookahead follows the immutable admitted route. The robot is
     * normally a few centimetres off the polyline once it has executed the
     * first leg, so project the current pose onto the route and continue from
     * that arc instead of demanding an exact match with poses.front().
     * Rejecting the projection would restart every continuation at the route
     * origin and drive the robot back to where it started.
     */
    double base_arc = 0.0;
    {
        constexpr double kOnRouteTolerance = 0.10;
        double best_distance = std::numeric_limits<double>::infinity();
        double best_arc = 0.0;
        for (std::size_t index = 0; index < poses.size(); ++index) {
            const double distance =
                autonomy::navigation::Distance(poses[index], start);
            if (distance < best_distance) {
                best_distance = distance;
                best_arc = cumulative[index];
            }
            if (index == 0) continue;
            const autonomy::navigation::Pose2d& from = poses[index - 1];
            const autonomy::navigation::Pose2d& to = poses[index];
            const double dx = to.x - from.x;
            const double dy = to.y - from.y;
            const double squared = dx * dx + dy * dy;
            if (squared <= 1e-18) continue;
            const double ratio = std::clamp(
                ((start.x - from.x) * dx + (start.y - from.y) * dy) / squared,
                0.0, 1.0);
            const double px = from.x + ratio * dx;
            const double py = from.y + ratio * dy;
            const double segment_distance = std::hypot(start.x - px, start.y - py);
            if (segment_distance < best_distance) {
                best_distance = segment_distance;
                best_arc = cumulative[index - 1] +
                           ratio * (cumulative[index] - cumulative[index - 1]);
            }
        }
        if (!std::isfinite(best_distance) || best_distance > kOnRouteTolerance) {
            return result;
        }
        base_arc = best_arc;
    }
    /*
     * At the route origin the caller must still supply the exact admitted
     * start pose, including heading; that keeps a mis-oriented first leg from
     * being silently accepted. Only later legs use the projection.
     */
    if (base_arc <= length_tolerance && !SamePose(poses.front(), start)) {
        return result;
    }
    const double requested_arc =
        std::min(base_arc + lookahead_distance, total);
    std::optional<std::size_t> forced_visible_index;
    if (line_of_sight) {
        std::size_t required_index = poses.size() - 1;
        if (requested_arc + length_tolerance < total) {
            required_index = 1;
            while (required_index + 1 < poses.size() &&
                   cumulative[required_index] + length_tolerance <
                       requested_arc) {
                ++required_index;
            }
        }
        for (std::size_t index = 1; index <= required_index; ++index) {
            if (canceled && canceled()) {
                result.status = RouteLookaheadStatus::kCanceled;
                return result;
            }
            RouteLineOfSightStatus status =
                RouteLineOfSightStatus::kUnavailable;
            try {
                status = line_of_sight->check(start, poses[index]);
            } catch (...) {
                result.status = RouteLookaheadStatus::kLineOfSightUnavailable;
                return result;
            }
            if (status == RouteLineOfSightStatus::kCanceled) {
                result.status = RouteLookaheadStatus::kCanceled;
                return result;
            }
            if (status == RouteLineOfSightStatus::kUnavailable) {
                result.status = RouteLookaheadStatus::kLineOfSightUnavailable;
                return result;
            }
            if (status == RouteLineOfSightStatus::kBlocked) {
                forced_visible_index = index - 1;
                result.line_of_sight_limited = true;
                break;
            }
        }
    }

    double selected_arc = requested_arc;
    if (forced_visible_index) {
        selected_arc = cumulative[*forced_visible_index];
        result.pose = poses[*forced_visible_index];
        if (*forced_visible_index > 0) {
            const auto& previous = poses[*forced_visible_index - 1];
            result.pose.yaw = std::atan2(result.pose.y - previous.y,
                                         result.pose.x - previous.x);
        }
    } else if (poses.size() == 1 || selected_arc <= length_tolerance) {
        result.pose = poses.front();
    } else if (std::abs(selected_arc - total) <= length_tolerance) {
        result.pose = poses.back();
    } else {
        std::size_t upper = 1;
        while (upper + 1 < poses.size() &&
               cumulative[upper] + length_tolerance < selected_arc) {
            ++upper;
        }
        if (std::abs(cumulative[upper] - selected_arc) <= length_tolerance) {
            result.pose = poses[upper];
            std::size_t outgoing = upper + 1;
            while (outgoing < poses.size() &&
                   cumulative[outgoing] - cumulative[upper] <=
                       length_tolerance) {
                ++outgoing;
            }
            if (outgoing < poses.size()) {
                result.pose.yaw = std::atan2(poses[outgoing].y - result.pose.y,
                                             poses[outgoing].x - result.pose.x);
            }
        } else {
            const auto& from = poses[upper - 1];
            const auto& to = poses[upper];
            const double segment = cumulative[upper] - cumulative[upper - 1];
            if (segment <= length_tolerance) {
                return result;
            }
            const double ratio = std::clamp(
                (selected_arc - cumulative[upper - 1]) / segment, 0.0, 1.0);
            result.pose.x = from.x + ratio * (to.x - from.x);
            result.pose.y = from.y + ratio * (to.y - from.y);
            result.pose.yaw = std::atan2(to.y - from.y, to.x - from.x);
        }
    }

    result.route_arc_length = selected_arc;
    result.final_endpoint = !result.line_of_sight_limited &&
                            std::abs(selected_arc - total) <= length_tolerance;
    if (result.final_endpoint) {
        result.pose = poses.back();
    }
    if (canceled && canceled()) {
        result = {};
        result.status = RouteLookaheadStatus::kCanceled;
        return result;
    }
    result.status = RouteLookaheadStatus::kSelected;
    return result;
}

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
