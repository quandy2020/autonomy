/*
 * Copyright 2026 Autodriver contributors duyongquan (quandy2020@126.com)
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
 * @file rounded_track.cpp
 * @brief Fit feasible turns to adjacent corners of a detour.
 *
 * Ported from Fields2Cover (BSD-3, Wageningen University).
 */

#include "autonomy/planning/planner/fields2cover/path_planning/rounded_track.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace autonomy::planning::planner::fields2cover::pp::detail {
namespace {

// Deflection at each corner of `poly`. The ends take the swath heading where
// there is one: the track's own first/last leg is often a spur off the border
// graph the robot never drives.
std::vector<double> CornerSweeps(const std::vector<F2CPoint>& poly,
                                 const std::optional<double>& start_angle,
                                 const std::optional<double>& end_angle) {
    const size_t n = poly.size();
    const auto leg_angle = [&poly](size_t a, size_t b) {
        return (poly[b] - poly[a]).GetAngleFromPoint();
    };
    std::vector<double> sweeps(n, 0.0);
    for (size_t k = 1; k + 1 < n; ++k) {
        sweeps[k] =
            F2CPoint::GetAngleDiffAbs(leg_angle(k - 1, k), leg_angle(k, k + 1));
    }
    if (start_angle && n > 1) {
        sweeps.front() =
            F2CPoint::GetAngleDiffAbs(*start_angle, leg_angle(0, 1));
    }
    if (end_angle && n > 1) {
        sweeps.back() =
            F2CPoint::GetAngleDiffAbs(leg_angle(n - 2, n - 1), *end_angle);
    }
    return sweeps;
}

// Corners from `i` on that sit too close together to round one at a time:
// rounding the first would leave the next no approach.
size_t FoldedSpan(const std::vector<F2CPoint>& poly,
                  const std::vector<double>& sweeps, size_t i,
                  const F2CRobot& robot) {
    const double gap =
        2.0 * robot.GetRadiusMargin() * robot.GetMinTurningRadius();
    size_t span = 1;
    while (i + span < poly.size() && span < robot.GetMaxCornerSpan() &&
           sweeps[i + span] >= robot.GetMinSweep() &&
           poly[i + span - 1].Distance(poly[i + span]) < gap) {
        ++span;
    }
    return span;
}

// Where a maneuver through poly[i..j] may start and end, and what it must turn.
struct CornerSpan {
    F2CPoint first, last_corner, after;
    double in_angle, out_angle, net, total;
    double minimum_offset, in_reach, out_reach;
    bool fixed_entry, fixed_exit, is_u_turn;
};

// Size the maneuver through poly[i..j]. Unset if no turn fits between the
// room the legs leave and the ground `cut_tolerance` lets it cut.
std::optional<CornerSpan> SpanGeometry(const std::vector<F2CPoint>& poly,
                                       const std::vector<double>& sweeps,
                                       size_t i, size_t j,
                                       const F2CPoint& cursor,
                                       const F2CRobot& robot,
                                       double cut_tolerance, bool continuous,
                                       const std::optional<double>& start_angle,
                                       const std::optional<double>& end_angle) {
    const size_t n = poly.size();
    const double radius = robot.GetMinTurningRadius();
    CornerSpan geometry;
    // At either end the pose is pinned to the swath, not slid along a leg.
    geometry.fixed_entry = (i == 0);
    geometry.fixed_exit = (j + 1 == n);
    geometry.first = poly[i];
    geometry.last_corner = poly[j];
    geometry.after = geometry.fixed_exit ? poly[j] : poly[j + 1];

    // Total turning sizes the maneuver's length; net deflection (which can be
    // smaller, e.g. on an S where corners cancel) sizes its geometry.
    geometry.total = 0.0;
    for (size_t k = i; k <= j; ++k) {
        geometry.total += sweeps[k];
    }
    geometry.in_angle = geometry.fixed_entry
                            ? *start_angle
                            : (geometry.first - cursor).GetAngleFromPoint();
    geometry.out_angle =
        geometry.fixed_exit
            ? *end_angle
            : (geometry.after - geometry.last_corner).GetAngleFromPoint();
    geometry.net =
        F2CPoint::GetAngleDiffAbs(geometry.in_angle, geometry.out_angle);

    const bool tail = (j + 2 == n) && sweeps[n - 1] < robot.GetMinSweep();
    const double incoming_room =
        geometry.fixed_entry ? 0.0 : cursor.Distance(geometry.first);
    const double outgoing_room =
        geometry.fixed_exit ? 0.0
                            : (tail ? 1.0 : robot.GetLegShare()) *
                                  geometry.last_corner.Distance(geometry.after);
    const double room =
        geometry.fixed_entry
            ? outgoing_room
            : (geometry.fixed_exit ? incoming_room
                                   : std::min(incoming_room, outgoing_room));

    // A short reversal is a u-turn (swings past the vertices into the
    // headland), not a corner to fillet; a long one is a detour to follow.
    const double hop = geometry.first.Distance(geometry.last_corner);
    geometry.is_u_turn =
        geometry.net > robot.GetReversalSweep() && hop < robot.GetUturnMaxHop();

    // Offset of the outgoing leg from the entry heading's line.
    const double sep =
        std::fabs(std::cos(geometry.in_angle) *
                      (geometry.after.GetY() - geometry.first.GetY()) -
                  std::sin(geometry.in_angle) *
                      (geometry.after.GetX() - geometry.first.GetX()));

    const double turn_radius = robot.GetTurnRadius(geometry.net, continuous);
    geometry.minimum_offset = robot.GetMinBackoffRadii() * turn_radius;
    double hi = room;
    if (!geometry.is_u_turn) {
        if (geometry.net > M_PI - 1e-3) {
            return {};  // reversal too wide to be anything but a detour
        }
        const double tangent_margin =
            continuous ? robot.GetRadiusMargin() : 1.0;
        geometry.minimum_offset = std::max(
            tangent_margin * turn_radius * std::tan(0.5 * geometry.net),
            geometry.minimum_offset);
        hi = std::min(
            hi, cut_tolerance / std::max(std::tan(0.25 * geometry.net), 1e-6));
    }
    // On a jog net cancels to ~0 and the tan(net/4) bound with it; fall back to
    // bounding the offset by the ground the maneuver makes up. At a pinned end
    // taking a single corner there is no outgoing leg to measure that against
    // -- `after` is the corner itself -- so the bound would collapse to zero.
    if (!geometry.fixed_exit || j > i) {
        hi = std::min(hi, sep + robot.GetRadiusMargin() *
                                    (1.0 + geometry.total) * radius);
    }
    if (geometry.minimum_offset > hi) {
        return {};
    }

    // A fillet meets both legs the same Distance out; a u-turn instead takes
    // whatever room each leg has, to turn a cusp into a drivable arc.
    geometry.in_reach = hi;
    geometry.out_reach = hi;
    if (geometry.is_u_turn) {
        const double reach = robot.GetUturnReachRadii() * turn_radius;
        geometry.in_reach =
            std::max(geometry.minimum_offset, std::min(incoming_room, reach));
        geometry.out_reach =
            std::max(geometry.minimum_offset, std::min(outgoing_room, reach));
    }
    if (geometry.fixed_entry) {
        geometry.in_reach = 0.0;
    }
    if (geometry.fixed_exit) {
        geometry.out_reach = 0.0;
    }
    return geometry;
}

/// Append only after a candidate satisfies both winding and clearance limits.
/// On rejection the path and cursor remain unchanged for the next span.
bool TryAppendTurn(F2CPath& path, F2CPoint& cursor, const CornerSpan& geometry,
                   const std::vector<F2CPoint>& poly, size_t i, size_t j,
                   const F2CRobot& robot, TurningBase& turn,
                   double cut_tolerance, bool continuous) {
    // A fillet is tried tightest first (it cuts least), a u-turn widest.
    // Sampled finely because the planner can refuse one specific offset for no
    // geometric reason, and jumping to a much wider one would cut more than
    // needed.
    const std::array<double, 6> fractions =
        geometry.is_u_turn
            ? std::array<double, 6>{1.0, 0.75, 0.5, 0.25, 0.1, 0.0}
            : std::array<double, 6>{0.0, 0.1, 0.25, 0.5, 0.75, 1.0};

    for (const double fraction : fractions) {
        const double entry_offset =
            geometry.fixed_entry
                ? 0.0
                : geometry.minimum_offset +
                      fraction * (geometry.in_reach - geometry.minimum_offset);
        const double exit_offset =
            geometry.fixed_exit
                ? 0.0
                : geometry.minimum_offset +
                      fraction * (geometry.out_reach - geometry.minimum_offset);
        const auto entry = geometry.first.GetPointAlong(cursor, entry_offset);
        const auto exit =
            geometry.last_corner.GetPointAlong(geometry.after, exit_offset);
        const auto arc = turn.CreateTurn(robot, entry, geometry.in_angle, exit,
                                         geometry.out_angle);
        if (arc.size() == 0) {
            continue;
        }

        // A feasible pose pair can still come back as a loop, or as an S that
        // doubles back before settling. Both turn far more than the span asks
        // for, which path length measures only indirectly -- a loop's extra
        // 2*pi is cheap at a small radius. Compare the turning itself.
        double turned = 0.0;
        for (size_t k = 1; k < arc.size(); ++k) {
            turned += F2CPoint::GetAngleDiffAbs(arc[k].angle, arc[k - 1].angle);
        }
        // A u-turn earns its teardrop; anything else should turn once.
        if (turned > geometry.total +
                         (geometry.is_u_turn ? M_PI : robot.GetTurnSlack())) {
            continue;
        }

        std::vector<F2CPoint> track;
        track.reserve(j - i + 3);
        track.push_back(entry);
        for (size_t k = i; k <= j; ++k) {
            track.push_back(poly[k]);
        }
        track.push_back(exit);
        // A u-turn is allowed the corridor plus the diameter it swings past.
        const double max_deviation =
            geometry.is_u_turn
                ? cut_tolerance +
                      2.0 * robot.GetTurnRadius(geometry.net, continuous)
                : cut_tolerance;
        if (arc.MaxDistanceTo(F2CLineString(track)) > max_deviation) {
            continue;
        }
        path.AppendStraight(cursor, entry, robot.GetCruiseVel(),
                            types::PathSectionType::HL_SWATH);
        path += arc;
        cursor = exit;
        return true;
    }
    return false;
}

}  // namespace

// Follow `poly`: straight runs as they are, corners through the turn planner.
// A corner only a turn cutting past `cut_tolerance` could round is left square.
void AppendRoundedTrack(F2CPath& path, const std::vector<F2CPoint>& poly,
                        const F2CRobot& robot, TurningBase& turn,
                        double cut_tolerance, bool continuous,
                        const std::optional<double>& start_angle,
                        const std::optional<double>& end_angle) {
    const size_t n = poly.size();
    const std::vector<double> sweeps =
        CornerSweeps(poly, start_angle, end_angle);

    F2CPoint cursor = poly.front();
    size_t i = 0;
    while (i < n) {
        // A short first leg may be a border spur. Fold it into the next turn
        // while the entry pose is still pinned; driving it first leaves too
        // little approach to satisfy the minimum turning radius.
        const bool short_entry =
            i == 0 && start_angle && n > 2 &&
            sweeps[1] >= robot.GetMinSweep() &&
            poly[0].Distance(poly[1]) <
                2.0 * robot.GetRadiusMargin() * robot.GetMinTurningRadius();
        if (sweeps[i] < robot.GetMinSweep() && !short_entry) {
            path.AppendStraight(cursor, poly[i], robot.GetCruiseVel(),
                                types::PathSectionType::HL_SWATH);
            cursor = poly[i];
            ++i;
            continue;
        }

        bool rounded = false;
        size_t last = i;
        // Widening out from the fold, because a shorter span cuts less corner.
        for (size_t span = FoldedSpan(poly, sweeps, i, robot);
             span <= robot.GetMaxCornerSpan() && i + span <= n && !rounded;
             ++span) {
            const size_t j = i + span - 1;
            if (j + 1 == n && !end_angle) {
                break;  // an open route end holds no heading, so it is no
                        // corner
            }
            const std::optional<CornerSpan> geometry =
                SpanGeometry(poly, sweeps, i, j, cursor, robot, cut_tolerance,
                             continuous, start_angle, end_angle);
            if (!geometry) {
                continue;
            }
            rounded = TryAppendTurn(path, cursor, *geometry, poly, i, j, robot,
                                    turn, cut_tolerance, continuous);
            last = j;
        }

        if (rounded) {
            i = last + 1;
        } else {
            path.AppendStraight(cursor, poly[i], robot.GetCruiseVel(),
                                types::PathSectionType::HL_SWATH);
            cursor = poly[i];
            ++i;
        }
    }
    path.AppendStraight(cursor, poly.back(), robot.GetCruiseVel(),
                        types::PathSectionType::HL_SWATH);
}

}  // namespace autonomy::planning::planner::fields2cover::pp::detail
