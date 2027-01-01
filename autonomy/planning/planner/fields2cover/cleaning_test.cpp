/* Copyright 2026 Autodriver contributors. Licensed under Apache-2.0. */
/**
 * @file cleaning_test.cpp
 * @brief Verify speed limits, gap recovery and cleaning task resumption.
 */

#include "autonomy/planning/planner/fields2cover/cleaning_test.hpp"

#include <cmath>
#include <limits>

#include "autonomy/planning/planner/fields2cover/cleaning_planner.hpp"
#include "autonomy/planning/planner/fields2cover/path_planning/constrained_connection.hpp"
#include "autonomy/planning/planner/fields2cover/test_support.hpp"

namespace autonomy::planning::planner::fields2cover::test {

namespace {

void CurvatureLimitsRespectHeadingWrapAndLowerSpeeds() {
    using types::PathDirection;
    using types::PathSectionType;
    F2CPath path;
    path.AddState({0, 0}, 2.0 * M_PI - 0.1, 0.1, PathDirection::FORWARD,
                  PathSectionType::TURN, 1.0);
    path.AddState(path.AtEnd(), 0.1, 0.1, PathDirection::FORWARD,
                  PathSectionType::TURN, 0.15);
    path.AddState(path.AtEnd(), 0.1, 1.0, PathDirection::FORWARD,
                  PathSectionType::SWATH, 1.0);
    ApplyCurvatureSpeedLimits(&path, 0.0, 0.0);
    Near(path[0].velocity, 1.0, 1e-9, "Limits are opt-in");
    ApplyCurvatureSpeedLimits(&path, 0.8, 0.5);
    Near(path[0].velocity, 0.4, 1e-8, "Wrapped yaw rate bounds the bend");
    Near(path[1].velocity, 0.15, 1e-9, "Preserve a slower tool speed");
    Near(path[2].velocity, 1.0, 1e-9, "Do not propagate a bend down a straight");
    ApplyCurvatureSpeedLimits(&path, 0.0, 0.08);
    Near(path[0].velocity, 0.2, 1e-8, "Lateral acceleration alone limits speed");
}

void VelocityProfileRestartsAfterStopsAndReversals() {
    using types::PathDirection;
    using types::PathSectionType;
    F2CPath path;
    path.AddState({0, 0}, 0, 0.1, PathDirection::FORWARD, PathSectionType::SWATH, 1.0);
    path.AddState({0.1, 0}, 0, 0.1, PathDirection::BACKWARD, PathSectionType::TRANSIT, 1.0);
    path.AddState({0, 0}, 0, 0.0, PathDirection::BACKWARD, PathSectionType::TURN, 0.0);
    path.AddState({0, 0}, 0, 0.2, PathDirection::FORWARD, PathSectionType::SWATH, 1.0);
    ApplyTrapezoidalVelocityProfile(&path, 1.0, 1.0, 0.25, 0.5);
    Near(path[0].velocity, std::sqrt(0.1), 1e-8, "Brake before changing direction");
    Near(path[1].velocity, std::sqrt(0.05), 1e-8, "Reverse must accelerate from rest");
    Near(path[2].velocity, 0.0, 1e-8, "Preserve the stop marker");
    Near(path[3].velocity, std::sqrt(0.1), 1e-8, "Restart over the outgoing distance");
    Require(std::isfinite(path.GetTaskTime()), "A stop cannot freeze subsequent work");
}

void CurvatureLimitsPropagateBrakingBeforeBends() {
    F2CPath path;
    for (double angle : {0.0, 0.0, 0.0, 0.2}) {
        const auto start = path.size() ? path.AtEnd() : F2CPoint(0.0, 0.0);
        path.AddState(start, angle, 0.1, types::PathDirection::FORWARD,
                      types::PathSectionType::TURN, 1.0);
    }
    ApplyTrapezoidalVelocityProfile(&path, 1.0, 1.0, 1.0, 0.5, 0.4, 0.0);
    Near(path[2].velocity, 0.2, 1e-8, "Curve entry must obey the yaw-rate cap");
    Near(path[1].velocity, std::sqrt(0.14), 1e-8,
         "The preceding segment must provide enough distance to brake");
}

void RecoveryImprovesCoverageAndKeepsResumeIndices() {
    F2CRobot robot(0.4, 0.4);
    robot.SetMinTurningRadius(0.2);
    CleaningOptions options;
    options.enable_edge_clean = false;
    options.evaluate_coverage = true;
    options.planner_options.pp_alg = PPAlg::DIFF_DRIVE;
    options.planner_options.sg_alg = SGAlg::GIVEN_ANGLE;
    options.planner_options.hg_swaths = 2;
    options.planner_options.robot_clearance = 0.2;
    const F2CCells field(Square());
    const auto primary = PlanCleaningTask(robot, field, options);
    Require(primary.ok && primary.coverage && primary.supplemental_swaths == 0,
            "The primary route leaves a headland without enabling recovery");
    options.enable_supplemental_pass = true;
    const auto extended = PlanCleaningTask(robot, field, options);
    Require(extended.ok && extended.coverage && extended.supplemental_swaths > 0,
            "A reachable headland must receive additional work");
    Require(extended.coverage->covered_area > primary.coverage->covered_area,
            "Extra travel alone cannot improve the reported footprint");
    Require(extended.swath_spans.size() ==
                primary.swath_spans.size() + extended.supplemental_swaths,
            "All accepted strips must be represented in the resume table");
    const auto& last = extended.swath_spans.back();
    const auto& start = extended.path[last.start_state];
    const auto resumed = PlanResumeFromSwath(robot, extended, last.swath_index,
                                            start.point, start.angle, options);
    Require(resumed.ok && resumed.swath_spans.size() == 1 &&
                resumed.swath_spans.front().swath_index == last.swath_index,
            "Resuming the last patch must not generate a second recovery pass");
}

void RecoveryFollowsRotatedNarrowBand() {
    const F2CCells target(F2CCell(Ring({{1, 1}, {7, 7}, {6.9, 7.1}, {0.9, 1.1}})));
    const auto strips = GenerateGapSwaths(target, F2CCells(Square()), 0.5, 0.01);
    Require(strips.size() == 1, "Avoid fragmenting a diagonal gap into short crosscuts");
    F2CPath work;
    work.AppendSwath(strips[0], 1.0);
    Near(EvaluateCoverage(target, work, 0.5).coverage_ratio, 1.0, 1e-5,
         "The long-axis pass must cover both ends of the narrow gap");
}

void RecoveryCoversNarrowBandsWithoutCrossingHoles() {
    const F2CCells centers(WithHole());
    const F2CCells band(F2CCell(Ring({{1, 4.95}, {9, 4.95},
                                       {9, 5.05}, {1, 5.05}})));
    const auto strips = GenerateGapSwaths(band, centers, 0.5, 0.01);
    Require(strips.size() == 2, "The hole must split the narrow residual band");
    F2CPath work;
    for (const auto& strip : strips) {
        Near(strip.StartPoint().GetY(), 5.0, 1e-6, "Centre the narrow pass");
        Near(strip.Length(), 3.0, 1e-6, "Do not bridge the excluded centre");
        work.AppendSwath(strip, 1.0);
    }
    const auto report = EvaluateCoverage(band, work, 0.5);
    Near(report.uncovered.Area(), 0.2, 1e-6,
         "Unreachable area remains in the target denominator");
    Require(GenerateGapSwaths(band, centers, 0.5, 0.4).size() == 0,
            "Apply the area threshold to each clipped fragment individually");
}

void WorkFootprintExcludesTravelAndDuplicates() {
    using types::PathSectionType;
    F2CPath path;
    path.AppendStraight({1, 2}, {9, 2}, 1.0, PathSectionType::SWATH);
    path.AppendStraight({9, 2}, {1, 2}, 1.0, PathSectionType::SWATH);
    path.AppendStraight({1, 2}, {1, 8}, 1.0, PathSectionType::TRANSIT);
    path.AppendStraight({1, 8}, {9, 8}, 1.0, PathSectionType::EDGE);
    const auto report = EvaluateCoverage(F2CCells(Square()), path, 2.0);
    Near(report.covered_area, 32.0, 1e-6, "Two distinct flat-ended strips");
    Near(report.uncovered.Area(), 68.0, 1e-6, "Remaining area for recovery");
    Near(report.coverage_ratio, 0.32, 1e-7, "Transit must not count as work");
}

void PartialResumeUsesAbsolutePolylineDistance() {
    CleaningPlan original;
    original.ok = true;
    original.navigable_area = F2CCells(Square());
    original.route.AddSwath(F2CSwath(F2CLineString({{1, 2}, {4, 2}, {9, 2}}), 0.4));
    CleaningOptions options;
    options.planner_options.pp_alg = PPAlg::DIFF_DRIVE;
    const F2CRobot robot(0.4, 0.4);
    const auto first = PlanResumeWithinSwath(robot, original, 0, 3.0,
                                             {4, 2}, 0.0, options);
    Require(first.ok && first.swath_spans.size() == 1,
            "Resume exactly at a vertex without a zero-length prefix");
    Near(first.path[first.swath_spans[0].start_state].len, 5.0, 1e-8,
         "Only the second leg remains");
    const auto second = PlanResumeWithinSwath(robot, first, 0, 5.5,
                                              {6.5, 2}, 0.0, options);
    Require(second.ok && second.swath_spans.size() == 1,
            "A second resume must retain the original strip coordinates");
    Near(second.path[second.swath_spans[0].start_state].len, 2.5, 1e-8,
         "Absolute distance must not be applied twice");
    for (double invalid : {-1.0, 8.0, std::numeric_limits<double>::quiet_NaN()}) {
        const auto rejected = PlanResumeWithinSwath(robot, original, 0, invalid,
                                                    {1, 2}, 0.0, options);
        Require(!rejected.ok && rejected.path.size() == 0,
                "Invalid work offsets cannot skip a strip");
    }
}

void ResumeRejectsNewExclusions() {
    CleaningPlan previous;
    previous.ok = true;
    previous.navigable_area = F2CCells(Square());
    previous.route.AddSwath(F2CSwath(F2CLineString({{1, 5}, {9, 5}}), 0.4));
    CleaningOptions options;
    options.planner_options.pp_alg = PPAlg::DIFF_DRIVE;
    options.no_go_zones = F2CCells(F2CCell(Ring({{4, 4}, {6, 4}, {6, 6}, {4, 6}})));
    const auto plan = PlanResumeFromSwath(F2CRobot(0.4, 0.4), previous, 0,
                                          {1, 5}, 0.0, options);
    Require(!plan.ok && plan.path.size() == 0 && !plan.error.empty(),
            "A saved strip crossing a new exclusion must not be executable");
}

void ResumeNeverRelaxesClearance() {
    CleaningPlan previous;
    previous.ok = true;
    previous.navigable_area = F2CCells(Square());
    previous.route.AddSwath(F2CSwath(F2CLineString({{1, 5}, {9, 5}}), 0.4));
    CleaningOptions options;
    options.planner_options.pp_alg = PPAlg::DIFF_DRIVE;
    options.planner_options.robot_clearance = 0.25;
    const F2CRobot robot(0.4, 0.4);
    const auto blocked = PlanResumeFromSwath(robot, previous, 0, {0.1, 5}, 0, options);
    Require(!blocked.ok && blocked.path.size() == 0,
            "A raw field connection cannot bypass the requested inset");
    const auto valid = PlanResumeFromSwath(robot, previous, 0, {1, 5}, 0, options);
    Require(valid.ok && valid.swath_spans.size() == 1,
            "A valid pose at the strip start should resume without a detour");
    Require(std::isfinite(valid.path.GetTaskTime()),
            "A positive-length terminal strip must have a finite duration");
}

void EdgeRingsHaveTraversableLinks() {
    const F2CCells field(WithHole());
    F2CRobot robot(0.4, 0.4);
    robot.SetMinTurningRadius(0.2);
    const auto path = BuildEdgeCleanPath(field, robot);
    const pp::detail::FreeSpace free_space(field);
    Require(pp::detail::ValidPath(path, robot, &free_space),
            "Hole and exterior must form one continuous drivable route");
    bool linked = false;
    for (const auto& state : path) {
        linked |= state.type == types::PathSectionType::TRANSIT && state.len > 0;
    }
    Require(linked, "Travel to a separate ring is not cleaning work");
}

}  // namespace

void AppendCleaningTests(TestCases& tests) {
    tests.insert(tests.end(), {
        {"CurvatureLimitsRespectHeadingWrapAndLowerSpeeds",
         CurvatureLimitsRespectHeadingWrapAndLowerSpeeds},
        {"VelocityProfileRestartsAfterStopsAndReversals",
         VelocityProfileRestartsAfterStopsAndReversals},
        {"CurvatureLimitsPropagateBrakingBeforeBends",
         CurvatureLimitsPropagateBrakingBeforeBends},
        {"RecoveryImprovesCoverageAndKeepsResumeIndices",
         RecoveryImprovesCoverageAndKeepsResumeIndices},
        {"RecoveryFollowsRotatedNarrowBand", RecoveryFollowsRotatedNarrowBand},
        {"RecoveryCoversNarrowBandsWithoutCrossingHoles",
         RecoveryCoversNarrowBandsWithoutCrossingHoles},
        {"WorkFootprintExcludesTravelAndDuplicates", WorkFootprintExcludesTravelAndDuplicates},
        {"PartialResumeUsesAbsolutePolylineDistance",
         PartialResumeUsesAbsolutePolylineDistance},
        {"ResumeRejectsNewExclusions", ResumeRejectsNewExclusions},
        {"ResumeNeverRelaxesClearance", ResumeNeverRelaxesClearance},
        {"EdgeRingsHaveTraversableLinks", EdgeRingsHaveTraversableLinks},
    });
}

}  // namespace autonomy::planning::planner::fields2cover::test
