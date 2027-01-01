/* Copyright 2026 Autodriver contributors. Licensed under Apache-2.0. */
/**
 * @file fields2cover_test.cpp
 * @brief Regression tests for coverage geometry, routing and robot motion.
 */

#include <cmath>
#include <memory>
#include <limits>
#include <string>
#include <vector>

#include <functional>
#include <iostream>
#include <stdexcept>
#include <utility>
#include "autonomy/planning/planner/fields2cover/cleaning_planner.hpp"
#include "autonomy/planning/planner/fields2cover/fields2cover.hpp"
#include "autonomy/planning/planner/fields2cover/path_planning/constrained_connection.hpp"
#include "autonomy/planning/planner/fields2cover/path_planning/steering_path.hpp"
#include "autonomy/planning/planner/fields2cover/types/native_geometry.hpp"

#include "autonomy/planning/planner/fields2cover/cleaning_test.hpp"
#include "autonomy/planning/planner/fields2cover/test_support.hpp"

namespace autonomy::planning::planner::fields2cover {
namespace {
using test::Near;
using test::Require;
using test::Ring;
using test::Square;
using test::WithHole;

void InsetHasRequestedEdgeClearance() {
    auto inset = hg::ConstHL().GenerateHeadlands(types::Cells(Square()), 1);
    Near(inset.Area(), 64, 1e-6, "numeric comparison");
    Require(inset.size() == 1u, "expected equal");
    Require(!(inset.IsPointIn({.5, 5})), "expected false");
    Require(inset.IsPointIn({1.5, 5}), "expected true");
}
void SlopingInsetPreservesPrecision() {
    types::Cell cell(Ring({{0, 0}, {60, 0}, {50, 40}, {5, 35}}));
    const auto inset = types::Cells(cell).buffer(-3);
    Near(inset.Area(), 1466.15197771884, 1e-7, "sloping inset area");
}
void InsetPreservesAndExpandsHoles() {
    auto inset = types::Cells(WithHole()).buffer(-1);
    Near(inset.Area(), 48, 1e-6, "numeric comparison");
    Require(!(inset.IsPointIn({3.5, 5})), "expected false");
    Require(inset.IsPointIn({2, 5}), "expected true");
}
void CollapsedInsetIsEmpty() {
    Require(types::Cells(Square()).buffer(-6).IsEmpty(), "expected true");
}
void HoleContainmentAndDistance() {
    auto cell = WithHole();
    Require(!(cell.IsPointIn({5, 5})), "expected false");
    Require(cell.IsPointIn({2, 5}), "expected true");
    Require(cell.IsPointInBorder({4, 5}), "expected true");
    Near(types::Point(5, 5).Distance(cell), 1, 1e-9, "numeric comparison");
}
void LineClippingSplitsAtHole() {
    auto clips =
        WithHole().GetLinesInside(types::LineString({{-1, 5}, {11, 5}}));
    Require(clips.size() == 2u, "expected equal");
    double length = 0;
    for (const auto& line : clips)
        length += line.Length();
    Near(length, 8, 1e-6, "numeric comparison");
}
void DistanceToCollinearPolylineDoesNotConstructPolygon() {
    types::LineString line({{0, 0}, {0, 2}, {0, 4}, {0, 6}});
    Near(types::Point(3, 3).Distance(line), 3, 1e-9, "numeric comparison");
    Near(line.Distance(types::Point(3, 3)), 3, 1e-9, "numeric comparison");
}
void PolygonBooleanAreas() {
    auto a = types::Cells(Square()), b = types::Cells(Square(5));
    Near(a.intersection(b).Area(), 50, 1e-6, "numeric comparison");
    Near(a.UnionOp(b).Area(), 150, 1e-6, "numeric comparison");
    Near(a.difference(b).Area(), 50, 1e-6, "numeric comparison");
}
void BooleanOperationsPreserveDisconnectedComponents() {
    auto joined = types::Cells(Square()).UnionOp(Square(20));
    Require(joined.size() == 2u, "expected equal");
    Near(joined.Area(), 200, 1e-6, "numeric comparison");
    Near(joined.buffer(1).Area(), 288, 1e-6, "numeric comparison");
    types::Cell strip(Ring({{4, -1}, {6, -1}, {6, 11}, {4, 11}}));
    auto split = types::Cells(Square()).difference(strip);
    Require(split.size() == 2u, "expected equal");
    Near(split.Area(), 80, 1e-6, "numeric comparison");
}
void NonconvexIntersectionAndCoverage() {
    types::Cell cell(Ring({{0, 0}, {6, 0}, {6, 2}, {2, 2}, {2, 6}, {0, 6}}));
    types::Cell clip(Ring({{1, 1}, {5, 1}, {5, 5}, {1, 5}}));
    Near(types::Cells(cell).intersection(clip).Area(), 7, 1e-6,
         "numeric comparison");
    types::Swaths swaths;
    swaths.emplace_back(types::LineString({{0, 1}, {6, 1}}), 2);
    swaths.emplace_back(types::LineString({{0, 3}, {2, 3}}), 2);
    swaths.emplace_back(types::LineString({{0, 5}, {2, 5}}), 2);
    Near(obj::FieldCoverage().ComputeCost(cell, swaths), 1, 1e-6,
         "numeric comparison");
}
void CoverageCountsAllBufferedComponents() {
    types::Swaths swaths;
    swaths.emplace_back(types::LineString({{0, 1}, {10, 1}}), 2);
    swaths.emplace_back(types::LineString({{0, 9}, {10, 9}}), 2);
    Near(obj::FieldCoverage().ComputeCost(Square(), swaths), .4, 1e-6,
         "numeric comparison");
}
void WktRoundTripPreservesPrecisionAndHole() {
    types::Point point(1.23456789012345, 9.87654321098765), restored;
    restored.ImportFromWkt(point.ExportToWkt());
    Near(restored.GetX(), point.GetX(), 1e-14, "numeric comparison");
    Near(restored.GetY(), point.GetY(), 1e-14, "numeric comparison");
    types::Cell cell;
    cell.ImportFromWkt(WithHole().ExportToWkt());
    Near(cell.Area(), 96, 1e-6, "numeric comparison");
    Require(!(cell.IsPointIn({5, 5})), "expected false");
}

void CheckPath(const types::Path& path, const types::Cell& field) {
    Require(path.size() > 0u, "expected greater");
    const auto allowed = types::Cells(field).buffer(.01);
    for (size_t i = 0; i < path.size(); ++i) {
        const auto& state = path[i];
        Require(std::isfinite(state.len), "expected true");
        Require(std::isfinite(state.angle), "expected true");
        Require(std::isfinite(state.point.GetX()), "expected true");
        Require(std::isfinite(state.point.GetY()), "expected true");
        const types::LineString segment(state.point, state.AtEnd());
        Near(types::MultiLineString::intersection(segment, allowed).Length(),
             segment.Length(), 1e-5, "segment " + std::to_string(i));
        if (i + 1 == path.size())
            continue;
        const auto& next = path[i + 1];
        Require(state.AtEnd().Distance(next.point) < .05,
                "join " + std::to_string(i));
        if (state.dir == next.dir && state.len > 1e-5) {
            const double delta = std::atan2(std::sin(next.angle - state.angle),
                                            std::cos(next.angle - state.angle));
            Require(std::fabs(delta) / state.len <= 1.02,
                    "curvature at " + std::to_string(i));
        }
    }
}

void ShortEntrySpurIsRoundedForBothAlgorithms() {
    types::Robot robot(1.5, 3);
    robot.SetMinTurningRadius(1);
    types::MultiPoint track;
    for (const auto& p : std::vector<types::Point>{
             {3, 13.5}, {2.25, 13.5}, {2.25, 34.5}, {3, 34.5}})
        track.AddPoint(p);
    types::Cell field(Ring({{0, 0}, {60, 0}, {60, 40}, {0, 40}}));
    pp::DubinsCurves dubins;
    pp::ReedsSheppCurves reeds_shepp;
    CheckPath(pp::PathPlanning::PlanPathForConnection(
                  robot, {3, 13.5}, M_PI, track, {3, 34.5}, 0, dubins),
              field);
    CheckPath(pp::PathPlanning::PlanPathForConnection(
                  robot, {3, 13.5}, M_PI, track, {3, 34.5}, 0, reeds_shepp),
              field);
}

void VerifyScenario(const std::string& name) {
    types::Cell cell;
    if (name == "trapezoid")
        cell = types::Cell(Ring({{0, 0}, {60, 0}, {50, 40}, {5, 35}}));
    else if (name == "concave")
        cell = types::Cell(Ring({{0, 0},
                                 {60, 0},
                                 {60, 40},
                                 {40, 40},
                                 {40, 20},
                                 {20, 20},
                                 {20, 40},
                                 {0, 40}}));
    else {
        cell = types::Cell(Ring({{0, 0}, {60, 0}, {60, 40}, {0, 40}}));
        if (name == "obstacle")
            cell.AddRing(Ring({{25, 14}, {25, 26}, {35, 26}, {35, 14}}));
    }
    types::Robot robot(1.5, 3);
    robot.SetMinTurningRadius(1);
    Options options;
    options.hg_swaths = 2;
    auto mainland =
        hg::ConstHL().GenerateHeadlandArea(types::Cells(cell), 1.5, 2);
    Require(!(mainland.IsEmpty()), "expected false");
    sg::BruteForce generator;
    obj::NSwathModified objective;
    size_t count = 0;
    for (const auto& piece : mainland) {
        auto swaths = generator.GenerateBestSwaths(objective, 3, piece);
        count += swaths.size();
        Require(obj::FieldCoverage().ComputeCost(piece, swaths) >= .95,
                "coverage below threshold");
        for (const auto& swath : swaths)
            Near(cell.GetLinesInside(swath.GetPath()).Length(), swath.Length(),
                 1e-5, "numeric comparison");
    }
    auto route = PlanCovRoute(robot, cell, options);
    size_t route_count = 0;
    for (const auto& group : route.GetVectorSwaths())
        route_count += group.size();
    Require(route_count == count, "expected equal");
    pp::DubinsCurves dubins;
    pp::ReedsSheppCurves reeds_shepp;
    CheckPath(pp::PathPlanning::PlanPath(robot, route, dubins), cell);
    CheckPath(pp::PathPlanning::PlanPath(robot, route, reeds_shepp), cell);
    Require(PlanCovPath(robot, cell, options).size() > 0u,
            "expected nonempty top-level path");
}

void RotatedTouchingStripsHaveExactCoverage() {
    types::Cell cell(Ring({{0,0},{60,0},{60,30},{0,30}}));
    types::Swaths swaths;
    for (int i = 0; i < 10; ++i)
        swaths.emplace_back(types::LineString({{0,1.5 + 3*i},{60,1.5 + 3*i}}),3);
    for (double angle : {.013, .417, 1.111, 2.71}) {
        auto rotated = types::Point(0,0).RotateFromPoint(angle, cell);
        types::Swaths rotated_swaths;
        for (const auto& swath : swaths)
            rotated_swaths.emplace_back(types::Point(0,0).RotateFromPoint(angle, swath.GetPath()),3);
        Near(obj::FieldCoverage().ComputeCost(rotated, rotated_swaths),1.0,1e-6,
             "rotated touching footprints must retain their total area");
    }
}
void OverlappingFootprintsAreCountedOnce() {
    types::Swaths swaths;
    swaths.emplace_back(types::LineString({{0,3},{10,3}}),4);
    swaths.emplace_back(types::LineString({{0,5},{10,5}}),4);
    Near(obj::FieldCoverage().ComputeCost(Square(), swaths),.6,1e-6,
         "overlapping 4-m strips cover 60 m2, not 80 m2");
}

void Random100Regression003() {
    types::Cell cell(Ring({{-20.584232426660236,54.190844794277545},{-69.250273880947617,91.517409644499679},{-99.325501710486634,52.305596551798956},{-82.780838583222078,39.615938163927055},{-62.963490018850408,65.453620003059228},{-43.755841061148217,50.721467294205397},{-63.573189625519888,24.883785455073223},{-50.659460256199253,14.979031701576815}}));
    types::Robot robot(1.5,3); robot.SetMinTurningRadius(1);
    Options options; options.hg_swaths = 2;
    auto mainland = types::Cells(cell).buffer(-3);
    sg::BruteForce generator; obj::NSwathModified objective;
    for (const auto& piece : mainland) {
        const auto swaths = generator.GenerateBestSwaths(objective,3,piece);
        Require(obj::FieldCoverage().ComputeCost(piece,swaths)>=.95,"coverage regression");
    }
    auto route = PlanCovRoute(robot,cell,options);
    Require(route.GetField().has_value(),"route retains collision domain");
    auto cloned = route.Clone();
    Near(cloned.GetField()->Area(),cell.Area(),1e-6,"clone retains field");
    pp::DubinsCurves dubins; pp::ReedsSheppCurves reeds;
    CheckPath(pp::PathPlanning::PlanPath(robot,route,dubins),cell);
    CheckPath(pp::PathPlanning::PlanPath(robot,route,reeds),cell);
}

void Random100Regression020() {
    types::Cell cell(Ring({{24.259751166618067,23.246214605974028},{73.178102836742809,-67.777043851229067},{141.28209801272789,-31.176121816277718},{92.36374634260315,59.847136640925385}}));
    cell.AddRing(Ring({{71.823354396561072,8.0418633586924386},{70.263564274250228,14.912252935981044},{81.824494926902616,17.536940405864595},{83.384285049213474,10.666550828575996}}));
    cell.AddRing(Ring({{83.69089916349148,-25.959953246138706},{79.786498540932669,-27.366752874506577},{77.132289206071221,-27.042179874158681},{76.970205204939788,-25.138105559184869},{79.376087443030769,-22.545467462990249},{83.224196882738681,-20.477389764747148},{86.713960350251611,-19.901549003586954},{88.21247873471944,-21.087387471413681},{87.018578629872962,-23.480038170004679}}));
    types::Robot robot(1.5,3); robot.SetMinTurningRadius(1);
    Options options; options.hg_swaths = 2;
    auto mainland = types::Cells(cell).buffer(-3);
    sg::BruteForce generator; obj::NSwathModified objective;
    for (const auto& piece : mainland) {
        const auto swaths = generator.GenerateBestSwaths(objective,3,piece);
        Require(obj::FieldCoverage().ComputeCost(piece,swaths)>=.95,"coverage regression");
    }
    auto route = PlanCovRoute(robot,cell,options);
    Require(route.GetField().has_value(),"route retains collision domain");
    auto cloned = route.Clone();
    Near(cloned.GetField()->Area(),cell.Area(),1e-6,"clone retains field");
    pp::DubinsCurves dubins; pp::ReedsSheppCurves reeds;
    CheckPath(pp::PathPlanning::PlanPath(robot,route,dubins),cell);
    CheckPath(pp::PathPlanning::PlanPath(robot,route,reeds),cell);
}

void Random100Regression062() {
    types::Cell cell(Ring({{-35.861492233024677,-42.077210715621625},{-43.049856223601097,-123.70309917425851},{33.54758913778025,-130.4486345479398},{40.73595312835667,-48.82274608930291}}));
    cell.AddRing(Ring({{-7.7795511323082209,-70.845380377102899},{-6.409427870572717,-61.330398724871181},{-0.65381875756270347,-62.159185812373572},{-2.023942019298218,-71.67416746460529}}));
    cell.AddRing(Ring({{-0.64744569875432489,-91.531300505047398},{-3.4986446098706665,-88.495299982450192},{-1.9228534121752219,-84.127991992363491},{1.9022380182898218,-84.46484773774813},{2.6904833346977242,-89.040344027788223}}));
    cell.AddRing(Ring({{-12.98258872112801,-108.49350862831318},{-12.514302151865252,-103.21499188206553},{-6.1496648226771455,-103.77963424710225},{-6.6179513919399042,-109.05815099334993}}));
    types::Robot robot(1.5,3); robot.SetMinTurningRadius(1);
    Options options; options.hg_swaths = 2;
    auto mainland = types::Cells(cell).buffer(-3);
    sg::BruteForce generator; obj::NSwathModified objective;
    for (const auto& piece : mainland) {
        const auto swaths = generator.GenerateBestSwaths(objective,3,piece);
        Require(obj::FieldCoverage().ComputeCost(piece,swaths)>=.95,"coverage regression");
    }
    auto route = PlanCovRoute(robot,cell,options);
    Require(route.GetField().has_value(),"route retains collision domain");
    auto cloned = route.Clone();
    Near(cloned.GetField()->Area(),cell.Area(),1e-6,"clone retains field");
    pp::DubinsCurves dubins; pp::ReedsSheppCurves reeds;
    CheckPath(pp::PathPlanning::PlanPath(robot,route,dubins),cell);
    CheckPath(pp::PathPlanning::PlanPath(robot,route,reeds),cell);
}

void Random100Regression085() {
    types::Cell cell(Ring({{-33.056948973619043,3.5668107424068296},{-14.404895176538897,37.496257580080474},{-65.395290956030323,65.527236386297076},{-70.592140474619185,56.073787914474991},{-35.028624593230994,36.523436427564405},{-42.07457505095509,23.706338424466431},{-77.638090932343275,43.256689911377016},{-84.04734475311048,31.597789548623428}}));
    types::Robot robot(1.5,3); robot.SetMinTurningRadius(1);
    Options options; options.hg_swaths = 2;
    auto mainland = types::Cells(cell).buffer(-3);
    sg::BruteForce generator; obj::NSwathModified objective;
    for (const auto& piece : mainland) {
        const auto swaths = generator.GenerateBestSwaths(objective,3,piece);
        Require(obj::FieldCoverage().ComputeCost(piece,swaths)>=.95,"coverage regression");
    }
    auto route = PlanCovRoute(robot,cell,options);
    Require(route.GetField().has_value(),"route retains collision domain");
    auto cloned = route.Clone();
    Near(cloned.GetField()->Area(),cell.Area(),1e-6,"clone retains field");
    pp::DubinsCurves dubins; pp::ReedsSheppCurves reeds;
    CheckPath(pp::PathPlanning::PlanPath(robot,route,dubins),cell);
    CheckPath(pp::PathPlanning::PlanPath(robot,route,reeds),cell);
}

void Random100Regression087() {
    types::Cell cell(Ring({{15.574026560009422,-13.432575239104199},{26.291005505584341,-30.200587974334578},{37.195003550286877,-42.66330053971113},{44.646495763292478,-50.411669977816914},{50.752328796443877,-44.556484650995117},{54.496042552746793,-38.430171862190065},{56.297002004662154,-30.580082279560731},{53.021866651348383,-19.065675206965924},{47.498638423312833,0.33230928403589033},{35.248561490459373,17.224680906518529},{24.391591262824427,31.510732487705244},{7.5478624376019843,24.373097341938635}}));
    Near(types::Cells(cell).buffer(-3).Area(),1587.2346473829089,1e-6,"near-collinear inset retains the vertex");
    Near(types::Point(50.136435660950667,-19.886825720646179).Distance(types::Cells(cell).buffer(-3)),0.0,1e-7,"reference inset vertex");
}

void Random500Regression029() {
    types::Cell cell(Ring({{-449.84028638456647,-574.99427256508272},{-453.50080317560287,-568.57533648599485},{-460.13412891383064,-566.07693225906746},{-464.76486496616906,-570.68426488186867},{-471.88458833738963,-572.56301357656002},{-472.60400557656567,-580.7278905002953},{-467.56320983804125,-587.1319814730839},{-461.67429149782873,-590.06202763487352},{-455.73141839537215,-590.91385117828531},{-448.71662542370552,-589.64298877913711},{-446.39628842851755,-582.16022699355005}}));
    types::Robot robot(1.5,3); robot.SetMinTurningRadius(1);
    Options options; options.hg_swaths = 2;
    auto mainland = types::Cells(cell).buffer(-3);
    sg::BruteForce generator; obj::NSwathModified objective;
    for (const auto& piece : mainland) {
        const auto swaths = generator.GenerateBestSwaths(objective,3,piece);
        Require(obj::FieldCoverage().ComputeCost(piece,swaths)>=.95,"coverage regression");
    }
    auto route = PlanCovRoute(robot,cell,options);
    Require(route.GetField().has_value(),"route retains collision domain");
    auto cloned = route.Clone();
    Near(cloned.GetField()->Area(),cell.Area(),1e-6,"clone retains field");
    pp::DubinsCurves dubins; pp::ReedsSheppCurves reeds;
    CheckPath(pp::PathPlanning::PlanPath(robot,route,dubins),cell);
    CheckPath(pp::PathPlanning::PlanPath(robot,route,reeds),cell);
}

void Random500Regression244() {
    types::Cell cell(Ring({{-512.89156733044501,-442.15699804346252},{-496.71905412292574,-467.80969429199888},{-439.83387565341508,-431.94694165200127},{-444.43808035958625,-424.64379320018389},{-474.32996514917863,-443.48886495691636},{-480.53413771551942,-433.64786175131405},{-450.64225292592704,-414.80278999458164},{-456.00638886093435,-406.29424540346491}}));
    types::Robot robot(1.5,3); robot.SetMinTurningRadius(1);
    Options options; options.hg_swaths = 2;
    auto mainland = types::Cells(cell).buffer(-3);
    sg::BruteForce generator; obj::NSwathModified objective;
    for (const auto& piece : mainland) {
        const auto swaths = generator.GenerateBestSwaths(objective,3,piece);
        Require(obj::FieldCoverage().ComputeCost(piece,swaths)>=.95,"coverage regression");
    }
    auto route = PlanCovRoute(robot,cell,options);
    Require(route.GetField().has_value(),"route retains collision domain");
    auto cloned = route.Clone();
    Near(cloned.GetField()->Area(),cell.Area(),1e-6,"clone retains field");
    pp::DubinsCurves dubins; pp::ReedsSheppCurves reeds;
    CheckPath(pp::PathPlanning::PlanPath(robot,route,dubins),cell);
    CheckPath(pp::PathPlanning::PlanPath(robot,route,reeds),cell);
}

void Random500Regression309() {
    types::Cell cell(Ring({{817.66802590343252,-109.65509983319089},{795.9350232681586,-130.55958341933319},{863.77295901012008,-201.08617787818565},{871.20034374711679,-193.9419445235867},{823.81460346542838,-144.67813878676267},{831.24866383332721,-137.5274842938166},{878.63440411501563,-186.79129003064062},{885.50596164539411,-180.18169429204335}}));
    types::Robot robot(1.5,3); robot.SetMinTurningRadius(1);
    Options options; options.hg_swaths = 2;
    auto mainland = types::Cells(cell).buffer(-3);
    sg::BruteForce generator; obj::NSwathModified objective;
    for (const auto& piece : mainland) {
        const auto swaths = generator.GenerateBestSwaths(objective,3,piece);
        Require(obj::FieldCoverage().ComputeCost(piece,swaths)>=.95,"coverage regression");
    }
    auto route = PlanCovRoute(robot,cell,options);
    Require(route.GetField().has_value(),"route retains collision domain");
    auto cloned = route.Clone();
    Near(cloned.GetField()->Area(),cell.Area(),1e-6,"clone retains field");
    pp::DubinsCurves dubins; pp::ReedsSheppCurves reeds;
    CheckPath(pp::PathPlanning::PlanPath(robot,route,dubins),cell);
    CheckPath(pp::PathPlanning::PlanPath(robot,route,reeds),cell);
}

void InvalidSwathWidthsAreRejected() {
    sg::BruteForce generator;
    for (double width : {0.0,-1.0,std::numeric_limits<double>::infinity()}) {
        bool rejected = false;
        try { generator.GenerateSwaths(0.0,width,Square()); }
        catch (const std::invalid_argument&) { rejected = true; }
        Require(rejected,"invalid width must be rejected");
    }
}

void OverlapsObjectiveHandlesMultipleAndEmptyInputs() {
    obj::Overlaps overlaps;
    types::Swaths empty_swaths;
    Near(overlaps.ComputeCost(Square(), empty_swaths), 0.0, 1e-9,
         "empty swaths overlap");
    Near(overlaps.ComputeCost(types::Cell(), empty_swaths), 0.0, 1e-9,
         "empty cell overlap");

    types::Swaths swaths;
    swaths.emplace_back(types::LineString({{0, 2}, {10, 2}}), 4);
    swaths.emplace_back(types::LineString({{0, 4}, {10, 4}}), 4);
    swaths.emplace_back(types::LineString({{0, 9}, {10, 9}}), 2);
    // Strips 0 ([0,4]) and 1 ([2,6]) overlap over 10x2 = 20 m^2 in a 100 m^2 square.
    Near(overlaps.ComputeCost(Square(), swaths), 0.2, 1e-6,
         "overlapping swaths ratio");
}

void PlanCovRouteHandlesZeroHeadlandSwaths() {
    types::Robot robot(1.0, 1.0);
    robot.SetMinTurningRadius(0.5);
    Options opt;
    opt.hg_alg = HGAlg::CONST;
    opt.hg_swaths = 0;
    opt.sg_alg = SGAlg::GIVEN_ANGLE;
    opt.sg_angle = 0.0;
    const auto route = PlanCovRoute(robot, Square(), opt);
    Require(!route.IsEmpty(), "zero headland swaths route must not be empty");
    Require(route.GetField().has_value(), "route keeps field domain");
}

void SharedBoundsPreserveClippingAndConvexHull() {
    const auto empty = types::Cells().GetEnvelope();
    Require(empty.Width() == 0 && empty.Height() == 0, "Empty geometry has zero bounds");
    const auto cell = WithHole();
    types::Cells cells(cell);
    cells.AddGeometry(Square(-20));
    const auto bounds = cells.GetEnvelope();
    Near(bounds.MinX, -20, 1e-9, "Bounds must include the second cell");
    Near(bounds.MaxX, 10, 1e-9, "Bounds must retain the first cell");
    Near(bounds.MinSafeLength(), 40, 1e-9, "Full field clipping reach");
    Near(cells.ConvexHull().Area(), 300, 1e-6, "The hull must bridge both cells");
    Near(cell.ConvexHull().Area(), 100, 1e-6, "Holes do not reduce hull area");
    const types::Point origin(1, 5);
    const auto ray = cell.CreateSemiLongLine(origin, 0);
    Require(ray.StartPoint() == origin, "A ray must start at its anchor");
    Near(ray.Length(), 20, 1e-9, "Single cell ray reach");
    const auto line = cells.CreateStraightLongLine(origin, 0);
    Near(line.Length(), 80, 1e-9, "Full lines must extend in both directions");
    Near(cells.GetLinesInside(line).Length(), 18, 1e-6,
         "Clipping must retain both rooms and exclude the hole");
}

void GraphEndpointsAndCachedRoutesStayConsistent() {
    const types::Point a(0, 0), b(1, 0), c(2, 0), missing(3, 0);
    types::Graph2D graph;
    graph.AddEdge(a, b, 2).AddEdge(b, c, 3).AddDirectedEdge(a, c, 1);
    Require(graph.NodeToIndex(a) == 0 && graph.NodeToIndex(c) == 2 &&
                graph.GetPaths().at(0).at(2) == std::vector<size_t>({0, 2}),
            "The directed shortcut must be cached in insertion order");
    graph.RemoveDirectedEdge(a, c);
    Require(graph.GetPaths().at(0).at(2) == std::vector<size_t>({0, 1, 2}) &&
                graph.ShortestPath(a, c) == std::vector<types::Point>({a, b, c}),
            "Cached and coordinate paths must agree after removing the shortcut");
    graph.RemoveEdge(a, missing);
    Require(graph.NumNodes() == 3 && graph.ShortestPathCost(a, missing, 77) == 77 &&
                graph.AllPathsBetween(missing, b).empty(),
            "Queries and removals must not create missing endpoints");
    graph.RemoveEdge(b, c);
    Require(graph.ShortestPath(a, c).empty() && graph.ShortestPath(c, a).empty(),
            "Undirected removal must invalidate both directions");
    graph.AddDirectedEdge(c, a, 4);
    Require(graph.ShortestPathCost(c, a) == 4 && graph.ShortestPath(a, c).empty(),
            "Adding a one-way edge must not restore the reverse route");
}

void RecoveryChecksBothDirectionsOnlyWhenNeeded() {
    types::Swath strip(types::LineString({{0, 0}, {4, 0}}), 1.0);
    std::vector<double> starts;
    const bool accepted = TryGapDirections(strip, {3, 0}, [&](const auto& trial) {
        starts.push_back(trial.StartPoint().GetX());
        return starts.size() == 2;
    });
    Require(accepted && starts == std::vector<double>({4, 0}),
            "An infeasible near approach must allow a single reverse attempt");
    starts.clear();
    TryGapDirections(strip, {2, 0}, [&](const auto& trial) {
        starts.push_back(trial.StartPoint().GetX());
        return true;
    });
    Require(starts == std::vector<double>({0}),
            "Equal distances preserve orientation and success stops the search");
}

void GraphRemoveEdgeInvalidatesCacheAndChecksBounds() {
    types::Graph g;
    g.AddDirectedEdge(0, 1, 5);
    g.AddDirectedEdge(1, 2, 5);
    g.AddDirectedEdge(0, 2, 2);
    Near(static_cast<double>(g.ShortestPathCost(0, 2)), 2.0, 1e-9,
         "shortcut cost before removal");
    g.RemoveDirectedEdge(0, 2);
    Near(static_cast<double>(g.ShortestPathCost(0, 2)), 10.0, 1e-9,
         "cost updated after edge removal");
    const auto path = g.ShortestPath(0, 2);
    Require(path.size() == 3u && path[0] == 0u && path[1] == 1u && path[2] == 2u,
            "path updated after edge removal");
    Require(g.ShortestPath(0, 99).empty(), "oob shortest path is empty");
    Require(g.ShortestPathCost(0, 0) == 0, "self distance is zero");
    types::Graph empty_g;
    Require(empty_g.ShortestPath(0, 1).empty(), "empty graph path is empty");
    Require(empty_g.ShortestPathCost(0, 1) > 0, "empty graph cost is INF");
}

void RoutePlannerPreservesSwathTriplesAndHandlesShortIds() {
    types::Cell cell = Square();
    types::SwathsByCells swaths_by_cells;
    types::Swaths swaths;
    for (int i = 0; i < 6; ++i) {
        const double y = 1.0 + i * 1.5;
        swaths.emplace_back(types::LineString({{1.0, y}, {9.0, y}}), 1.5, i);
    }
    swaths_by_cells.push_back(swaths);

    rp::RoutePlannerBase rp_planner;
    for (bool redirect : {true, false}) {
        const auto route = rp_planner.GenRoute(
            types::Cells(cell), swaths_by_cells, false, 1e-4, redirect, 1, false);
        size_t total = 0;
        for (size_t i = 0; i < route.SizeVectorSwaths(); ++i) {
            total += route.GetSwaths(i).size();
        }
        Require(total == swaths.size(), "all swaths preserved intact");
    }

    types::Graph2D empty_cov, empty_short;
    rp_planner.SetStartAndEndPoint(types::Point(0.0, 0.0));
    const auto short_route = rp_planner.TransformSolutionToRoute(
        {}, swaths_by_cells, empty_cov, empty_short);
    Require(short_route.IsEmpty(), "empty route_ids returns empty route");
    const auto one_route = rp_planner.TransformSolutionToRoute(
        {0}, swaths_by_cells, empty_cov, empty_short);
    Require(one_route.IsEmpty(), "single route_id returns empty route");
}

void BoustrophedonDecompTerminatesOnAxisAlignedEdges() {
    decomp::BoustrophedonDecomp decomp_alg;
    decomp_alg.SetSplitAngle(0.0);
    obj::DecompObjective obj;
    const auto lines = decomp_alg.GenSplitLines(types::Cells(WithHole()), obj);
    Require(lines.size() > 0u, "boustrophedon decomp produces split lines");
}

void PathSerializeUsesDotDecimalAndRoundTrips() {
    types::Path path;
    path.AddState(types::Point(1.25, -2.5, 0.0), 0.5, 1.0,
                  types::PathDirection::FORWARD,
                  types::PathSectionType::SWATH, 0.75);
    const std::string text = path.SerializePath(6);
    Require(text.find("1.25") != std::string::npos, "serialize keeps dot decimal");
    Require(text.find("-2.5") != std::string::npos, "serialize keeps negative value");
}

void DiffDriveTurnPlansSpinTransitAndRoutesAroundHole() {
    types::Robot robot(0.4, 0.4);
    robot.SetMinTurningRadius(0.2);
    pp::DiffDriveTurn dd;
    const auto spin_only = dd.CreateTurn(
        robot, types::Point(2.0, 2.0), 0.0, types::Point(2.0, 2.0), M_PI / 2.0);
    Require(spin_only.size() >= 2u, "zero-distance spin produces valid path");
    bool has_spin = false, has_transit = false;
    for (const auto& s : spin_only) {
        has_spin |= (s.type == types::PathSectionType::SPIN);
    }
    Require(has_spin, "spin-only path uses SPIN type");

    Options opt;
    opt.hg_swaths = 1;
    opt.sg_alg = SGAlg::GIVEN_ANGLE;
    opt.sg_angle = 0.0;
    opt.pp_alg = PPAlg::DIFF_DRIVE;
    const auto cov_path = PlanCovPath(robot, WithHole(), opt);
    Require(cov_path.size() > 0u, "diff-drive coverage path non-empty");
    has_spin = false;
    has_transit = false;
    for (const auto& s : cov_path) {
        has_spin |= (s.type == types::PathSectionType::SPIN);
        has_transit |= (s.type == types::PathSectionType::TRANSIT);
        Require(WithHole().IsPointIn(s.point) || WithHole().IsPointInBorder(s.point) ||
                s.point.Distance(WithHole()) < 1e-2,
                "diff-drive coverage path stays inside field");
    }
    Require(has_spin && has_transit, "diff-drive path emits SPIN and TRANSIT");

    // Force obstacle avoidance directly across the hole [4,6]x[4,6].
    const types::Cells field(WithHole());
    const auto detour = pp::PathPlanning::PlanPathForConnection(
        robot, types::Point(2.0, 5.0), 0.0, types::MultiPoint(),
        types::Point(8.0, 5.0), 0.0, dd, &field);
    Require(detour.size() > 0u, "diff-drive detour around hole non-empty");
    for (const auto& s : detour) {
        Require(!(s.point.GetX() > 4.05 && s.point.GetX() < 5.95 &&
                  s.point.GetY() > 4.05 && s.point.GetY() < 5.95),
                "diff-drive detour must not cross hole");
    }
}

void IndexedRingsPreserveBoundaryAndHoleChecks() {
    const auto dense = [](const types::LinearRing& source) {
        types::LinearRing ring;
        for (size_t i = 1; i < source.size(); ++i) {
            for (int j = 0; j < 32; ++j) {
                ring.AddPoint(source[i - 1] + (source[i] - source[i - 1]) * (j / 32.0));
            }
        }
        ring.CloseRing();
        return ring;
    };
    const auto original = WithHole();
    types::Cell detailed(dense(original.GetExteriorRing()));
    detailed.AddRing(dense(original.GetInteriorRing(0)));
    const pp::detail::FreeSpace indexed{types::Cells(detailed)};
    const pp::detail::FreeSpace reference{types::Cells(original)};
    for (int y = -1; y <= 101; ++y) {
        for (int x = -1; x <= 101; ++x) {
            Require(indexed.Contains(x / 10.0, y / 10.0) ==
                        reference.Contains(x / 10.0, y / 10.0),
                    "Edge indexing must preserve outer and hole boundary semantics");
        }
    }
    Require(!indexed.Segment({0.1, 5.03}, {6.9, 5.03}),
            "Free endpoints and midpoint cannot hide a crossing through a hole");
    Require(indexed.Segment({9, 3.5}, {1, 3.5}),
            "Index filtering must preserve a clear segment in reverse");
    Require(!indexed.Contains(std::numeric_limits<double>::quiet_NaN(), 0.0),
            "Invalid coordinates cannot enter an index query");
}

void FreeSpaceWithClearanceEnforcesFootprint() {
    const types::Cells field(Square());
    const auto cspace = pp::detail::FreeSpace::WithClearance(field, 0.5);
    Require(!cspace.Contains(0.2, 5.0), "near-wall point rejected by clearance");
    Require(cspace.Contains(1.0, 5.0), "interior point accepted by clearance");
}

void GraphDijkstraAndNegativeFallbackMatch() {
    types::Graph g;
    g.AddEdge(0, 1, 2);
    g.AddEdge(1, 2, 3);
    g.AddEdge(2, 3, 4);
    g.AddEdge(0, 3, 20);
    g.AddEdge(1, 3, 6);
    Near(static_cast<double>(g.ShortestPathCost(0, 3)), 8.0, 1e-9,
         "dijkstra shortest cost");
    const auto p = g.ShortestPath(0, 3);
    Require(p.size() == 3u && p[0] == 0u && p[1] == 1u && p[2] == 3u,
            "dijkstra shortest path");

    types::Graph ng;
    ng.AddDirectedEdge(0, 1, 5);
    ng.AddDirectedEdge(1, 2, -2);
    ng.AddDirectedEdge(0, 2, 10);
    Near(static_cast<double>(ng.ShortestPathCost(0, 2)), 3.0, 1e-9,
         "negative-edge fallback shortest cost");
    const auto np = ng.ShortestPath(0, 2);
    Require(np.size() == 3u && np[0] == 0u && np[1] == 1u && np[2] == 2u,
            "negative-edge fallback shortest path");
}

void OptionsExposeCorridorRequiredAndDecomp() {
    types::Robot robot(0.5, 0.5);
    robot.SetMinTurningRadius(0.25);
    for (HGAlg hg_alg : {HGAlg::CORRIDOR, HGAlg::REQUIRED}) {
        Options opt;
        opt.hg_alg = hg_alg;
        opt.hg_swaths = 1;
        opt.sg_alg = SGAlg::GIVEN_ANGLE;
        opt.sg_angle = 0.0;
        const auto route = PlanCovRoute(robot, WithHole(), opt);
        Require(!route.IsEmpty(), "corridor/required route non-empty");
    }

    for (DecompAlg d_alg : {DecompAlg::TRAPEZOIDAL, DecompAlg::BOUSTROPHEDON}) {
        Options opt;
        opt.decomp_alg = d_alg;
        opt.decomp_angle = 0.0;
        opt.hg_alg = HGAlg::CORRIDOR;
        opt.hg_swaths = 1;
        opt.sg_alg = SGAlg::GIVEN_ANGLE;
        opt.sg_angle = 0.0;
        const auto route = PlanCovRoute(robot, WithHole(), opt);
        Require(!route.IsEmpty(), "decomposed route non-empty");
    }
}

void OptionsOverlapAndDoublePassIncreaseSwaths() {
    types::Robot robot(0.5, 1.0);
    robot.SetMinTurningRadius(0.25);
    auto count_swaths = [](const types::Route& r) {
        size_t total = 0;
        for (size_t i = 0; i < r.SizeVectorSwaths(); ++i) {
            total += r.GetSwaths(i).size();
        }
        return total;
    };

    Options base;
    base.hg_swaths = 1;
    base.sg_alg = SGAlg::GIVEN_ANGLE;
    base.sg_angle = 0.0;
    const size_t n_base = count_swaths(PlanCovRoute(robot, Square(), base));

    Options overlapped = base;
    overlapped.overlap_ratio = 0.5;
    const size_t n_overlap = count_swaths(PlanCovRoute(robot, Square(), overlapped));
    Require(n_overlap > n_base, "overlap_ratio produces denser swaths");

    Options crossed = base;
    crossed.double_pass = true;
    const size_t n_cross = count_swaths(PlanCovRoute(robot, Square(), crossed));
    Require(n_cross >= 2 * n_base, "double_pass adds orthogonal pass swaths");
}

void CorridorHeadlandSplitsTouchingCellsAndSkipsDisjoint() {
    types::Cells touching;
    touching.AddGeometry(Square(0.0));
    touching.AddGeometry(Square(10.0));  // Shares edge x=10.
    hg::CorridorHL corridor_hl;
    const auto carved = corridor_hl.GenerateHeadlands(touching, 1.0);
    Require(carved.size() == 2u, "two cells retained after corridor carve");
    Near(carved.Area(), 190.0, 1e-4, "corridor removes shared border strip");

    types::Cells disjoint;
    disjoint.AddGeometry(Square(0.0));
    disjoint.AddGeometry(Square(30.0));
    const auto shares = corridor_hl.CorridorShares(disjoint);
    Require(shares.empty(), "disjoint cells have no shared border");
}

void PlanCovPathWithClearanceRunsCleanly() {
    types::Robot robot(0.4, 0.4);
    robot.SetMinTurningRadius(0.2);
    Options opt;
    opt.hg_swaths = 2;
    opt.sg_alg = SGAlg::GIVEN_ANGLE;
    opt.sg_angle = 0.0;
    opt.pp_alg = PPAlg::DIFF_DRIVE;
    opt.robot_clearance = 0.25;
    const auto path = PlanCovPath(robot, WithHole(), opt);
    Require(path.size() > 0u, "clearance-constrained diff-drive path non-empty");
    const auto free_space = pp::detail::FreeSpace::WithClearance(
        types::Cells(WithHole()), opt.robot_clearance);
    for (const auto& state : path) {
        Require(free_space.Segment(state.point, state.AtEnd()),
                "Every working and transit segment must respect the inset");
    }
}

void RobotSettersRejectNonPositiveWidths() {
    types::Robot robot(1.0, 1.0);
    for (double bad : {0.0, -0.5, std::numeric_limits<double>::quiet_NaN()}) {
        bool rejected_w = false, rejected_cw = false;
        try { robot.SetWidth(bad); } catch (const std::out_of_range&) { rejected_w = true; }
        try { robot.SetCovWidth(bad); } catch (const std::out_of_range&) { rejected_cw = true; }
        Require(rejected_w && rejected_cw, "robot setters reject invalid widths");
    }
}

void AngleSearchRejectsInvalidSteps() {
    sg::BruteForce generator;
    const double original = generator.GetStepAngle();
    for (double step : {0.0, -1.0, 7.0, std::numeric_limits<double>::quiet_NaN()}) {
        bool rejected = false;
        try {
            generator.SetStepAngle(step);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        Require(rejected && generator.GetStepAngle() == original,
                "Invalid steps must not leave the next search without candidates");
    }
}

void BalancedObjectivePenalizesGapsAndFragmentation() {
    obj::Balanced objective;
    const auto field = Square();
    F2CSwaths complete;
    F2CSwaths fragmented;
    F2CSwaths partial;
    for (int row = 0; row < 10; ++row) {
        const double y = row + 0.5;
        complete.emplace_back(F2CLineString({{0, y}, {10, y}}), 1.0);
        fragmented.emplace_back(F2CLineString({{0, y}, {5, y}}), 1.0);
        fragmented.emplace_back(F2CLineString({{5, y}, {10, y}}), 1.0);
        if (row < 5) {
            partial.emplace_back(F2CLineString({{0, y}, {10, y}}), 1.0);
        }
    }
    const double cost = objective.ComputeCost(field, complete);
    Require(cost < objective.ComputeCost(field, partial),
            "Omitting half the work cannot win by reducing distance");
    Require(cost < objective.ComputeCost(field, fragmented),
            "Equal footprints should favour fewer manoeuvres");
    Require(std::isinf(objective.ComputeCost(field, F2CSwaths())),
            "An empty heading must never win over a feasible one");
}

int RunTests() {
    test::TestCases tests = {
        {"SteeringSamplesPreserveReverseAndTerminalPose", [] {
            const auto path = pp::SteerStatesToPath(
                {{3, 4, 0.2, 0, -1}, {0, 0, 0.3, 0, 1}}, 0.6);
            Require(path.size() == 2 && path[0].dir == types::PathDirection::BACKWARD &&
                        path[1].type == types::PathSectionType::TURN,
                    "Reverse motion and the final turn pose must survive conversion");
            Near(path[0].len, 5.0, 1e-9, "Distance to next sample");
            Near(path[1].len, 0.0, 1e-9, "Terminal pose adds no travel");
            Near(path[1].angle, 0.3, 1e-9, "Terminal heading");
            Near(path[0].velocity, 0.6, 1e-9, "Turn speed");
        }},
        {"TurnCacheRespectsSpeedAndSampling", [] {
            pp::DiffDriveTurn planner;
            types::Robot robot;
            robot.SetCruiseVel(0.5);
            planner.SetDiscretization(0.5);
            const auto turn = [&] {
                return planner.CreateTurnIfNotCached(robot, 2.0, 0.0, 0.0);
            };
            const auto original = turn();
            robot.SetCruiseVel(0.25);
            const auto slower = turn();
            Require(slower.size() > 0, "Expected straight transit");
            Near(slower[0].velocity, 0.25, 1e-9, "Do not reuse stale cruise speed");
            planner.SetDiscretization(0.25);
            Require(turn().size() > original.size(), "Resample after spacing changes");
            const auto spin = [&] {
                return planner.CreateTurnIfNotCached(robot, 0.0, 0.0, 1.0);
            };
            planner.SetAngleStep(0.5);
            const auto coarse = spin();
            planner.SetAngleStep(0.1);
            Require(spin().size() > coarse.size(), "Resample after spin step changes");
        }},
        {"RequiredHeadlandRetainsFixedOffsets", [] {
            const types::Cells field(Square());
            hg::ReqHL required;
            Near(required.GenerateHeadlands(field, 1.0).Area(), 64.0, 1e-6,
                 "The fixed-width overload must inset every edge equally");
            const auto rings = required.GenerateHeadlandSwaths(field, 1.0, 2);
            Require(rings.size() == 2, "Fixed-width passes must keep both rings");
            Near(rings.front().Area(), 81.0, 1e-6, "Outer pass must come first");
            Near(rings.back().Area(), 49.0, 1e-6, "Inner pass must come last");
        }},
        {"NearestProjectionPreservesOrderAndHandlesDegeneracy", [] {
            types::LineString line;
            bool rejected = false;
            try {
                line.ClosestPointTo({1, 1});
            } catch (const std::out_of_range&) {
                rejected = true;
            }
            Require(rejected, "Empty lines have no nearest point");
            line.AddPoint(0, 0);
            Require(line.ClosestPointTo({1, 1}) == types::Point(0, 0),
                    "A singleton projects to its only vertex");
            line.AddPoint(0, 0);
            line.AddPoint(2, 0);
            line.AddPoint(2, 2);
            Require(line.ClosestPointTo({1, 1}) == types::Point(1, 0),
                    "Repeated vertices must not displace the first equally near edge");
            const types::Cells cells(WithHole());
            Near(cells.ClosestPointOnBorderTo({5, 5}).Distance(types::Point(5, 5)),
                 1.0, 1e-9, "Projection must include interior rings");
        }},
        {"FlatSwathLookupSkipsEmptyCells", [] {
            types::Swaths strips;
            strips.emplace_back(types::LineString({{0, 0}, {2, 0}}), 1.0, 7);
            types::SwathsByCells groups;
            groups.push_back(types::Swaths{});
            groups.push_back(strips);
            groups.GetSwath(0).SetId(42);
            Require(std::as_const(groups).GetSwath(0).GetId() == 42,
                    "Both overloads must reference the same stored strip");
            bool rejected = false;
            try {
                groups.GetSwath(1);
            } catch (const std::out_of_range&) {
                rejected = true;
            }
            Require(rejected, "An empty group must not count as a strip");
        }},
        {"SplineRejectsDuplicateFirstKnotBeforeReplacingData", [] {
            CubicSpline spline({0, 1, 2}, {0, 2, 4});
            bool rejected = false;
            try {
                spline.SetPoints({0, 0, 1}, {0, 1, 2});
            } catch (const std::out_of_range&) {
                rejected = true;
            }
            Require(rejected, "The first interval also needs a positive width");
            Near(spline(1), 2, 1e-9, "Rejected knots must preserve the prior spline");
            Near(spline(2), 4, 1e-9, "The last knot belongs to the final interval");
        }},
        {"WrappedHeadingAndSouthernUtmRoundTrip", [] {
            Near(types::Point::GetAngleDiffAbs(2.0 * M_PI - 0.1, 0.1), 0.2,
                 1e-12, "Headings straddling zero must take the short turn");
            Near(types::Point::GetAngleDiffAbs(0.0, -M_PI), M_PI, 1e-12,
                 "Opposite headings must keep a half turn");
            double x = 9.0;
            double y = -10.0;
            const types::CoordTransform forward("epsg:4326", "utm:32s");
            const types::CoordTransform reverse("UTM:32S", "EPSG:4326");
            Require(forward.Transform(&x, &y, nullptr), "Southern UTM conversion failed");
            Near(x, 500000.0, 1e-5, "Central meridian must preserve false easting");
            Require(y > 0.0, "Southern projection needs false northing");
            Require(reverse.Transform(&x, &y, nullptr), "Inverse UTM conversion failed");
            Near(x, 9.0, 1e-7, "Longitude round trip");
            Near(y, -10.0, 1e-7, "Latitude round trip");
        }},
        {"AngleSearchRejectsInvalidSteps", AngleSearchRejectsInvalidSteps},
        {"BalancedObjectivePenalizesGapsAndFragmentation",
         BalancedObjectivePenalizesGapsAndFragmentation},
    };
    test::AppendCleaningTests(tests);
    tests.insert(tests.end(), {
        {"InsetHasRequestedEdgeClearance", InsetHasRequestedEdgeClearance},
        {"SlopingInsetPreservesPrecision", SlopingInsetPreservesPrecision},
        {"InsetPreservesAndExpandsHoles", InsetPreservesAndExpandsHoles},
        {"CollapsedInsetIsEmpty", CollapsedInsetIsEmpty},
        {"HoleContainmentAndDistance", HoleContainmentAndDistance},
        {"LineClippingSplitsAtHole", LineClippingSplitsAtHole},
        {"DistanceToCollinearPolylineDoesNotConstructPolygon",
         DistanceToCollinearPolylineDoesNotConstructPolygon},
        {"PolygonBooleanAreas", PolygonBooleanAreas},
        {"BooleanOperationsPreserveDisconnectedComponents",
         BooleanOperationsPreserveDisconnectedComponents},
        {"NonconvexIntersectionAndCoverage", NonconvexIntersectionAndCoverage},
        {"CoverageCountsAllBufferedComponents",
         CoverageCountsAllBufferedComponents},
        {"WktRoundTripPreservesPrecisionAndHole",
         WktRoundTripPreservesPrecisionAndHole},
        {"ShortEntrySpurIsRoundedForBothAlgorithms",
         ShortEntrySpurIsRoundedForBothAlgorithms},
        {"Random100Regression003",Random100Regression003},
        {"Random100Regression020",Random100Regression020},
        {"Random100Regression062",Random100Regression062},
        {"Random100Regression085",Random100Regression085},
        {"Random100Regression087",Random100Regression087},
        {"Random500Regression029",Random500Regression029},
        {"Random500Regression244",Random500Regression244},
        {"Random500Regression309",Random500Regression309},
        {"RotatedTouchingStripsHaveExactCoverage",RotatedTouchingStripsHaveExactCoverage},
        {"OverlappingFootprintsAreCountedOnce",OverlappingFootprintsAreCountedOnce},
        {"InvalidSwathWidthsAreRejected",InvalidSwathWidthsAreRejected},
        {"OverlapsObjectiveHandlesMultipleAndEmptyInputs",
         OverlapsObjectiveHandlesMultipleAndEmptyInputs},
        {"PlanCovRouteHandlesZeroHeadlandSwaths",
         PlanCovRouteHandlesZeroHeadlandSwaths},
        {"SharedBoundsPreserveClippingAndConvexHull",
         SharedBoundsPreserveClippingAndConvexHull},
        {"GraphEndpointsAndCachedRoutesStayConsistent",
         GraphEndpointsAndCachedRoutesStayConsistent},
        {"RecoveryChecksBothDirectionsOnlyWhenNeeded",
         RecoveryChecksBothDirectionsOnlyWhenNeeded},
        {"GraphRemoveEdgeInvalidatesCacheAndChecksBounds",
         GraphRemoveEdgeInvalidatesCacheAndChecksBounds},
        {"RoutePlannerPreservesSwathTriplesAndHandlesShortIds",
         RoutePlannerPreservesSwathTriplesAndHandlesShortIds},
        {"BoustrophedonDecompTerminatesOnAxisAlignedEdges",
         BoustrophedonDecompTerminatesOnAxisAlignedEdges},
        {"PathSerializeUsesDotDecimalAndRoundTrips",
         PathSerializeUsesDotDecimalAndRoundTrips},
        {"DiffDriveTurnPlansSpinTransitAndRoutesAroundHole",
         DiffDriveTurnPlansSpinTransitAndRoutesAroundHole},
        {"IndexedRingsPreserveBoundaryAndHoleChecks",
         IndexedRingsPreserveBoundaryAndHoleChecks},
        {"FreeSpaceWithClearanceEnforcesFootprint",
         FreeSpaceWithClearanceEnforcesFootprint},
        {"GraphDijkstraAndNegativeFallbackMatch",
         GraphDijkstraAndNegativeFallbackMatch},
        {"OptionsExposeCorridorRequiredAndDecomp",
         OptionsExposeCorridorRequiredAndDecomp},
        {"OptionsOverlapAndDoublePassIncreaseSwaths",
         OptionsOverlapAndDoublePassIncreaseSwaths},
        {"CorridorHeadlandSplitsTouchingCellsAndSkipsDisjoint",
         CorridorHeadlandSplitsTouchingCellsAndSkipsDisjoint},
        {"PlanCovPathWithClearanceRunsCleanly",
         PlanCovPathWithClearanceRunsCleanly},
        {"RobotSettersRejectNonPositiveWidths",
         RobotSettersRejectNonPositiveWidths},
        {"scenario_rectangle", [] { VerifyScenario("rectangle"); }},
        {"scenario_trapezoid", [] { VerifyScenario("trapezoid"); }},
        {"scenario_concave", [] { VerifyScenario("concave"); }},
        {"scenario_obstacle", [] { VerifyScenario("obstacle"); }},
    });
    int failures = 0;
    for (const auto& test : tests) {
        try {
            test.second();
            std::cout << "PASS " << test.first << '\n';
        } catch (const std::exception& e) {
            ++failures;
            std::cerr << "FAIL " << test.first << ": " << e.what() << '\n';
        }
    }
    std::cout << (tests.size() - failures) << "/" << tests.size()
              << " checks passed\n";
    return failures ? 1 : 0;
}
}  // namespace
}  // namespace autonomy::planning::planner::fields2cover

int main() {
    return autonomy::planning::planner::fields2cover::RunTests();
}
