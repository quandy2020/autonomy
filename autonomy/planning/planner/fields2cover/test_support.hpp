/* Copyright 2026 Autodriver contributors. Licensed under Apache-2.0. */
#pragma once
/**
 * @file test_support.hpp
 * @brief Shared geometry fixtures and assertions for coverage tests.
 */

#include <cmath>
#include <initializer_list>
#include <stdexcept>
#include <string>

#include "autonomy/planning/planner/fields2cover/types.hpp"

namespace autonomy::planning::planner::fields2cover::test {

inline void Require(bool condition, const std::string& message) {
    if (!condition)
        throw std::runtime_error(message);
}
inline void Near(double actual, double expected, double tolerance,
          const std::string& message) {
    Require(std::isfinite(actual) && std::fabs(actual - expected) <= tolerance,
            message + ": actual=" + std::to_string(actual) +
                ", expected=" + std::to_string(expected));
}

inline types::LinearRing Ring(std::initializer_list<types::Point> points) {
    types::LinearRing ring;
    for (const auto& p : points)
        ring.AddPoint(p);
    ring.CloseRing();
    return ring;
}
inline types::Cell Square(double x = 0) {
    return types::Cell(Ring({{x, 0}, {x + 10, 0}, {x + 10, 10}, {x, 10}}));
}
inline types::Cell WithHole() {
    auto cell = Square();
    cell.AddRing(Ring({{4, 4}, {4, 6}, {6, 6}, {6, 4}}));
    return cell;
}

}  // namespace autonomy::planning::planner::fields2cover::test
