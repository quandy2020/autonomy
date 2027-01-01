/* Copyright 2026 Autodriver contributors. Licensed under Apache-2.0. */
#pragma once
/**
 * @file cleaning_test.hpp
 * @brief Cleaning checks registered by the coverage test runner.
 */

#include <vector>
#include <string>
#include <functional>
#include <utility>

namespace autonomy::planning::planner::fields2cover::test {

using TestCases = std::vector<std::pair<std::string, std::function<void()>>>;

/// Append speed, recovery and resume checks in their original execution order.
void AppendCleaningTests(TestCases& tests);

}  // namespace autonomy::planning::planner::fields2cover::test
