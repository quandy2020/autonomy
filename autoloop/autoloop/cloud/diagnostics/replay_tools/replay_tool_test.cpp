/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/diagnostics/replay_tools/replay_tool.hpp"

#include <gtest/gtest.h>

TEST(ReplayTool, ComparesMultiDimTrajectoriesAndBitExact) {
    autoloop::cloud::ReplayTool tool;
    ASSERT_TRUE(tool.Init().ok());

    const std::vector<std::vector<double>> rec = {{0.5, 0.1}, {0.4, -0.2}};
    const auto exact = tool.CompareTrajectories(rec, rec, 1e-4, 0.95);
    EXPECT_TRUE(exact.bit_exact);
    EXPECT_TRUE(exact.valid);
    EXPECT_DOUBLE_EQ(exact.match_rate, 1.0);

    const std::vector<std::vector<double>> drifted = {{0.5, 0.1}, {0.4, 0.8}};
    const auto diff = tool.CompareTrajectories(rec, drifted, 1e-2, 0.95);
    EXPECT_FALSE(diff.bit_exact);
    EXPECT_FALSE(diff.valid);
    EXPECT_NEAR(diff.max_abs_error, 1.0, 1e-9);
}
