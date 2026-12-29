/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/diagnostics/regression_runner/regression_runner.hpp"

#include <gtest/gtest.h>

TEST(RegressionRunner, ComputesRegressionRateAndGate) {
    autoloop::cloud::RegressionRunner rr;
    ASSERT_TRUE(rr.Init().ok());

    const auto pass = rr.Run({{"s1", true, true}, {"s2", false, true}}, 0.0);
    EXPECT_TRUE(pass.passed);
    EXPECT_EQ(pass.improved, 1U);
    EXPECT_EQ(pass.regressed, 0U);

    const auto fail = rr.Run({{"s1", true, false}, {"s2", true, true}}, 0.1);
    EXPECT_FALSE(fail.passed);
    EXPECT_EQ(fail.regressed, 1U);
    EXPECT_DOUBLE_EQ(fail.regression_rate, 0.5);
}
