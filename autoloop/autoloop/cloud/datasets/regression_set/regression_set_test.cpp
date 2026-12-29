/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/datasets/regression_set/regression_set.hpp"

#include <gtest/gtest.h>

TEST(RegressionSet, LockAndEvaluateGate) {
    autoloop::cloud::RegressionSet rs;
    ASSERT_TRUE(rs.Init().ok());
    ASSERT_TRUE(rs.AddScene({"s1", "42", true}).ok());
    ASSERT_TRUE(rs.AddScene({"s2", "43", false}).ok());
    rs.Lock();
    EXPECT_FALSE(rs.AddScene({"s3", "44", true}).ok());

    const auto ok_rep = rs.Evaluate({{"s1", true}, {"s2", true}}, 0.0);
    EXPECT_TRUE(ok_rep.gate_passed);
    EXPECT_EQ(ok_rep.improved, 1U);

    const auto bad_rep = rs.Evaluate({{"s1", false}, {"s2", true}}, 0.0);
    EXPECT_FALSE(bad_rep.gate_passed);
    EXPECT_EQ(bad_rep.regressed, 1U);
}
