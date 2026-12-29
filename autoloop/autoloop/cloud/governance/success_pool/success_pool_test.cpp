/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/governance/success_pool/success_pool.hpp"

#include <gtest/gtest.h>

TEST(SuccessPool, DeduplicatesAndEnforcesSceneQuota) {
    autoloop::cloud::SuccessPool pool;
    ASSERT_TRUE(pool.Init().ok());
    ASSERT_TRUE(pool.Add({"ep1", "office", "p1"}, 1).ok());
    EXPECT_TRUE(pool.Contains("ep1"));
    EXPECT_FALSE(pool.Add({"ep1", "office", "p1"}, 2).ok());
    EXPECT_FALSE(pool.Add({"ep2", "office", "p1"}, 1).ok());
    ASSERT_TRUE(pool.Add({"ep3", "warehouse", "p1"}, 1).ok());
    EXPECT_EQ(pool.size(), 2U);
}
