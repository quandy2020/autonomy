/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/governance/failure_pool/failure_pool.hpp"

#include <gtest/gtest.h>

TEST(FailurePool, RanksBySeverityAndFiltersByPriority) {
    autoloop::cloud::FailurePool pool;
    ASSERT_TRUE(pool.Init().ok());
    ASSERT_TRUE(pool.Add({"ep_p2", 2, "cost_spike", "FollowPath"}).ok());
    ASSERT_TRUE(pool.Add({"ep_p0", 0, "estop", "CheckCollision"}).ok());
    ASSERT_TRUE(pool.Add({"ep_p1", 1, "takeover", "Teleop"}).ok());
    EXPECT_FALSE(pool.Add({"ep_p0", 0, "dup", ""}).ok());

    const auto top2 = pool.TopK(2);
    ASSERT_EQ(top2.size(), 2U);
    EXPECT_EQ(top2[0].episode_id, "ep_p0");
    EXPECT_EQ(top2[1].episode_id, "ep_p1");
    EXPECT_EQ(pool.ByPriority(0).size(), 1U);
}
