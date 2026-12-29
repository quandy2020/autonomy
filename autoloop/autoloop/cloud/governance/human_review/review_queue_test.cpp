/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/governance/human_review/review_queue.hpp"

#include <gtest/gtest.h>

TEST(ReviewQueue, PriorityClaimAndApprove) {
    autoloop::cloud::ReviewQueue q;
    ASSERT_TRUE(q.Init().ok());
    ASSERT_TRUE(q.Enqueue("ep_p2", 2).ok());
    ASSERT_TRUE(q.Enqueue("ep_p0", 0).ok());
    EXPECT_EQ(q.PendingCount(), 2U);

    auto claimed = q.ClaimNext("alice");
    ASSERT_TRUE(claimed.has_value());
    EXPECT_EQ(claimed->episode_id, "ep_p0");
    ASSERT_TRUE(q.Approve("ep_p0", "alice", "verified").ok());
    EXPECT_EQ(q.ApprovedIds().size(), 1U);
}
