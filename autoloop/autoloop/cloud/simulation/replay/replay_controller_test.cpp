/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/simulation/replay/replay_controller.hpp"

#include <gtest/gtest.h>

TEST(ReplayController, RunsDeterministicBatchAndSummarizes) {
    autoloop::cloud::ReplayController rc;
    ASSERT_TRUE(rc.Init().ok());

    autoloop::cloud::ReplayBatchSummary summary;
    ASSERT_TRUE(
        rc.RunBatch({"s1", "s2", "s3", "s4"},
                    [](const std::string& id) { return id != "s3"; }, &summary)
            .ok());
    EXPECT_EQ(summary.total, 4U);
    EXPECT_EQ(summary.passed, 3U);
    EXPECT_EQ(summary.failed, 1U);
    EXPECT_DOUBLE_EQ(summary.pass_rate, 0.75);
    EXPECT_FALSE(summary.outcomes.at("s3"));
}
