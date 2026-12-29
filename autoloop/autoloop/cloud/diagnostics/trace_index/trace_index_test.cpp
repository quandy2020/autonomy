/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/diagnostics/trace_index/trace_index.hpp"

#include <gtest/gtest.h>

TEST(TraceIndex, IndexesAndQueriesByEpisodeRobotAndGitSha) {
    autoloop::cloud::TraceIndex idx;
    ASSERT_TRUE(idx.Init().ok());
    ASSERT_TRUE(idx.Index({"ep1", "r1", "sha_a", "p1", "/a"}).ok());
    ASSERT_TRUE(idx.Index({"ep2", "r1", "sha_b", "p2", "/b"}).ok());
    ASSERT_TRUE(idx.Index({"ep3", "r2", "sha_a", "p1", "/c"}).ok());

    EXPECT_EQ(idx.size(), 3U);
    ASSERT_TRUE(idx.FindByEpisode("ep2").has_value());
    EXPECT_EQ(idx.FindByEpisode("ep2")->artifact_path, "/b");
    EXPECT_EQ(idx.FindByRobot("r1").size(), 2U);
    EXPECT_EQ(idx.FindByGitSha("sha_a").size(), 2U);
}
