/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/ingestion/dedup/dedup.hpp"
#include "cloud/ingestion/dedup/scene_clusterer.hpp"

#include <filesystem>

#include <gtest/gtest.h>

TEST(CloudDedup, RejectsDuplicateHashAndPersists) {
    const auto path = (std::filesystem::temp_directory_path() /
                       "autoloop_dedup_test.jsonl")
                          .string();
    std::error_code ec;
    std::filesystem::remove(path, ec);

    autoloop::cloud::Dedup d;
    ASSERT_TRUE(d.Init(path).ok());
    ASSERT_TRUE(d.Record("ep1", "AABBCC").ok());
    EXPECT_TRUE(d.IsDuplicate("aabbcc"));
    EXPECT_FALSE(d.Record("ep2", "aabbcc").ok());
    EXPECT_EQ(d.duplicates_rejected(), 1U);
    ASSERT_TRUE(d.Save().ok());

    autoloop::cloud::Dedup d2;
    ASSERT_TRUE(d2.Init(path).ok());
    EXPECT_TRUE(d2.IsDuplicate("aabbcc", "ep1"));
    EXPECT_EQ(d2.size(), 1U);
}

TEST(SceneClusterer, EnforcesQuotaExceptP0) {
    autoloop::cloud::SceneClusterer c;
    ASSERT_TRUE(c.Init().ok());
    EXPECT_TRUE(c.Admit({"ep1", "env1", "corridor", 3}, 1));
    EXPECT_FALSE(c.Admit({"ep2", "env1", "corridor", 3}, 1));
    EXPECT_TRUE(c.Admit({"ep3", "env1", "corridor", 0}, 1));
    EXPECT_TRUE(c.Admit({"ep4", "env1", "corridor", 0}, 1));
    EXPECT_EQ(c.TotalAdmitted(), 3U);
}
