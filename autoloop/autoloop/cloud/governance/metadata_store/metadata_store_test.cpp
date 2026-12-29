/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/governance/metadata_store/metadata_store.hpp"

#include <filesystem>

#include <gtest/gtest.h>

TEST(MetadataStore, PutQueryAndAtomicReload) {
    const auto path = (std::filesystem::temp_directory_path() /
                       "autoloop_meta_store.jsonl")
                          .string();
    std::error_code ec;
    std::filesystem::remove(path, ec);

    autoloop::cloud::MetadataStore s;
    ASSERT_TRUE(s.Init(path).ok());

    autoloop::common::EpisodeSidecar sc1;
    sc1.set_episode_id("ep1");
    sc1.set_robot_id("r1");
    sc1.set_admitted(true);
    sc1.set_priority(3);
    sc1.set_content_sha256("sha1");
    sc1.mutable_version()->set_policy_version("pol_a");
    ASSERT_TRUE(s.Put(sc1).ok());

    autoloop::common::EpisodeSidecar sc2;
    sc2.set_episode_id("ep2");
    sc2.set_robot_id("r2");
    sc2.set_admitted(false);
    sc2.mutable_version()->set_policy_version("pol_b");
    ASSERT_TRUE(s.Put(sc2).ok());
    ASSERT_TRUE(s.Save().ok());

    autoloop::cloud::MetadataStore reloaded;
    ASSERT_TRUE(reloaded.Init(path).ok());
    EXPECT_EQ(reloaded.size(), 2U);
    EXPECT_EQ(reloaded.QueryAdmitted().size(), 1U);
    EXPECT_EQ(reloaded.QueryByPolicy("pol_a").size(), 1U);
    auto got = reloaded.Get("ep1");
    ASSERT_TRUE(got.has_value());
    EXPECT_EQ(got->content_sha256, "sha1");
}
