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

#ifdef AUTOLOOP_WITH_SQLITE3
TEST(MetadataStore, SqliteWalBackendPersistsAndQueriesIndexed) {
    const auto path = (std::filesystem::temp_directory_path() /
                       "autoloop_meta_store.db")
                          .string();
    std::error_code ec;
    std::filesystem::remove(path, ec);
    std::filesystem::remove(path + "-wal", ec);
    std::filesystem::remove(path + "-shm", ec);

    {
        autoloop::cloud::MetadataStore db;
        ASSERT_TRUE(db.Init(path).ok());
        EXPECT_TRUE(db.using_sqlite());

        autoloop::cloud::EpisodeMetaRecord r1;
        r1.episode_id = "ep_sql_1";
        r1.robot_id = "r1";
        r1.policy_version = "pol_v2";
        r1.env_version = "env1";
        r1.git_sha = "deadbeef";
        r1.seed = "7";
        r1.content_sha256 = "sha_sql_1";
        r1.priority = 0;
        r1.admitted = true;
        ASSERT_TRUE(db.PutRecord(r1).ok());

        autoloop::cloud::EpisodeMetaRecord r2 = r1;
        r2.episode_id = "ep_sql_2";
        r2.policy_version = "pol_v1";
        r2.admitted = false;
        ASSERT_TRUE(db.PutRecord(r2).ok());
    }

    autoloop::cloud::MetadataStore reopened;
    ASSERT_TRUE(reopened.Init(path).ok());
    EXPECT_TRUE(reopened.using_sqlite());
    EXPECT_EQ(reopened.size(), 2U);
    EXPECT_EQ(reopened.QueryAdmitted().size(), 1U);
    EXPECT_EQ(reopened.QueryByPolicy("pol_v2").size(), 1U);
    auto got = reopened.Get("ep_sql_1");
    ASSERT_TRUE(got.has_value());
    EXPECT_EQ(got->content_sha256, "sha_sql_1");
}
#endif
