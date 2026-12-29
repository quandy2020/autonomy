/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/governance/auto_label/auto_labeler.hpp"
#include "cloud/governance/auto_label/hard_example_miner.hpp"

#include <gtest/gtest.h>

TEST(AutoLabeler, RoutesByAdmissionAndPriority) {
    autoloop::cloud::AutoLabeler labeler;
    ASSERT_TRUE(labeler.Init().ok());

    autoloop::common::EpisodeSidecar diag;
    diag.set_episode_id("ep_diag");
    diag.set_admitted(false);
    EXPECT_EQ(labeler.Label(diag).pool, "diagnostics");

    autoloop::common::EpisodeSidecar p0;
    p0.set_episode_id("ep_p0");
    p0.set_admitted(true);
    p0.set_priority(0);
    p0.set_content_sha256("abc");
    p0.mutable_version()->set_policy_version("p1");
    p0.mutable_version()->set_env_version("e1");
    p0.mutable_version()->set_git_sha("g1");
    p0.mutable_version()->set_seed("1");
    const auto r0 = labeler.Label(p0);
    EXPECT_EQ(r0.pool, "failure_pool");
    EXPECT_TRUE(r0.needs_human_review);

    p0.set_priority(3);
    const auto r3 = labeler.Label(p0);
    EXPECT_EQ(r3.pool, "success_pool");
    EXPECT_TRUE(r3.trainable);
}

TEST(HardExampleMiner, ScoresCornerCasesAndPromotesP0ToRegression) {
    autoloop::cloud::HardExampleMiner miner;
    const std::vector<autoloop::cloud::MiningCandidate> cands = {
        {"ep_easy", "corridor", "1", 3, 0.0, 0.1, false},
        {"ep_shadow", "elevator", "2", 2, 1.2, 0.8, false},
        {"ep_p0", "glass_door", "42", 0, 0.5, 0.9, true},
    };
    const auto top2 = miner.MineTopK(cands, 2);
    ASSERT_EQ(top2.size(), 2U);
    EXPECT_EQ(top2[0].episode_id, "ep_p0");
    EXPECT_TRUE(top2[0].promote_to_regression);
    EXPECT_EQ(top2[1].episode_id, "ep_shadow");

    const auto promoted = miner.PromoteToRegression(cands);
    ASSERT_EQ(promoted.size(), 1U);
    EXPECT_EQ(promoted[0].scene_id, "reg_ep_p0");
    EXPECT_EQ(promoted[0].seed, "42");
}
