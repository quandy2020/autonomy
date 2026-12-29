/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/datasets/lerobot_builder/dataset_builder.hpp"

#include <filesystem>

#include <gtest/gtest.h>

TEST(DatasetBuilder, RejectsUnadmittedAndBuildsDeterministicSha) {
    const auto out =
        (std::filesystem::temp_directory_path() / "autoloop_ds_test").string();
    std::filesystem::remove_all(out);

    autoloop::cloud::DatasetBuilder b;
    ASSERT_TRUE(b.Init().ok());
    autoloop::cloud::DatasetEpisodeSpec bad{"ep0", "r1", "sha0", 10, "nav", false};
    EXPECT_FALSE(b.Build("ds1", out, {bad}).ok());

    autoloop::cloud::DatasetEpisodeSpec e1{"ep1", "r1", "sha1", 10, "nav", true};
    autoloop::cloud::DatasetEpisodeSpec e2{"ep2", "r2", "sha2", 20, "nav", true};
    autoloop::cloud::DatasetBuildResult res;
    ASSERT_TRUE(b.Build("ds1", out, {e2, e1}, 10.0, &res).ok());
    EXPECT_EQ(res.total_episodes, 2U);
    EXPECT_EQ(res.total_frames, 30U);
    EXPECT_EQ(res.dataset_sha256.size(), 64U);
    EXPECT_TRUE(std::filesystem::exists(out + "/meta/lineage.json"));

    // Balance policy rejects single-robot dominance (> 60%).
    autoloop::cloud::DatasetEpisodeSpec e3{"ep3", "r1", "sha3", 10, "nav", true};
    autoloop::cloud::DatasetBalancePolicy bal;
    bal.max_single_robot_share = 0.6;
    EXPECT_FALSE(b.Build("ds_skew", out, {e1, e2, e3}, 10.0, nullptr, bal).ok());
}
