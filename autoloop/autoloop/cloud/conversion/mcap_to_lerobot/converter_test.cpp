/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/conversion/mcap_to_lerobot/clock_alignment.hpp"
#include "cloud/conversion/mcap_to_lerobot/converter.hpp"
#include "cloud/conversion/mcap_to_lerobot/parquet_writer.hpp"

#include <filesystem>

#include <gtest/gtest.h>

TEST(CloudConverter, ClockAlignmentAndParquetWriter) {
    EXPECT_TRUE(autoloop::cloud::ClockAlignment::IsMonotonic({10, 20, 20, 30}));
    EXPECT_FALSE(autoloop::cloud::ClockAlignment::IsMonotonic({10, 5, 20}));

    const auto aligned = autoloop::cloud::ClockAlignment::AlignNearest(
        {100, 200, 500}, {95, 210}, 20);
    ASSERT_EQ(aligned.size(), 3U);
    EXPECT_EQ(aligned[0], 0);
    EXPECT_EQ(aligned[1], 1);
    EXPECT_EQ(aligned[2], -1);

    const auto out =
        (std::filesystem::temp_directory_path() / "autoloop_pw_test").string();
    std::filesystem::remove_all(out);
    autoloop::cloud::ParquetWriter pw;
    ASSERT_TRUE(pw.Init().ok());
    autoloop::cloud::LeRobotFrame f;
    f.frame_index = 0;
    f.episode_id = "ep1";
    f.robot_id = "r1";
    f.content_sha256 = "deadbeef";
    ASSERT_TRUE(pw.WriteEpisode(out, "ep1", "r1", "deadbeef", 10.0, {f}).ok());
    EXPECT_TRUE(std::filesystem::exists(out + "/meta/info.json"));
    EXPECT_TRUE(
        std::filesystem::exists(out + "/data/chunk-000/episode_000000.jsonl"));

    autoloop::cloud::Converter conv;
    ASSERT_TRUE(conv.Init().ok());
    EXPECT_TRUE(conv.ok());
}

TEST(ClockAlignment, CausalAlignmentPreventsLookAheadLeakage) {
    // Future aux observation at t=105 must NOT match action at t=100.
    const auto causal = autoloop::cloud::ClockAlignment::AlignCausal(
        {100, 200, 500}, {105, 190}, 50);
    ASSERT_EQ(causal.size(), 3U);
    EXPECT_EQ(causal[0], -1);
    EXPECT_EQ(causal[1], 1);
    EXPECT_EQ(causal[2], -1);
}
