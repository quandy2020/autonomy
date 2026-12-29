/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/conversion/mcap_to_lerobot/clock_alignment.hpp"
#include "cloud/conversion/mcap_to_lerobot/converter.hpp"
#include "cloud/conversion/mcap_to_lerobot/parquet_writer.hpp"
#include "cloud/conversion/mcap_to_lerobot/video_encoder.hpp"
#include "common/base/path_util.hpp"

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

TEST(VideoEncoder, EncodesRgb24FramesToValidMp4ViaFfmpeg) {
#ifdef AUTOLOOP_WITH_FFMPEG
    ASSERT_TRUE(autoloop::cloud::VideoEncoder::FfmpegAvailable());
    const auto mp4 = (std::filesystem::temp_directory_path() /
                      "autoloop_test_encode.mp4")
                         .string();
    std::filesystem::remove(mp4);

    constexpr int kW = 64;
    constexpr int kH = 64;
    std::vector<std::vector<uint8_t>> frames;
    for (int f = 0; f < 10; ++f) {
        std::vector<uint8_t> rgb(kW * kH * 3U);
        for (int y = 0; y < kH; ++y) {
            for (int x = 0; x < kW; ++x) {
                const size_t idx = (static_cast<size_t>(y) * kW + x) * 3U;
                rgb[idx] = static_cast<uint8_t>((x * 4 + f * 20) & 0xFF);
                rgb[idx + 1] = static_cast<uint8_t>((y * 4) & 0xFF);
                rgb[idx + 2] = static_cast<uint8_t>(128);
            }
        }
        frames.push_back(std::move(rgb));
    }

    autoloop::cloud::VideoEncoder enc;
    ASSERT_TRUE(enc.Init().ok());
    std::string codec_used;
    ASSERT_TRUE(enc.EncodeRgbToMp4(mp4, kW, kH, 10, frames, &codec_used).ok());
    EXPECT_FALSE(codec_used.empty());
    ASSERT_TRUE(std::filesystem::exists(mp4));
    EXPECT_GT(std::filesystem::file_size(mp4), 100U);

    // ISO BMFF / MP4 container must contain an "ftyp" box in header bytes.
    std::string bytes;
    ASSERT_TRUE(autoloop::common::ReadFile(mp4, &bytes));
    EXPECT_NE(bytes.find("ftyp"), std::string::npos);
    std::filesystem::remove(mp4);
#endif
}
