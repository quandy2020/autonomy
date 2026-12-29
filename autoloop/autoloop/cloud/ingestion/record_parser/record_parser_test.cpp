/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/ingestion/record_parser/channel_extractor.hpp"
#include "cloud/ingestion/record_parser/mcap_chunk_reader.hpp"
#include "cloud/ingestion/record_parser/record_parser.hpp"

#include <filesystem>
#include <fstream>

#include <gtest/gtest.h>

TEST(ChannelExtractor, GroupsByChannelName) {
    EXPECT_TRUE(autoloop::cloud::GroupByChannel({}).empty());
    autoloop::robot::Sample s1;
    s1.channel = "/odom";
    autoloop::robot::Sample s2;
    s2.channel = "/cmd_vel";
    autoloop::robot::Sample s3;
    s3.channel = "/odom";
    const auto grouped = autoloop::cloud::GroupByChannel({s1, s2, s3});
    ASSERT_EQ(grouped.size(), 2U);
    EXPECT_EQ(grouped.at("/odom").size(), 2U);
    EXPECT_EQ(grouped.at("/cmd_vel").size(), 1U);
}

TEST(McapChunkReader, RejectsInvalidMagicAndOverflowLength) {
    const auto dir =
        std::filesystem::temp_directory_path() / "autoloop_chunk_test";
    std::filesystem::create_directories(dir);
    const std::string bad_magic = (dir / "bad_magic.mcap").string();
    {
        std::ofstream out(bad_magic, std::ios::binary | std::ios::trunc);
        out.write("NOTMCAP!", 8);
    }
    std::vector<autoloop::robot::Sample> samples;
    EXPECT_FALSE(autoloop::cloud::ReadMcapSamples(bad_magic, &samples));

    const std::string bad_len = (dir / "bad_len.mcap").string();
    {
        std::ofstream out(bad_len, std::ios::binary | std::ios::trunc);
        out.write("\x89MCAP0\r\n", 8);
        const char rec[9] = {0x05, '\xff', '\xff', '\xff', '\xff',
                             '\xff', '\xff', '\xff', '\xff'};
        out.write(rec, sizeof(rec));
    }
    EXPECT_FALSE(autoloop::cloud::ReadMcapSamples(bad_len, &samples));
}
