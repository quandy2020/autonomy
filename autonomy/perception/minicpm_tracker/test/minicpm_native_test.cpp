/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include "autonomy/perception/minicpm_tracker/minicpm_native.hpp"

#include <gtest/gtest.h>

#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace {

namespace minicpm = autonomy::perception::minicpm;

struct Fixture {
    int height = 0;
    int width = 0;
    std::vector<uint8_t> scene;
    std::string instruction;
    std::vector<float> dino_chw;
    std::vector<float> siglip_chw;
    std::vector<float> dino_tokens;
    std::vector<float> siglip_tokens;
    std::vector<float> coarse;
    std::vector<float> fine;
    std::vector<int64_t> ids;
    std::vector<int64_t> mask;
    std::vector<float> waypoints;
};

std::string Env(const char* name, const char* fallback) {
    const char* value = std::getenv(name);
    return value != nullptr ? value : fallback;
}

bool LoadFixture(const std::string& path, Fixture* f) {
    std::ifstream stream(path, std::ios::binary);
    if (!stream) return false;
    char magic[8] = {};
    stream.read(magic, 8);
    if (std::string(magic, 8) != "MCPTRK01") return false;
    int counts[11] = {};
    stream.read(reinterpret_cast<char*>(counts), sizeof(counts));
    f->height = counts[0];
    f->width = counts[1];
    const size_t image_bytes =
        static_cast<size_t>(counts[0]) * counts[1] * counts[2];
    f->scene.resize(image_bytes);
    stream.read(reinterpret_cast<char*>(f->scene.data()), image_bytes);
    f->instruction.resize(static_cast<size_t>(counts[9]));
    stream.read(&f->instruction[0], counts[9]);
    auto read_floats = [&](size_t count, std::vector<float>* out) {
        out->resize(count);
        stream.read(reinterpret_cast<char*>(out->data()),
                    static_cast<std::streamsize>(count * sizeof(float)));
    };
    auto read_ints = [&](size_t count, std::vector<int64_t>* out) {
        out->resize(count);
        stream.read(reinterpret_cast<char*>(out->data()),
                    static_cast<std::streamsize>(count * sizeof(int64_t)));
    };
    read_floats(3 * 384 * 384, &f->dino_chw);
    read_floats(3 * 384 * 384, &f->siglip_chw);
    read_floats(576 * 384, &f->dino_tokens);
    read_floats(576 * 1152, &f->siglip_tokens);
    read_floats(static_cast<size_t>(counts[6]), &f->coarse);
    read_floats(static_cast<size_t>(counts[7]), &f->fine);
    read_ints(static_cast<size_t>(counts[3]), &f->ids);
    read_ints(static_cast<size_t>(counts[3]), &f->mask);
    read_floats(24, &f->waypoints);
    return stream.good();
}

}  // namespace

TEST(MiniCpmTokenizer, MatchesHuggingFace) {
    Fixture f;
    const std::string fixture =
        Env("MINICPM_FIXTURE", "minicpm_tracker/testdata/fixture.bin");
    if (!LoadFixture(fixture, &f)) {
        GTEST_SKIP()
            << "fixture missing: " << fixture
            << " (run: python3 scripts/manage_large_assets.py fetch --category test-fixture)";
    }
    minicpm::MiniCpmTokenizer tokenizer;
    std::string error;
    ASSERT_TRUE(tokenizer.Load(
        Env("MINICPM_TOKENIZER", "minicpm_tracker/models/tokenizer.bin"),
        &error))
        << error;
    std::printf("vocab=%d merges=%zu\n", tokenizer.vocab_size(),
                tokenizer.merges());
    std::vector<int64_t> ids;
    ASSERT_TRUE(tokenizer.Encode(f.instruction, &ids, &error)) << error;
    std::printf("ids:");
    for (auto id : ids) std::printf(" %lld", static_cast<long long>(id));
    std::printf("\n");
    ASSERT_EQ(ids.size(), f.ids.size());
    for (size_t i = 0; i < ids.size(); ++i) {
        EXPECT_EQ(ids[i], f.ids[i]) << "token " << i;
    }
}

TEST(MiniCpmNative, PoolMatchesReference) {
    Fixture f;
    if (!LoadFixture(Env("MINICPM_FIXTURE",
                         "minicpm_tracker/testdata/fixture.bin"),
                     &f)) {
        GTEST_SKIP()
            << "fixture missing (run: python3 scripts/manage_large_assets.py fetch --category test-fixture)";
    }
    std::vector<float> fused(576 * 1536);
    for (int t = 0; t < 576; ++t) {
        std::memcpy(fused.data() + static_cast<size_t>(t) * 1536,
                    f.dino_tokens.data() + static_cast<size_t>(t) * 384,
                    384 * sizeof(float));
        std::memcpy(fused.data() + static_cast<size_t>(t) * 1536 + 384,
                    f.siglip_tokens.data() + static_cast<size_t>(t) * 1152,
                    1152 * sizeof(float));
    }
    std::vector<float> coarse;
    std::vector<float> fine;
    minicpm::MiniCpmNativeTracker::PoolFused(fused, &coarse, &fine);
    ASSERT_EQ(fine.size(), f.fine.size());
    ASSERT_EQ(f.coarse.size(), static_cast<size_t>(124) * 1536);
    // The fixture stores 31 identical frames; compare against the last one.
    const size_t coarse_offset = f.coarse.size() - coarse.size();
    double max_c = 0.0;
    double max_f = 0.0;
    for (size_t i = 0; i < coarse.size(); ++i) {
        max_c = std::max<double>(
            max_c, std::abs(coarse[i] - f.coarse[coarse_offset + i]));
    }
    for (size_t i = 0; i < fine.size(); ++i) {
        max_f = std::max<double>(max_f, std::abs(fine[i] - f.fine[i]));
    }
    EXPECT_LT(max_c, 1e-5);
    EXPECT_LT(max_f, 1e-5);
}

TEST(MiniCpmNative, EndToEndMatchesFixture) {
    Fixture f;
    const std::string fixture =
        Env("MINICPM_FIXTURE", "minicpm_tracker/testdata/fixture.bin");
    if (!LoadFixture(fixture, &f)) {
        GTEST_SKIP()
            << "fixture missing: " << fixture
            << " (run: python3 scripts/manage_large_assets.py fetch --category test-fixture)";
    }
    cv::Mat scene(f.height, f.width, CV_8UC3, f.scene.data());
    cv::Mat bgr = scene.clone();

    minicpm::MiniCpmVision vision;
    std::string error;
    ASSERT_TRUE(vision.Load(
        Env("MINICPM_DINO", "minicpm_tracker/models/dino_patch.onnx"),
        Env("MINICPM_SIGLIP", "minicpm_tracker/models/siglip_patch.onnx"),
        "onnx", &error))
        << error;
    std::vector<float> dino;
    std::vector<float> siglip;
    minicpm::MiniCpmVision::Preprocess(bgr, &dino, &siglip);
    std::vector<float> fused;
    ASSERT_TRUE(vision.EncodePreprocessed(dino, siglip, &fused, &error))
        << error;
    double max_dino = 0.0;
    for (size_t i = 0; i < dino.size(); ++i) {
        max_dino = std::max<double>(max_dino, std::abs(dino[i] - f.dino_chw[i]));
    }
    // OpenCV BICUBIC differs slightly from PIL; tokens are compared loosely.
    std::printf("preprocess max diff vs PIL: %.4f\n", max_dino);
    // OpenCV INTER_CUBIC vs PIL BICUBIC differ at edges; the waypoint check
    // below is the end-to-end acceptance criterion.
    EXPECT_LT(max_dino, 0.6);

    std::vector<float> coarse_frame;
    std::vector<float> fine;
    minicpm::MiniCpmNativeTracker::PoolFused(fused, &coarse_frame, &fine);
    std::vector<float> coarse(static_cast<size_t>(124) * 1536);
    for (int i = 0; i < 31; ++i) {
        std::copy(coarse_frame.begin(), coarse_frame.end(),
                  coarse.begin() + static_cast<size_t>(i) * 4 * 1536);
    }

    minicpm::MiniCpmPolicy policy;
    ASSERT_TRUE(policy.Load(
        Env("MINICPM_POLICY", "minicpm_tracker/models/minicpm_policy.onnx"),
        "onnx", &error))
        << error;
    std::array<float, 24> waypoints{};
    ASSERT_TRUE(policy.Infer(f.ids, coarse, fine, &waypoints, &error)) << error;
    double max_wp = 0.0;
    for (int i = 0; i < 24; ++i) {
        max_wp = std::max<double>(max_wp, std::abs(waypoints[i] - f.waypoints[i]));
    }
    std::printf("waypoint max diff vs python: %.4f\n", max_wp);
    std::printf("first waypoint: %.4f %.4f %.4f\n", waypoints[3], waypoints[4],
                waypoints[5]);
    EXPECT_LT(max_wp, 0.05);
}
