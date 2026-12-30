/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include "autonomy/perception/depth_estimation/depth_estimator.hpp"
#include "autonomy/perception/depth_estimation/depth_image_adapter.hpp"
#include "autonomy/perception/depth_estimation/depth_postprocess.hpp"
#include "autonomy/perception/depth_estimation/depth_preprocess.hpp"

#include <automsgs/msgs/sensor_msgs/image.pb.h>

#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace {

namespace de = autonomy::perception::depthestimation;

struct Fixture {
    int height = 0;
    int width = 0;
    int new_height = 0;
    int new_width = 0;
    int offset_y = 0;
    int offset_x = 0;
    std::vector<float> image;
    std::vector<float> depth;
    std::vector<float> ref_depth;
    std::vector<float> ref_mask;
};

std::string Env(const char* name, const char* fallback) {
    const char* value = std::getenv(name);
    return value != nullptr ? value : fallback;
}

bool LoadFixture(const std::string& path, Fixture* fixture) {
    std::ifstream stream(path, std::ios::binary);
    if (!stream) {
        return false;
    }
    char magic[8] = {};
    stream.read(magic, sizeof(magic));
    if (std::string(magic, sizeof(magic)) != "LBDEPTH1") {
        return false;
    }
    int32_t header[8] = {};
    stream.read(reinterpret_cast<char*>(header), sizeof(header));
    fixture->height = header[0];
    fixture->width = header[1];
    fixture->new_height = header[2];
    fixture->new_width = header[3];
    fixture->offset_y = header[4];
    fixture->offset_x = header[5];
    const std::size_t pixels =
        static_cast<std::size_t>(fixture->height) * fixture->width;
    auto read = [&](size_t count, std::vector<float>* out) {
        out->resize(count);
        stream.read(reinterpret_cast<char*>(out->data()),
                    static_cast<std::streamsize>(count * sizeof(float)));
    };
    read(pixels * 3, &fixture->image);
    read(pixels, &fixture->depth);
    read(pixels, &fixture->ref_depth);
    read(pixels, &fixture->ref_mask);
    return stream.good();
}

de::DepthEstimatorConfig TestConfig() {
    de::DepthEstimatorConfig config;
    config.model_path =
        Env("DEPTH_MODEL",
            "depth_estimation/models/lingbot_depth_vitl14_640x480_t1610.onnx");
    config.execution_provider = "cpu";
    return config;
}

class DepthFixtureTest : public ::testing::Test
{
protected:
    void SetUp() override {
        const std::string path =
            Env("DEPTH_FIXTURE", "depth_estimation/testdata/fixture.bin");
        if (!LoadFixture(path, &fixture_)) {
            GTEST_SKIP()
                << "fixture not found: " << path
                << " (run: python3 scripts/manage_large_assets.py fetch --category test-fixture)";
        }
    }
    Fixture fixture_;
};

}  // namespace

TEST(DepthEstimatorConfig, RejectsInvalidSettings) {
    de::DepthEstimatorConfig config;
    std::string error;
    EXPECT_FALSE(config.Normalize("test", &error));
    config.model_path = "model.onnx";
    EXPECT_TRUE(config.Normalize("test", &error)) << error;

    config.max_depth = config.min_depth;
    EXPECT_FALSE(config.Normalize("test", &error));
    config.max_depth = 10.0f;
    config.mask_threshold = 1.5f;
    EXPECT_FALSE(config.Normalize("test", &error));
    config.mask_threshold = 0.5f;
    config.depth_scale = 0.0f;
    EXPECT_FALSE(config.Normalize("test", &error));
}

TEST(DepthEstimatorPreprocess, LetterboxMatchesPython) {
    const int src_w = 640;
    const int src_h = 426;
    cv::Mat source = cv::Mat::zeros(src_h, src_w, CV_8UC3);
    cv::Mat canvas;
    de::LetterboxInfo info;
    ASSERT_TRUE(de::Letterbox(source, 640, 480, &canvas, &info));
    EXPECT_EQ(canvas.cols, 640);
    EXPECT_EQ(canvas.rows, 480);
    EXPECT_EQ(info.new_width, 640);
    EXPECT_EQ(info.new_height, 426);
    EXPECT_EQ(info.offset_x, 0);
    EXPECT_EQ(info.offset_y, 27);
}

TEST_F(DepthFixtureTest, PreprocessMatchesPython) {
    cv::Mat image(fixture_.height, fixture_.width, CV_8UC3);
    for (int y = 0; y < fixture_.height; ++y) {
        for (int x = 0; x < fixture_.width; ++x) {
            const std::size_t plane =
                static_cast<std::size_t>(fixture_.height) * fixture_.width;
            const std::size_t offset =
                static_cast<std::size_t>(y) * fixture_.width + x;
            const auto to_u8 = [](float value) {
                return static_cast<std::uint8_t>(std::lround(value * 255.0f));
            };
            image.at<cv::Vec3b>(y, x) =
                cv::Vec3b(to_u8(fixture_.image[2 * plane + offset]),
                          to_u8(fixture_.image[plane + offset]),
                          to_u8(fixture_.image[offset]));
        }
    }
    std::vector<float> tensor;
    de::ToImageTensor(image, &tensor);
    double diff = 0.0;
    for (std::size_t i = 0; i < tensor.size(); ++i) {
        diff = std::max<double>(diff, std::abs(tensor[i] - fixture_.image[i]));
    }
    EXPECT_LT(diff, 1.0 / 255.0 + 1e-6) << "rgb tensor max diff " << diff;
}

TEST_F(DepthFixtureTest, OnnxMatchesTorch) {
    de::DepthEstimatorConfig config = TestConfig();
    config.input_width = fixture_.width;
    config.input_height = fixture_.height;
    std::string error;
    // One session is enough: the fixture already holds the letterboxed inputs.
    de::DepthEstimatorNetwork network;
    ASSERT_TRUE(network.Load(config, &error)) << error;
    std::vector<float> depth_out;
    std::vector<float> mask_out;
    std::vector<float> image = fixture_.image;
    std::vector<float> input_depth = fixture_.depth;
    ASSERT_TRUE(network.Run(image, input_depth, fixture_.height, fixture_.width,
                            &depth_out, &mask_out, &error))
        << error;
    double depth_diff = 0.0;
    double mask_diff = 0.0;
    double depth_sum = 0.0;
    std::vector<float> depth_diffs;
    depth_diffs.reserve(depth_out.size());
    for (std::size_t i = 0; i < depth_out.size(); ++i) {
        const float diff = std::abs(depth_out[i] - fixture_.ref_depth[i]);
        depth_diffs.push_back(diff);
        depth_sum += diff;
        depth_diff = std::max<double>(depth_diff, diff);
        mask_diff = std::max<double>(
            mask_diff, std::abs(mask_out[i] - fixture_.ref_mask[i]));
    }
    std::sort(depth_diffs.begin(), depth_diffs.end());
    const double mean = depth_sum / static_cast<double>(depth_diffs.size());
    const double p99 = depth_diffs[static_cast<std::size_t>(
        0.99 * static_cast<double>(depth_diffs.size() - 1))];
    std::printf(
        "onnx-vs-torch depth diff: mean %.3e, p99 %.3e, max %.3e m; "
        "mask max %.3e\n",
        mean, p99, depth_diff, mask_diff);
    // Depth edges amplify fp32 reduction-order differences, so the bound is
    // checked on the distribution (and only loosely on the single worst pixel).
    EXPECT_LT(mean, 1e-3);
    EXPECT_LT(p99, 3e-3);
    EXPECT_LT(depth_diff, 2e-2);
    EXPECT_LT(mask_diff, 5e-2);
}

TEST(DepthEstimatorPostprocess, RestoresResolutionAndMask) {
    const int net_h = 4;
    const int net_w = 6;
    std::vector<float> depth(net_h * net_w, 2.0f);
    de::LetterboxInfo box;
    box.src_width = 3;
    box.src_height = 2;
    box.new_width = 6;
    box.new_height = 4;
    box.offset_x = 0;
    box.offset_y = 0;

    // Confident mask keeps the whole restored frame.
    std::vector<float> mask(net_h * net_w, 0.9f);
    de::DepthResult result;
    de::RestoreDepth(depth, mask, net_h, net_w, box, 0.5f, &result);
    ASSERT_EQ(result.depth.rows, 2);
    ASSERT_EQ(result.depth.cols, 3);
    EXPECT_EQ(cv::countNonZero(result.mask), 6);
    EXPECT_NEAR(result.depth.at<float>(0, 0), 2.0f, 1e-5f);

    // A rejected mask zeroes the depth instead of leaking stale values.
    std::vector<float> reject(net_h * net_w, 0.1f);
    de::RestoreDepth(depth, reject, net_h, net_w, box, 0.5f, &result);
    EXPECT_EQ(cv::countNonZero(result.mask), 0);
    EXPECT_NEAR(result.depth.at<float>(0, 0), 0.0f, 1e-6f);
}

TEST(DepthImageAdapter, DecodesDepthAndRejectsTruncatedBuffers) {
    automsgs::msgs::sensor_msgs::Image message;
    message.set_height(2);
    message.set_width(2);
    message.set_encoding("16UC1");
    message.set_step(4);
    std::vector<uint16_t> data = {1000, 2000, 0, 4000};
    message.set_data(data.data(), data.size() * sizeof(uint16_t));
    cv::Mat metres;
    std::string error;
    ASSERT_TRUE(de::DecodeDepthImage(message, 1000.0f, &metres, &error))
        << error;
    EXPECT_FLOAT_EQ(metres.at<float>(0, 0), 1.0f);
    EXPECT_FLOAT_EQ(metres.at<float>(1, 1), 4.0f);

    message.set_data(data.data(), 2);
    EXPECT_FALSE(de::DecodeDepthImage(message, 1000.0f, &metres, &error));
    EXPECT_NE(error.find("truncated"), std::string::npos);
}
