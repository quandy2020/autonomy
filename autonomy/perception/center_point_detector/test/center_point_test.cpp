/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include "autonomy/perception/center_point_detector/center_point_cloud_adapter.hpp"
#include "autonomy/perception/center_point_detector/center_point_detector.hpp"

#include <automsgs/msgs/sensor_msgs/point_cloud2.pb.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace {

namespace cp = autonomy::perception::centerpoint;

struct Fixture {
    int num_points = 0;
    int num_voxels = 0;
    int num_boxes = 0;
    int raw_boxes = 0;
    int grid_x = 0;
    int grid_y = 0;
    std::vector<float> points;
    std::vector<float> voxels;
    std::vector<int32_t> coords;
    std::vector<float> pillar;
    std::vector<float> boxes;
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
    if (std::string(magic, sizeof(magic)) != "CPFIX001") {
        return false;
    }
    int32_t header[8] = {};
    stream.read(reinterpret_cast<char*>(header), sizeof(header));
    fixture->num_points = header[0];
    fixture->num_voxels = header[1];
    fixture->num_boxes = header[2];
    fixture->grid_x = header[5];
    fixture->raw_boxes = header[6];
    fixture->grid_y = header[7];
    auto read = [&](size_t count, auto* out) {
        out->resize(count);
        stream.read(reinterpret_cast<char*>(out->data()),
                    static_cast<std::streamsize>(count * sizeof((*out)[0])));
    };
    read(static_cast<size_t>(fixture->num_points) * 4, &fixture->points);
    read(static_cast<size_t>(fixture->num_voxels) * 32 * 9, &fixture->voxels);
    read(static_cast<size_t>(fixture->num_voxels) * 3, &fixture->coords);
    read(static_cast<size_t>(fixture->num_voxels) * 32, &fixture->pillar);
    read(static_cast<size_t>(fixture->num_boxes) * 11, &fixture->boxes);
    return stream.good();
}

cp::CenterPointConfig TestConfig() {
    cp::CenterPointConfig config;
    config.encoder_path = Env("CENTERPOINT_ENCODER",
                              "center_point_detector/models/base/"
                              "pts_voxel_encoder.onnx");
    config.head_path = Env("CENTERPOINT_HEAD",
                           "center_point_detector/models/base/"
                           "pts_backbone_neck_head.onnx");
    config.execution_provider = "cpu";
    config.Derive();
    return config;
}

double MaxAbsDiff(const std::vector<float>& a, const std::vector<float>& b) {
    if (a.size() != b.size()) {
        return 1e9;
    }
    double diff = 0.0;
    for (size_t i = 0; i < a.size(); ++i) {
        diff = std::max<double>(diff, std::abs(a[i] - b[i]));
    }
    return diff;
}

class CenterPointTest : public ::testing::Test
{
protected:
    void SetUp() override {
        const std::string path =
            Env("CENTERPOINT_FIXTURE",
                "center_point_detector/testdata/fixture.bin");
        if (!LoadFixture(path, &fixture_)) {
            GTEST_SKIP()
                << "fixture not found: " << path
                << " (run: python3 scripts/manage_large_assets.py fetch --category test-fixture)";
        }
    }
    Fixture fixture_;
};

TEST(CenterPointConfig, NormalizeExpandsThresholds) {
    cp::CenterPointConfig config;
    config.class_names = {"CAR", "TRUCK", "BUS", "BICYCLE", "PEDESTRIAN"};
    config.score_thresholds = {0.4f, 0.4f, 0.45f, 0.3f, 0.25f};
    config.yaw_norm_thresholds = {0.3f};
    std::string error;
    ASSERT_TRUE(config.Normalize("test", &error)) << error;
    EXPECT_EQ(config.class_size(), 5u);
    EXPECT_EQ(config.score_thresholds.size(),
              config.distance_bin_upper_limits.size() * 5);
    EXPECT_EQ(config.yaw_norm_thresholds.size(), 5u);
    EXPECT_EQ(config.ClassName(0), "CAR");
    EXPECT_EQ(config.ClassName(99), "UNKNOWN");

    config.score_thresholds = {0.1f, 0.2f};
    EXPECT_FALSE(config.Normalize("test", &error));
}

TEST_F(CenterPointTest, VoxelizerMatchesPython) {
    cp::CenterPointVoxelizer voxelizer(TestConfig());
    cp::VoxelResult result;
    std::string error;
    ASSERT_TRUE(voxelizer.Run(fixture_.points.data(), fixture_.num_points, 4,
                              &result, &error))
        << error;
    EXPECT_EQ(result.num_voxels, fixture_.num_voxels);
    ASSERT_EQ(result.coords.size(), fixture_.coords.size());
    for (size_t i = 0; i < fixture_.coords.size(); ++i) {
        EXPECT_EQ(result.coords[i], fixture_.coords[i]) << "coord " << i;
    }
    const double diff = MaxAbsDiff(result.features, fixture_.voxels);
    std::printf("voxel feature max diff: %.3e\n", diff);
    EXPECT_LT(diff, 1e-4);
}

TEST_F(CenterPointTest, EncoderMatchesPython) {
    cp::CenterPointNetwork network;
    std::string error;
    ASSERT_TRUE(network.Load(TestConfig(), &error)) << error;
    cp::VoxelResult voxels;
    voxels.num_voxels = fixture_.num_voxels;
    voxels.features = fixture_.voxels;
    voxels.coords = fixture_.coords;
    cp::HeadOutputs outputs;
    cp::CenterPointStats stats;
    ASSERT_TRUE(network.Run(voxels, &outputs, &stats, &error)) << error;

    const double pillar_diff =
        MaxAbsDiff(network.pillar_features(), fixture_.pillar);
    std::printf("pillar feature max diff: %.3e\n", pillar_diff);
    EXPECT_LT(pillar_diff, 1e-4);
    EXPECT_EQ(outputs.heatmap.size(), 5u * 480u * 480u);
    EXPECT_EQ(outputs.dim.size(), 3u * 480u * 480u);
}

TEST_F(CenterPointTest, EndToEndMatchesPython) {
    cp::CenterPointDetector detector;
    std::string error;
    ASSERT_TRUE(detector.Init(TestConfig(), &error)) << error;
    std::vector<cp::CenterPointBox> boxes;
    ASSERT_TRUE(detector.Detect(fixture_.points.data(), fixture_.num_points, 4,
                                &boxes, &error))
        << error;
    EXPECT_EQ(detector.stats().num_raw_boxes, fixture_.raw_boxes);
    ASSERT_EQ(static_cast<int>(boxes.size()), fixture_.num_boxes);
    for (size_t i = 0; i < boxes.size(); ++i) {
        const float* expected = fixture_.boxes.data() + i * 11;
        EXPECT_NEAR(boxes[i].x, expected[0], 0.05f) << "box " << i;
        EXPECT_NEAR(boxes[i].y, expected[1], 0.05f) << "box " << i;
        EXPECT_NEAR(boxes[i].z, expected[2], 0.1f) << "box " << i;
        EXPECT_NEAR(boxes[i].length, expected[3], 0.1f) << "box " << i;
        EXPECT_NEAR(boxes[i].width, expected[4], 0.1f) << "box " << i;
        EXPECT_NEAR(boxes[i].height, expected[5], 0.1f) << "box " << i;
        EXPECT_NEAR(boxes[i].yaw, expected[6], 0.05f) << "box " << i;
        EXPECT_EQ(boxes[i].label, static_cast<int>(expected[9]));
        EXPECT_NEAR(boxes[i].score, expected[10], 1e-3f) << "box " << i;
    }
}

TEST(PointCloud2Adapter, SupportsFloat64XyzAndUint16Intensity) {
    automsgs::msgs::sensor_msgs::PointCloud2 cloud;
    cloud.set_width(2);
    cloud.set_height(1);
    cloud.set_point_step(32);
    cloud.set_row_step(64);
    auto add = [&](const char* name, uint32_t offset, int32_t type) {
        auto* field = cloud.add_fields();
        field->set_name(name);
        field->set_offset(offset);
        field->set_datatype(
            static_cast<automsgs::msgs::sensor_msgs::PointField_DataType>(
                type));
        field->set_count(1);
    };
    add("x", 0, 8);
    add("y", 8, 8);
    add("z", 16, 8);
    add("intensity", 24, 4);
    std::vector<uint8_t> bytes(64, 0);
    const double xyz[2][3] = {{1.0, 2.0, 3.0}, {-4.0, 5.0, -6.0}};
    const uint16_t intensity[2] = {100, 250};
    for (int i = 0; i < 2; ++i) {
        std::memcpy(bytes.data() + i * 32, xyz[i], sizeof(xyz[i]));
        std::memcpy(bytes.data() + i * 32 + 24, &intensity[i],
                    sizeof(uint16_t));
    }
    cloud.set_data(bytes.data(), bytes.size());

    std::vector<float> points;
    int count = 0;
    std::string error;
    ASSERT_TRUE(cp::DecodePointCloud2(cloud, &points, &count, &error)) << error;
    ASSERT_EQ(count, 2);
    EXPECT_FLOAT_EQ(points[0], 1.0f);
    EXPECT_FLOAT_EQ(points[1], 2.0f);
    EXPECT_FLOAT_EQ(points[2], 3.0f);
    EXPECT_FLOAT_EQ(points[3], 100.0f);
    EXPECT_FLOAT_EQ(points[4], -4.0f);
    EXPECT_FLOAT_EQ(points[7], 250.0f);
}

TEST(PointCloud2Adapter, RejectsMissingZAndTruncatedData) {
    automsgs::msgs::sensor_msgs::PointCloud2 cloud;
    cloud.set_width(1);
    cloud.set_height(1);
    cloud.set_point_step(16);
    auto add = [&](const char* name, uint32_t offset, int32_t type) {
        auto* field = cloud.add_fields();
        field->set_name(name);
        field->set_offset(offset);
        field->set_datatype(
            static_cast<automsgs::msgs::sensor_msgs::PointField_DataType>(
                type));
        field->set_count(1);
    };
    add("x", 0, 7);
    add("y", 4, 7);
    std::vector<float> points;
    int count = 0;
    std::string error;
    EXPECT_FALSE(cp::DecodePointCloud2(cloud, &points, &count, &error));
    EXPECT_FALSE(error.empty());

    add("z", 8, 7);
    cloud.set_data(std::string(8, static_cast<char>(0)));
    EXPECT_FALSE(cp::DecodePointCloud2(cloud, &points, &count, &error));
    EXPECT_NE(error.find("truncated"), std::string::npos);
}

namespace {

cp::HeadOutputs MakeHeadOutputs(const cp::CenterPointConfig& config) {
    const std::size_t cells = config.down_grid_size_x * config.down_grid_size_y;
    cp::HeadOutputs outputs;
    outputs.heatmap.assign(cells * config.class_size(), -10.0f);
    outputs.reg.assign(cells * 2, 0.0f);
    outputs.height.assign(cells, 0.0f);
    outputs.dim.assign(cells * 3, 0.0f);
    outputs.rot.assign(cells * 2, 0.0f);
    outputs.vel.assign(cells * 2, 0.0f);
    return outputs;
}

void SetDetection(cp::HeadOutputs* outputs, const cp::CenterPointConfig& cfg,
                  int yi, int xi, int label, float logit, float cos_yaw) {
    const std::size_t cells = cfg.down_grid_size_x * cfg.down_grid_size_y;
    const std::size_t idx =
        static_cast<std::size_t>(yi) * cfg.down_grid_size_x + xi;
    outputs->heatmap[static_cast<std::size_t>(label) * cells + idx] = logit;
    outputs->rot[idx] = 0.0f;
    outputs->rot[cells + idx] = cos_yaw;
}

}  // namespace

TEST(CenterPointPostprocess, AppliesScoreDistanceAndYawFilters) {
    cp::CenterPointConfig cfg;
    cfg.Derive();
    std::string error;
    ASSERT_TRUE(cfg.Normalize("test", &error)) << error;
    cp::CenterPointPostprocess post(cfg);

    // Cell (100, 200): x=-12.8, y=-44.8, radial 46.6 m -> distance bucket 0.
    {
        cp::HeadOutputs outputs = MakeHeadOutputs(cfg);
        SetDetection(&outputs, cfg, 100, 200, 0, 5.0f, 1.0f);
        std::vector<cp::CenterPointBox> boxes;
        int raw = 0;
        ASSERT_TRUE(post.Run(outputs, &boxes, &raw, &error)) << error;
        ASSERT_EQ(boxes.size(), 1u);
        EXPECT_NEAR(boxes[0].score, 1.0f / (1.0f + std::exp(-5.0f)), 1e-4f);
        EXPECT_EQ(boxes[0].label, 0);
        EXPECT_NEAR(boxes[0].length, 1.0f, 1e-5f);
    }
    {
        // Sigmoid 0.2 is below the 0.35 class threshold.
        cp::HeadOutputs outputs = MakeHeadOutputs(cfg);
        SetDetection(&outputs, cfg, 100, 200, 0, std::log(0.2f / 0.8f), 1.0f);
        std::vector<cp::CenterPointBox> boxes;
        int raw = 0;
        ASSERT_TRUE(post.Run(outputs, &boxes, &raw, &error)) << error;
        EXPECT_TRUE(boxes.empty());
    }
    {
        // Radial 72.9 m exceeds a single 50 m bucket.
        cp::CenterPointConfig narrow = cfg;
        narrow.distance_bin_upper_limits = {50.0f};
        narrow.score_thresholds.clear();
        ASSERT_TRUE(narrow.Normalize("test", &error)) << error;
        cp::CenterPointPostprocess narrow_post(narrow);
        cp::HeadOutputs outputs = MakeHeadOutputs(narrow);
        SetDetection(&outputs, narrow, 100, 420, 0, 5.0f, 1.0f);
        std::vector<cp::CenterPointBox> boxes;
        int raw = 0;
        ASSERT_TRUE(narrow_post.Run(outputs, &boxes, &raw, &error)) << error;
        EXPECT_TRUE(boxes.empty());
    }
    {
        // Yaw norm 0.1 is below the 0.3 CAR threshold.
        cp::HeadOutputs outputs = MakeHeadOutputs(cfg);
        SetDetection(&outputs, cfg, 100, 200, 0, 5.0f, 0.1f);
        std::vector<cp::CenterPointBox> boxes;
        int raw = 0;
        ASSERT_TRUE(post.Run(outputs, &boxes, &raw, &error)) << error;
        EXPECT_TRUE(boxes.empty());
    }
}

TEST(CenterPointPostprocess, CircleNmsUsesDistanceThreshold) {
    cp::CenterPointConfig cfg;
    cfg.Derive();
    std::string error;
    ASSERT_TRUE(cfg.Normalize("test", &error)) << error;
    cp::CenterPointPostprocess post(cfg);

    // One grid cell is 0.32 m (< 0.5 m): the weaker box is suppressed.
    {
        cp::HeadOutputs outputs = MakeHeadOutputs(cfg);
        SetDetection(&outputs, cfg, 100, 200, 0, 5.0f, 1.0f);
        SetDetection(&outputs, cfg, 100, 201, 1, 4.5f, 1.0f);
        std::vector<cp::CenterPointBox> boxes;
        int raw = 0;
        ASSERT_TRUE(post.Run(outputs, &boxes, &raw, &error)) << error;
        EXPECT_EQ(raw, 2);
        ASSERT_EQ(boxes.size(), 1u);
        EXPECT_EQ(boxes[0].label, 0);
    }
    // Three grid cells is 0.96 m (> 0.5 m): both survive.
    {
        cp::HeadOutputs outputs = MakeHeadOutputs(cfg);
        SetDetection(&outputs, cfg, 100, 200, 0, 5.0f, 1.0f);
        SetDetection(&outputs, cfg, 100, 203, 1, 4.5f, 1.0f);
        std::vector<cp::CenterPointBox> boxes;
        int raw = 0;
        ASSERT_TRUE(post.Run(outputs, &boxes, &raw, &error)) << error;
        EXPECT_EQ(raw, 2);
        EXPECT_EQ(boxes.size(), 2u);
    }
}

}  // namespace
