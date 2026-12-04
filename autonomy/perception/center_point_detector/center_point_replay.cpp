/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

// Offline CenterPoint inference: KITTI-style .bin (float32 x,y,z,intensity)
// -> boxes + BEV PNG. Used for smoke tests and the README screenshot.

#include "autonomy/perception/center_point_detector/center_point_detector.hpp"

#include <CLI/CLI.hpp>

#include <opencv2/imgcodecs.hpp>

#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

namespace {

bool ReadKitti(const std::string& path, std::vector<float>* points) {
    std::ifstream stream(path, std::ios::binary | std::ios::ate);
    if (!stream) {
        return false;
    }
    const std::streamsize size = stream.tellg();
    if (size <= 0 || size % (4 * sizeof(float)) != 0) {
        return false;
    }
    stream.seekg(0);
    points->resize(static_cast<std::size_t>(size) / sizeof(float));
    stream.read(reinterpret_cast<char*>(points->data()), size);
    return stream.good();
}

}  // namespace

int main(int argc, char** argv) {
    CLI::App app{"CenterPoint offline replay"};
    std::string points_path;
    std::string encoder;
    std::string head;
    std::string out = "center_point_bev.png";
    std::string provider = "cuda";
    app.add_option("--points", points_path)->required();
    app.add_option("--encoder", encoder)->required();
    app.add_option("--head", head)->required();
    app.add_option("--out", out);
    app.add_option("--provider", provider);
    CLI11_PARSE(app, argc, argv);

    std::vector<float> points;
    if (!ReadKitti(points_path, &points)) {
        std::fprintf(stderr, "cannot read %s\n", points_path.c_str());
        return 1;
    }
    autonomy::perception::centerpoint::CenterPointConfig config;
    config.encoder_path = encoder;
    config.head_path = head;
    config.execution_provider = provider;
    config.Derive();

    autonomy::perception::centerpoint::CenterPointDetector detector;
    std::string error;
    if (!detector.Init(config, &error)) {
        std::fprintf(stderr, "init failed: %s\n", error.c_str());
        return 1;
    }
    std::vector<autonomy::perception::centerpoint::CenterPointBox> boxes;
    if (!detector.Detect(points.data(), static_cast<int>(points.size() / 4), 4,
                         &boxes, &error)) {
        std::fprintf(stderr, "detect failed: %s\n", error.c_str());
        return 1;
    }
    const auto& stats = detector.stats();
    std::printf(
        "points=%d voxels=%d raw=%d boxes=%d pre=%.1fms enc=%.1fms "
        "head=%.1fms post=%.1fms\n",
        stats.num_points, stats.num_voxels, stats.num_raw_boxes,
        stats.num_boxes, stats.preprocess_ms, stats.encoder_ms, stats.head_ms,
        stats.postprocess_ms);
    for (const auto& box : boxes) {
        std::printf(
            "  %-10s score=%.3f xyz=(%.2f,%.2f,%.2f) lwh=(%.2f,%.2f,"
            "%.2f) yaw=%.2f vel=(%.2f,%.2f)\n",
            detector.config().ClassName(box.label).c_str(), box.score, box.x,
            box.y, box.z, box.length, box.width, box.height, box.yaw, box.vel_x,
            box.vel_y);
    }
    cv::Mat preview;
    detector.RenderPreview(points.data(), static_cast<int>(points.size() / 4),
                           4, boxes, &preview);
    if (!cv::imwrite(out, preview)) {
        std::fprintf(stderr, "cannot write %s\n", out.c_str());
        return 1;
    }
    std::printf("preview: %s\n", out.c_str());
    return boxes.empty() ? 2 : 0;
}
