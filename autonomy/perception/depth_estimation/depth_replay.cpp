/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

// Offline replay: refine one RGB + raw depth pair and write the artefacts.

#include "autonomy/perception/depth_estimation/depth_estimator.hpp"
#include "autonomy/perception/depth_estimation/depth_postprocess.hpp"

#include "autonomy/common/logging.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <CLI/CLI.hpp>

#include <cstdio>
#include <fstream>
#include <string>

namespace {

namespace de = autonomy::perception::depthestimation;

}  // namespace

int main(int argc, char** argv) {
    CLI::App app{"LingBot-Depth offline replay"};
    std::string rgb_path;
    std::string depth_path;
    std::string model =
        "depth_estimation/models/lingbot_depth_vitl14_640x480_t1610.onnx";
    std::string provider = "cuda";
    std::string out = "/tmp/depth_refined.png";
    std::string preview = "/tmp/depth_comparison.png";
    std::string raw_out;
    float depth_scale = 1000.0f;
    float min_depth = 0.1f;
    float max_depth = 10.0f;
    app.add_option("--rgb", rgb_path)->required();
    app.add_option("--depth", depth_path)->required();
    app.add_option("--model", model);
    app.add_option("--provider", provider);
    app.add_option("--out", out);
    app.add_option("--preview", preview);
    app.add_option("--raw-out", raw_out);
    app.add_option("--depth-scale", depth_scale);
    app.add_option("--min-depth", min_depth);
    app.add_option("--max-depth", max_depth);
    CLI11_PARSE(app, argc, argv);

    cv::Mat bgr = cv::imread(rgb_path, cv::IMREAD_COLOR);
    if (bgr.empty()) {
        std::fprintf(stderr, "cannot read %s\n", rgb_path.c_str());
        return 1;
    }
    cv::Mat raw = cv::imread(depth_path, cv::IMREAD_UNCHANGED);
    if (raw.empty()) {
        std::fprintf(stderr, "cannot read %s\n", depth_path.c_str());
        return 1;
    }
    cv::Mat depth;
    if (raw.type() == CV_16U) {
        raw.convertTo(depth, CV_32F, 1.0 / depth_scale);
    } else if (raw.type() == CV_32F) {
        depth = raw.clone();
    } else {
        raw.convertTo(depth, CV_32F);
    }
    if (depth.size() != bgr.size()) {
        cv::resize(depth, depth, bgr.size(), 0.0, 0.0, cv::INTER_NEAREST);
    }

    de::DepthEstimatorConfig config;
    config.model_path = model;
    config.execution_provider = provider;
    config.depth_scale = depth_scale;
    config.min_depth = min_depth;
    config.max_depth = max_depth;

    de::DepthEstimator estimator;
    std::string error;
    if (!estimator.Init(config, &error)) {
        std::fprintf(stderr, "init failed: %s\n", error.c_str());
        return 1;
    }
    de::DepthResult result;
    if (!estimator.Refine(bgr, depth, &result, &error)) {
        std::fprintf(stderr, "refine failed: %s\n", error.c_str());
        return 1;
    }
    const auto& stats = estimator.stats();
    std::printf(
        "image=%dx%d sparse=%.1f%% refined=%.1f%% depth=%.2f..%.2f m\n"
        "pre=%.1fms infer=%.1fms post=%.1fms\n",
        stats.input_width, stats.input_height, stats.sparse_ratio * 100.0f,
        stats.refined_ratio * 100.0f, stats.min_depth, stats.max_depth,
        stats.preprocess_ms, stats.infer_ms, stats.postprocess_ms);

    cv::imwrite(out, de::ColorizeDepth(result.depth, min_depth, max_depth));
    cv::Mat sheet = estimator.RenderPreview(bgr, depth, result);
    if (!sheet.empty()) {
        cv::imwrite(preview, sheet);
    }
    if (!raw_out.empty()) {
        std::ofstream stream(raw_out, std::ios::binary);
        const int32_t header[2] = {result.depth.rows, result.depth.cols};
        stream.write(reinterpret_cast<const char*>(header), sizeof(header));
        stream.write(
            reinterpret_cast<const char*>(result.depth.data),
            static_cast<std::streamsize>(result.depth.total()) * sizeof(float));
    }
    std::printf("depth: %s\npreview: %s\n", out.c_str(), preview.c_str());
    return 0;
}
