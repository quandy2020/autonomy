/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#ifndef AUTONOMY_PERCEPTION_DEPTH_ESTIMATION_DEPTH_ESTIMATOR_CONFIG_HPP_
#define AUTONOMY_PERCEPTION_DEPTH_ESTIMATION_DEPTH_ESTIMATOR_CONFIG_HPP_

#include <string>

namespace autonomy {
namespace perception {
namespace depthestimation {

// Mirrors the inference contract of Robbyant/lingbot-depth (MDMModel v2):
// RGB + raw metric depth in, refined metric depth + confidence mask out.
struct DepthEstimatorConfig {
    std::string model_path;
    std::string backend = "onnx";
    std::string execution_provider = "cuda";

    // Network canvas. The graph is exported for this exact size and aspect
    // ratio; input frames are letterboxed to it and restored afterwards.
    int input_width = 640;
    int input_height = 480;

    // Encoder token budget baked into the graph (3600 == upstream level 9).
    int num_tokens = 3600;

    // Raw depth decoding for integer sensors (16UC1 millimetres by default).
    float depth_scale = 1000.0f;

    // Validity range and the range of the preview colour ramp.
    float min_depth = 0.1f;
    float max_depth = 10.0f;

    // Confidence threshold applied to the mask head.
    float mask_threshold = 0.5f;

    bool Normalize(const char* name, std::string* error) {
        if (model_path.empty()) {
            *error = std::string(name) + ": model_path must not be empty";
            return false;
        }
        if (input_width <= 0 || input_height <= 0) {
            *error = std::string(name) +
                     ": input_width/input_height must be positive";
            return false;
        }
        if (num_tokens <= 0) {
            *error = std::string(name) + ": num_tokens must be positive";
            return false;
        }
        if (depth_scale <= 0.0f) {
            *error = std::string(name) + ": depth_scale must be positive";
            return false;
        }
        if (!(max_depth > min_depth) || min_depth < 0.0f) {
            *error = std::string(name) + ": require 0 <= min_depth < max_depth";
            return false;
        }
        if (mask_threshold < 0.0f || mask_threshold > 1.0f) {
            *error =
                std::string(name) + ": mask_threshold must be within [0, 1]";
            return false;
        }
        return true;
    }
};

struct DepthEstimatorStats {
    double preprocess_ms = 0.0;
    double infer_ms = 0.0;
    double postprocess_ms = 0.0;
    int input_width = 0;
    int input_height = 0;
    float sparse_ratio = 0.0f;
    float refined_ratio = 0.0f;
    float min_depth = 0.0f;
    float max_depth = 0.0f;
};

}  // namespace depthestimation
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_DEPTH_ESTIMATION_DEPTH_ESTIMATOR_CONFIG_HPP_
