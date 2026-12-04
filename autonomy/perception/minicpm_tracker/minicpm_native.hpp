/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#ifndef AUTONOMY_PERCEPTION_MINICPM_NATIVE_HPP_
#define AUTONOMY_PERCEPTION_MINICPM_NATIVE_HPP_

#include "autonomy/perception/minicpm_tracker/minicpm_policy.hpp"
#include "autonomy/perception/minicpm_tracker/minicpm_tokenizer.hpp"
#include "autonomy/perception/minicpm_tracker/minicpm_vision.hpp"

#include <array>
#include <deque>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace autonomy {
namespace perception {
namespace minicpm {

struct MiniCpmNativeConfig {
    std::string dino_onnx;
    std::string siglip_onnx;
    std::string policy_onnx;
    std::string tokenizer_path;
    std::string instruction = "Follow the person ahead.";
    std::string backend = "onnx";
    std::string execution_provider = "cuda";
    float control_dt = 0.1f;
    float max_vx = 0.6f;
    float max_vy = 0.2f;
    float max_wz = 0.6f;
    bool disable_lateral = true;
    int direct_wp_idx = 1;
};

struct MiniCpmNativeResult {
    bool ok = false;
    std::string error;
    std::array<float, kWaypoints * 3> waypoints{};
    float vx = 0.0f;
    float vy = 0.0f;
    float wz = 0.0f;
    float vision_ms = 0.0f;
    float policy_ms = 0.0f;
};

// Full in-process MiniCPM-RobotTrack: tokenizer + DINOv3/SigLIP ONNX +
// 0.5B policy ONNX + waypoint controller.
class MiniCpmNativeTracker {
public:
    bool Init(const MiniCpmNativeConfig& config, std::string* error);
    void Reset();

    bool Step(const cv::Mat& bgr, MiniCpmNativeResult* result);
    const MiniCpmNativeConfig& config() const { return config_; }

    // Exposed for unit tests.
    static void PoolFused(const std::vector<float>& fused,
                          std::vector<float>* coarse,
                          std::vector<float>* fine);

private:
    MiniCpmNativeConfig config_;
    MiniCpmTokenizer tokenizer_;
    MiniCpmVision vision_;
    MiniCpmPolicy policy_;
    std::vector<int64_t> text_ids_;
    std::deque<std::vector<float>> history_;
};

}  // namespace minicpm
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_MINICPM_NATIVE_HPP_
