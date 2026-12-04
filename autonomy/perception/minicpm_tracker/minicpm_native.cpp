/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include "autonomy/perception/minicpm_tracker/minicpm_native.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>

namespace autonomy {
namespace perception {
namespace minicpm {
namespace {

constexpr int kGrid = 24;
constexpr int kCoarseSide = 2;
constexpr int kFineSide = 8;

}  // namespace

bool MiniCpmNativeTracker::Init(const MiniCpmNativeConfig& config,
                                std::string* error) {
    config_ = config;
    if (!config_.execution_provider.empty()) {
        setenv("AUTONOMY_PERCEPTION_ONNX_EP",
               config_.execution_provider.c_str(), 1);
    }
    if (!tokenizer_.Load(config_.tokenizer_path, error)) return false;
    if (!tokenizer_.Encode(config_.instruction, &text_ids_, error)) return false;
    if (!vision_.Load(config_.dino_onnx, config_.siglip_onnx, config_.backend,
                      error)) {
        return false;
    }
    if (!policy_.Load(config_.policy_onnx, config_.backend, error)) return false;
    return true;
}

void MiniCpmNativeTracker::Reset() { history_.clear(); }

void MiniCpmNativeTracker::PoolFused(const std::vector<float>& fused,
                                     std::vector<float>* coarse,
                                     std::vector<float>* fine) {
    coarse->assign(static_cast<size_t>(kCoarseSide * kCoarseSide) * kFusedDim,
                   0.0f);
    fine->assign(static_cast<size_t>(kFineSide * kFineSide) * kFusedDim, 0.0f);
    const int coarse_step = kGrid / kCoarseSide;
    const int fine_step = kGrid / kFineSide;
    for (int gy = 0; gy < kGrid; ++gy) {
        for (int gx = 0; gx < kGrid; ++gx) {
            const float* token =
                fused.data() + static_cast<size_t>(gy * kGrid + gx) * kFusedDim;
            const int cy = gy / coarse_step;
            const int cx = gx / coarse_step;
            float* dst_c = coarse->data() +
                           static_cast<size_t>(cy * kCoarseSide + cx) * kFusedDim;
            const int fy = gy / fine_step;
            const int fx = gx / fine_step;
            float* dst_f = fine->data() +
                           static_cast<size_t>(fy * kFineSide + fx) * kFusedDim;
            for (int d = 0; d < kFusedDim; ++d) {
                dst_c[d] += token[d];
                dst_f[d] += token[d];
            }
        }
    }
    const float inv_c = 1.0f / (coarse_step * coarse_step);
    const float inv_f = 1.0f / (fine_step * fine_step);
    for (auto& value : *coarse) value *= inv_c;
    for (auto& value : *fine) value *= inv_f;
}

bool MiniCpmNativeTracker::Step(const cv::Mat& bgr,
                                MiniCpmNativeResult* result) {
    result->ok = false;
    if (bgr.empty()) {
        result->error = "empty RGB frame";
        return false;
    }
    const auto t0 = std::chrono::steady_clock::now();
    std::vector<float> fused;
    if (!vision_.Encode(bgr, &fused, &result->error)) return false;
    std::vector<float> coarse_frame;
    std::vector<float> fine;
    PoolFused(fused, &coarse_frame, &fine);
    const auto t1 = std::chrono::steady_clock::now();

    history_.push_back(coarse_frame);
    while (static_cast<int>(history_.size()) > kHistoryFrames) {
        history_.pop_front();
    }
    std::vector<float> coarse;
    coarse.reserve(static_cast<size_t>(kCoarseTokens) * kFusedDim);
    const int missing = kHistoryFrames - static_cast<int>(history_.size());
    for (int i = 0; i < missing; ++i) {
        coarse.insert(coarse.end(), history_.front().begin(),
                      history_.front().end());
    }
    for (const auto& frame : history_) {
        coarse.insert(coarse.end(), frame.begin(), frame.end());
    }

    if (!policy_.Infer(text_ids_, coarse, fine, &result->waypoints,
                       &result->error)) {
        return false;
    }
    const auto t2 = std::chrono::steady_clock::now();
    result->vision_ms =
        std::chrono::duration<double, std::milli>(t1 - t0).count();
    result->policy_ms =
        std::chrono::duration<double, std::milli>(t2 - t1).count();

    // Waypoint -> velocity, matching waypoint_controller.py "direct" mode.
    const int idx = std::clamp(config_.direct_wp_idx, 1, kWaypoints - 1);
    const float dt = std::max(1e-6f, config_.control_dt);
    float vx = result->waypoints[static_cast<size_t>(idx) * 3] / (idx * dt);
    float vy = config_.disable_lateral
                   ? 0.0f
                   : result->waypoints[static_cast<size_t>(idx) * 3 + 1] /
                         (idx * dt);
    float wz = result->waypoints[static_cast<size_t>(idx) * 3 + 2] /
               (idx * dt);
    wz = std::clamp(wz, -config_.max_wz, config_.max_wz);
    result->vx = std::clamp(vx, -config_.max_vx, config_.max_vx);
    result->vy = std::clamp(vy, -config_.max_vy, config_.max_vy);
    result->wz = wz;
    result->ok = true;
    return true;
}

}  // namespace minicpm
}  // namespace perception
}  // namespace autonomy
