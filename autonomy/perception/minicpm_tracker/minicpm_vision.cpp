/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include "autonomy/perception/minicpm_tracker/minicpm_vision.hpp"

#include <opencv2/imgproc.hpp>

#include "autonomy/common/network/backend/engine.hpp"
#include "autonomy/common/network/common/tensor.hpp"
#include "autonomy/perception/yolo_detector/inference/model_session.hpp"

#include <array>

namespace autonomy {
namespace perception {
namespace minicpm {
namespace {

constexpr int kImage = 384;
constexpr int kTokens = 576;
constexpr int kDinoDim = 384;
constexpr int kSiglipDim = 1152;
constexpr int kFusedDim = kDinoDim + kSiglipDim;

bool RunPatch(common::network::Engine* engine,
              const std::vector<float>& input, size_t expected,
              std::vector<float>* output, std::string* error) {
    common::network::TensorMap inputs;
    inputs.emplace("image", common::network::Tensor::FromFloat32(input));
    common::network::TensorMap outputs;
    if (!engine->Run(inputs, &outputs)) {
        *error = "vision inference failed: " + engine->GetLastError();
        return false;
    }
    const auto it = outputs.find("tokens");
    if (it == outputs.end()) {
        *error = "vision model has no tokens output";
        return false;
    }
    const float* data = nullptr;
    size_t count = 0;
    std::string view_error;
    if (!it->second.TryViewFloat32(&data, &count, &view_error)) {
        *error = view_error;
        return false;
    }
    if (count != expected) {
        *error = "vision output size " + std::to_string(count) +
                 " != " + std::to_string(expected);
        return false;
    }
    output->assign(data, data + count);
    return true;
}

void FillChw(const cv::Mat& rgb, const std::array<float, 3>& mean,
             const std::array<float, 3>& stddev,
             std::vector<float>* out) {
    out->assign(static_cast<size_t>(3 * kImage * kImage), 0.0f);
    for (int c = 0; c < 3; ++c) {
        for (int y = 0; y < kImage; ++y) {
            const uint8_t* row = rgb.ptr<uint8_t>(y);
            float* plane = out->data() + static_cast<size_t>(c) * kImage * kImage;
            for (int x = 0; x < kImage; ++x) {
                const float value = row[x * 3 + c] / 255.0f;
                plane[static_cast<size_t>(y) * kImage + x] =
                    (value - mean[c]) / stddev[c];
            }
        }
    }
}

}  // namespace

MiniCpmVision::MiniCpmVision() = default;
MiniCpmVision::~MiniCpmVision() = default;

bool MiniCpmVision::Load(const std::string& dino_onnx,
                         const std::string& siglip_onnx,
                         const std::string& backend, std::string* error) {
    dino_ = inference::LoadModelSession(dino_onnx, backend, error);
    if (!dino_) return false;
    siglip_ = inference::LoadModelSession(siglip_onnx, backend,
                                                       error);
    return siglip_ != nullptr;
}

void MiniCpmVision::Preprocess(const cv::Mat& bgr,
                               std::vector<float>* dino_chw,
                               std::vector<float>* siglip_chw) {
    cv::Mat resized;
    cv::resize(bgr, resized, cv::Size(kImage, kImage), 0.0, 0.0,
               cv::INTER_CUBIC);
    cv::Mat rgb;
    cv::cvtColor(resized, rgb, cv::COLOR_BGR2RGB);
    if (!rgb.isContinuous()) rgb = rgb.clone();
    FillChw(rgb, {0.485f, 0.456f, 0.406f}, {0.229f, 0.224f, 0.225f},
            dino_chw);
    FillChw(rgb, {0.5f, 0.5f, 0.5f}, {0.5f, 0.5f, 0.5f}, siglip_chw);
}

bool MiniCpmVision::EncodePreprocessed(const std::vector<float>& dino_chw,
                                       const std::vector<float>& siglip_chw,
                                       std::vector<float>* fused,
                                       std::string* error) {
    if (!dino_ || !siglip_) {
        *error = "vision models are not loaded";
        return false;
    }
    std::vector<float> dino;
    std::vector<float> siglip;
    if (!RunPatch(dino_.get(), dino_chw, kTokens * kDinoDim, &dino, error)) {
        return false;
    }
    if (!RunPatch(siglip_.get(), siglip_chw, kTokens * kSiglipDim, &siglip,
                  error)) {
        return false;
    }
    fused->assign(static_cast<size_t>(kTokens) * kFusedDim, 0.0f);
    for (int t = 0; t < kTokens; ++t) {
        float* dst = fused->data() + static_cast<size_t>(t) * kFusedDim;
        const float* a = dino.data() + static_cast<size_t>(t) * kDinoDim;
        const float* b = siglip.data() + static_cast<size_t>(t) * kSiglipDim;
        std::copy(a, a + kDinoDim, dst);
        std::copy(b, b + kSiglipDim, dst + kDinoDim);
    }
    return true;
}

bool MiniCpmVision::Encode(const cv::Mat& bgr, std::vector<float>* fused,
                           std::string* error) {
    if (bgr.empty()) {
        *error = "empty RGB frame";
        return false;
    }
    std::vector<float> dino;
    std::vector<float> siglip;
    Preprocess(bgr, &dino, &siglip);
    return EncodePreprocessed(dino, siglip, fused, error);
}

}  // namespace minicpm
}  // namespace perception
}  // namespace autonomy
