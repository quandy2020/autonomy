/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include "autonomy/perception/minicpm_tracker/minicpm_policy.hpp"

#include "autonomy/common/network/backend/engine.hpp"
#include "autonomy/common/network/common/tensor.hpp"
#include "autonomy/perception/yolo_detector/inference/model_session.hpp"

#include <algorithm>

namespace autonomy {
namespace perception {
namespace minicpm {

MiniCpmPolicy::MiniCpmPolicy() = default;
MiniCpmPolicy::~MiniCpmPolicy() = default;

bool MiniCpmPolicy::Load(const std::string& onnx_path,
                         const std::string& backend, std::string* error) {
    engine_ = inference::LoadModelSession(onnx_path, backend, error);
    return engine_ != nullptr;
}

bool MiniCpmPolicy::Infer(const std::vector<int64_t>& input_ids,
                          const std::vector<float>& coarse,
                          const std::vector<float>& fine,
                          std::array<float, kWaypoints * 3>* waypoints,
                          std::string* error) {
    if (!engine_) {
        *error = "policy model is not loaded";
        return false;
    }
    if (input_ids.empty()) {
        *error = "empty token ids";
        return false;
    }
    if (coarse.size() != static_cast<size_t>(kCoarseTokens) * kFusedDim ||
        fine.size() != static_cast<size_t>(kFineTokens) * kFusedDim) {
        *error = "coarse/fine feature size mismatch";
        return false;
    }
    std::vector<int64_t> mask(input_ids.size(), 1);
    common::network::TensorMap inputs;
    inputs.emplace("input_ids",
                   common::network::Tensor::FromBytes(
                       common::network::ElementType::kInt64,
                       std::vector<uint8_t>(
                           reinterpret_cast<const uint8_t*>(input_ids.data()),
                           reinterpret_cast<const uint8_t*>(input_ids.data()) +
                               input_ids.size() * sizeof(int64_t))));
    inputs.emplace("attention_mask",
                   common::network::Tensor::FromBytes(
                       common::network::ElementType::kInt64,
                       std::vector<uint8_t>(
                           reinterpret_cast<const uint8_t*>(mask.data()),
                           reinterpret_cast<const uint8_t*>(mask.data()) +
                               mask.size() * sizeof(int64_t))));
    inputs.emplace("coarse", common::network::Tensor::FromFloat32(coarse));
    inputs.emplace("fine", common::network::Tensor::FromFloat32(fine));

    common::network::TensorMap outputs;
    if (!engine_->Run(inputs, &outputs)) {
        *error = "policy inference failed: " + engine_->GetLastError();
        return false;
    }
    const auto it = outputs.find("trajectories");
    if (it == outputs.end()) {
        *error = "policy output missing";
        return false;
    }
    const float* data = nullptr;
    size_t count = 0;
    if (!it->second.TryViewFloat32(&data, &count, error)) return false;
    if (count != static_cast<size_t>(kWaypoints) * 3) {
        *error = "policy output size mismatch";
        return false;
    }
    std::copy(data, data + count, waypoints->begin());
    return true;
}

}  // namespace minicpm
}  // namespace perception
}  // namespace autonomy
