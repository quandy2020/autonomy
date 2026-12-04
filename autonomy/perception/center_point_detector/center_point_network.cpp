/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include "autonomy/perception/center_point_detector/center_point_network.hpp"

#include "autonomy/common/logging.hpp"

#include <onnxruntime_cxx_api.h>

#include <array>
#include <chrono>

namespace autonomy {
namespace perception {
namespace centerpoint {
namespace {

const char* kEncoderInput = "input_features";
const char* kEncoderOutput = "pillar_features";
const char* kHeadInput = "spatial_features";

}  // namespace

struct CenterPointNetwork::Impl {
    Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "center_point_detector"};
    Ort::SessionOptions options;
    Ort::MemoryInfo memory{
        Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)};
    std::unique_ptr<Ort::Session> encoder;
    std::unique_ptr<Ort::Session> head;
    std::vector<std::string> head_outputs;

    // SessionOptions only accepts one CUDA provider registration, so the
    // provider is configured once and both graphs share the options object.
    void Configure(const std::string& provider) {
        options.SetGraphOptimizationLevel(
            GraphOptimizationLevel::ORT_ENABLE_ALL);
        options.SetIntraOpNumThreads(4);
        if (provider == "cuda") {
            OrtCUDAProviderOptions cuda_options{};
            cuda_options.device_id = 0;
            try {
                options.AppendExecutionProvider_CUDA(cuda_options);
                AINFO << "CenterPoint ONNX Runtime: CUDAExecutionProvider";
            } catch (const Ort::Exception& e) {
                AWARN << "CenterPoint CUDA EP unavailable (" << e.what()
                      << "), falling back to CPU";
            }
        }
    }

    bool LoadSession(const std::string& path, std::string* error,
                     std::unique_ptr<Ort::Session>* out) {
        try {
            *out = std::make_unique<Ort::Session>(env, path.c_str(), options);
        } catch (const Ort::Exception& e) {
            if (error != nullptr) {
                *error = "cannot load " + path + ": " + e.what();
            }
            return false;
        }
        return true;
    }
};

CenterPointNetwork::CenterPointNetwork() = default;
CenterPointNetwork::~CenterPointNetwork() = default;

bool CenterPointNetwork::Load(const CenterPointConfig& config,
                              std::string* error) {
    config_ = config;
    impl_ = std::make_unique<Impl>();
    impl_->Configure(config_.execution_provider);
    if (!impl_->LoadSession(config_.encoder_path, error, &impl_->encoder)) {
        return false;
    }
    if (!impl_->LoadSession(config_.head_path, error, &impl_->head)) {
        return false;
    }
    const auto head_out = impl_->head->GetOutputCount();
    for (size_t i = 0; i < head_out; ++i) {
        impl_->head_outputs.emplace_back(
            impl_->head
                ->GetOutputNameAllocated(i, Ort::AllocatorWithDefaultOptions())
                .get());
    }

    // Warm up both graphs: the first Run pays EP/arena initialisation and a
    // large H2D/D2H transfer, which would otherwise dominate the first frame.
    {
        const std::array<int64_t, 3> warm_enc = {
            1, static_cast<int64_t>(config_.max_point_in_voxel),
            static_cast<int64_t>(config_.encoder_in_feature_size)};
        std::vector<float> warm_data(
            static_cast<size_t>(warm_enc[0] * warm_enc[1] * warm_enc[2]), 0.0f);
        Ort::Value warm = Ort::Value::CreateTensor<float>(
            impl_->memory, warm_data.data(), warm_data.size(), warm_enc.data(),
            warm_enc.size());
        const char* in_names[] = {kEncoderInput};
        const char* out_names[] = {kEncoderOutput};
        try {
            impl_->encoder->Run(Ort::RunOptions{nullptr}, in_names, &warm, 1,
                                out_names, 1);
        } catch (const Ort::Exception& e) {
            AWARN << "CenterPoint encoder warmup failed: " << e.what();
        }
        const std::array<int64_t, 4> warm_head = {
            1, static_cast<int64_t>(config_.encoder_out_feature_size),
            static_cast<int64_t>(config_.grid_size_y),
            static_cast<int64_t>(config_.grid_size_x)};
        std::vector<float> warm_feat(
            static_cast<size_t>(warm_head[0] * warm_head[1] * warm_head[2] *
                                warm_head[3]),
            0.0f);
        Ort::Value head_tensor = Ort::Value::CreateTensor<float>(
            impl_->memory, warm_feat.data(), warm_feat.size(), warm_head.data(),
            warm_head.size());
        std::vector<const char*> names;
        for (const auto& name : impl_->head_outputs) {
            names.push_back(name.c_str());
        }
        if (!names.empty()) {
            const char* head_in[] = {kHeadInput};
            try {
                impl_->head->Run(Ort::RunOptions{nullptr}, head_in,
                                 &head_tensor, 1, names.data(), names.size());
            } catch (const Ort::Exception& e) {
                AWARN << "CenterPoint head warmup failed: " << e.what();
            }
        }
    }
    return true;
}

bool CenterPointNetwork::Run(const VoxelResult& voxels, HeadOutputs* outputs,
                             CenterPointStats* stats, std::string* error) {
    if (!impl_ || !impl_->encoder || !impl_->head) {
        if (error != nullptr)
            *error = "CenterPoint network is not loaded";
        return false;
    }
    const int num_voxels = voxels.num_voxels;
    if (num_voxels <= 0) {
        if (error != nullptr)
            *error = "no voxel to encode";
        return false;
    }
    const std::size_t expected = static_cast<std::size_t>(num_voxels) *
                                 config_.max_point_in_voxel *
                                 config_.encoder_in_feature_size;
    if (voxels.features.size() != expected) {
        if (error != nullptr)
            *error = "voxel feature size mismatch";
        return false;
    }

    const auto encoder_start = std::chrono::steady_clock::now();
    const std::array<int64_t, 3> enc_shape = {
        static_cast<int64_t>(num_voxels),
        static_cast<int64_t>(config_.max_point_in_voxel),
        static_cast<int64_t>(config_.encoder_in_feature_size)};
    std::vector<float> encoder_input(voxels.features);
    Ort::Value enc_tensor = Ort::Value::CreateTensor<float>(
        impl_->memory, encoder_input.data(), encoder_input.size(),
        enc_shape.data(), enc_shape.size());
    const char* enc_in_names[] = {kEncoderInput};
    const char* enc_out_names[] = {kEncoderOutput};
    std::vector<Ort::Value> enc_results;
    try {
        enc_results =
            impl_->encoder->Run(Ort::RunOptions{nullptr}, enc_in_names,
                                &enc_tensor, 1, enc_out_names, 1);
    } catch (const Ort::Exception& e) {
        if (error != nullptr)
            *error = std::string("encoder failed: ") + e.what();
        return false;
    }
    stats->encoder_ms = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - encoder_start)
                            .count();
    const auto enc_info = enc_results[0].GetTensorTypeAndShapeInfo();
    const size_t enc_count = enc_info.GetElementCount();
    const float* enc_data = enc_results[0].GetTensorData<float>();
    pillar_features_.assign(enc_data, enc_data + enc_count);
    const std::size_t expected_pillar =
        static_cast<std::size_t>(num_voxels) * config_.encoder_out_feature_size;
    if (pillar_features_.size() != expected_pillar) {
        if (error != nullptr) {
            *error = "encoder output size mismatch: " +
                     std::to_string(pillar_features_.size()) +
                     " != " + std::to_string(expected_pillar);
        }
        return false;
    }

    // Scatter pillar features on the full voxel grid (Autoware scatter kernel).
    const std::size_t grid_xy = config_.grid_size_x * config_.grid_size_y;
    const std::size_t channels = config_.encoder_out_feature_size;
    spatial_features_.assign(grid_xy * channels, 0.0f);
    for (int i = 0; i < num_voxels; ++i) {
        const int iy = voxels.coords[static_cast<std::size_t>(i) * 3 + 1];
        const int ix = voxels.coords[static_cast<std::size_t>(i) * 3 + 2];
        if (iy < 0 || ix < 0 || iy >= static_cast<int>(config_.grid_size_y) ||
            ix >= static_cast<int>(config_.grid_size_x)) {
            continue;
        }
        for (std::size_t c = 0; c < channels; ++c) {
            spatial_features_[(c * config_.grid_size_y + iy) *
                                  config_.grid_size_x +
                              ix] =
                pillar_features_[static_cast<std::size_t>(i) * channels + c];
        }
    }

    const auto head_start = std::chrono::steady_clock::now();
    const std::array<int64_t, 4> head_shape = {
        1, static_cast<int64_t>(channels),
        static_cast<int64_t>(config_.grid_size_y),
        static_cast<int64_t>(config_.grid_size_x)};
    Ort::Value head_tensor = Ort::Value::CreateTensor<float>(
        impl_->memory, spatial_features_.data(), spatial_features_.size(),
        head_shape.data(), head_shape.size());
    const char* head_in_names[] = {kHeadInput};
    std::vector<const char*> head_out_names;
    head_out_names.reserve(impl_->head_outputs.size());
    for (const auto& name : impl_->head_outputs) {
        head_out_names.push_back(name.c_str());
    }
    std::vector<Ort::Value> head_results;
    try {
        head_results = impl_->head->Run(Ort::RunOptions{nullptr}, head_in_names,
                                        &head_tensor, 1, head_out_names.data(),
                                        head_out_names.size());
    } catch (const Ort::Exception& e) {
        if (error != nullptr)
            *error = std::string("head failed: ") + e.what();
        return false;
    }
    stats->head_ms = std::chrono::duration<double, std::milli>(
                         std::chrono::steady_clock::now() - head_start)
                         .count();

    std::vector<float>* slots[6] = {&outputs->heatmap, &outputs->reg,
                                    &outputs->height,  &outputs->dim,
                                    &outputs->rot,     &outputs->vel};
    const char* expected_names[6] = {"heatmap", "reg", "height",
                                     "dim",     "rot", "vel"};
    for (std::size_t i = 0; i < impl_->head_outputs.size(); ++i) {
        int slot = -1;
        for (int k = 0; k < 6; ++k) {
            if (impl_->head_outputs[i] == expected_names[k]) {
                slot = k;
                break;
            }
        }
        if (slot < 0) {
            continue;
        }
        const auto info = head_results[i].GetTensorTypeAndShapeInfo();
        const size_t count = info.GetElementCount();
        const float* data = head_results[i].GetTensorData<float>();
        slots[slot]->assign(data, data + count);
    }
    return true;
}

}  // namespace centerpoint
}  // namespace perception
}  // namespace autonomy
