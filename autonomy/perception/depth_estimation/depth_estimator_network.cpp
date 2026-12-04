/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include "autonomy/perception/depth_estimation/depth_estimator_network.hpp"

#include "autonomy/common/logging.hpp"

#include <onnxruntime_cxx_api.h>

#include <array>
#include <chrono>
#include <utility>

namespace autonomy {
namespace perception {
namespace depthestimation {
namespace {

const char* kImageInput = "image";
const char* kDepthInput = "depth";
const char* kDepthOutput = "depth_out";
const char* kMaskOutput = "mask_out";

}  // namespace

struct DepthEstimatorNetwork::Impl {
    Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "depth_estimation"};
    Ort::MemoryInfo memory{
        Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)};
    Ort::SessionOptions options;
    std::unique_ptr<Ort::Session> session;
    std::string provider = "cpu";
    double last_infer_ms = 0.0;

    void Configure(const std::string& requested) {
        options.SetGraphOptimizationLevel(
            GraphOptimizationLevel::ORT_ENABLE_ALL);
        options.SetIntraOpNumThreads(4);
        if (requested == "cuda") {
            OrtCUDAProviderOptions cuda_options{};
            cuda_options.device_id = 0;
            try {
                options.AppendExecutionProvider_CUDA(cuda_options);
                provider = "cuda";
                AINFO << "DepthEstimation ONNX Runtime: CUDAExecutionProvider";
            } catch (const Ort::Exception& e) {
                AWARN << "DepthEstimation CUDA EP unavailable (" << e.what()
                      << "), falling back to CPU";
            }
        }
        if (provider != "cuda") {
            AINFO << "DepthEstimation ONNX Runtime: CPUExecutionProvider";
        }
    }
};

DepthEstimatorNetwork::DepthEstimatorNetwork() = default;
DepthEstimatorNetwork::~DepthEstimatorNetwork() = default;

bool DepthEstimatorNetwork::Load(const DepthEstimatorConfig& config,
                                 std::string* error) {
    config_ = config;
    impl_ = std::make_unique<Impl>();
    impl_->Configure(config_.execution_provider);
    try {
        impl_->session = std::make_unique<Ort::Session>(
            impl_->env, config_.model_path.c_str(), impl_->options);
    } catch (const Ort::Exception& e) {
        *error = "cannot load " + config_.model_path + ": " + e.what();
        return false;
    }

    const std::array<int64_t, 4> image_shape = {
        1, 3, static_cast<int64_t>(config_.input_height),
        static_cast<int64_t>(config_.input_width)};
    const std::array<int64_t, 3> depth_shape = {
        1, static_cast<int64_t>(config_.input_height),
        static_cast<int64_t>(config_.input_width)};
    std::vector<float> warm_image(static_cast<std::size_t>(3) *
                                      config_.input_height *
                                      config_.input_width,
                                  0.0f);
    std::vector<float> warm_depth(
        static_cast<std::size_t>(config_.input_height) * config_.input_width,
        0.0f);
    std::vector<float> out_depth, out_mask;
    if (!Run(warm_image, warm_depth, config_.input_height, config_.input_width,
             &out_depth, &out_mask, error)) {
        return false;
    }
    AINFO << "DepthEstimation model ready: " << config_.model_path
          << " (warmup " << impl_->last_infer_ms << " ms)";
    return true;
}

bool DepthEstimatorNetwork::Run(const std::vector<float>& image,
                                const std::vector<float>& depth, int height,
                                int width, std::vector<float>* depth_out,
                                std::vector<float>* mask_out,
                                std::string* error) {
    if (!impl_ || !impl_->session) {
        *error = "depth model is not loaded";
        return false;
    }
    const std::size_t pixels = static_cast<std::size_t>(height) * width;
    if (image.size() != pixels * 3 || depth.size() != pixels) {
        *error = "input tensor size mismatch";
        return false;
    }
    const std::array<int64_t, 4> image_shape = {
        1, 3, static_cast<int64_t>(height), static_cast<int64_t>(width)};
    const std::array<int64_t, 3> depth_shape = {1, static_cast<int64_t>(height),
                                                static_cast<int64_t>(width)};
    Ort::Value image_tensor = Ort::Value::CreateTensor<float>(
        impl_->memory, const_cast<float*>(image.data()), image.size(),
        image_shape.data(), image_shape.size());
    Ort::Value depth_tensor = Ort::Value::CreateTensor<float>(
        impl_->memory, const_cast<float*>(depth.data()), depth.size(),
        depth_shape.data(), depth_shape.size());

    const char* input_names[] = {kImageInput, kDepthInput};
    const char* output_names[] = {kDepthOutput, kMaskOutput};
    const auto start = std::chrono::steady_clock::now();
    std::vector<Ort::Value> outputs;
    try {
        outputs = impl_->session->Run(Ort::RunOptions{nullptr}, input_names,
                                      &image_tensor, 2, output_names, 2);
    } catch (const Ort::Exception& e) {
        *error = std::string("inference failed: ") + e.what();
        return false;
    }
    impl_->last_infer_ms = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - start)
                               .count();

    if (outputs.size() != 2 || !outputs[0].IsTensor() ||
        !outputs[1].IsTensor()) {
        *error = "unexpected model outputs";
        return false;
    }
    const auto depth_info = outputs[0].GetTensorTypeAndShapeInfo();
    const auto mask_info = outputs[1].GetTensorTypeAndShapeInfo();
    const std::size_t depth_count = depth_info.GetElementCount();
    const std::size_t mask_count = mask_info.GetElementCount();
    if (depth_count != pixels || mask_count != pixels) {
        *error = "output tensor size mismatch";
        return false;
    }
    const float* depth_data = outputs[0].GetTensorData<float>();
    const float* mask_data = outputs[1].GetTensorData<float>();
    depth_out->assign(depth_data, depth_data + pixels);
    mask_out->assign(mask_data, mask_data + pixels);
    return true;
}

double DepthEstimatorNetwork::last_infer_ms() const {
    return impl_ ? impl_->last_infer_ms : 0.0;
}

}  // namespace depthestimation
}  // namespace perception
}  // namespace autonomy
