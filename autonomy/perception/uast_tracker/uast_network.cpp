/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "autonomy/perception/uast_tracker/uast_network.hpp"

#include "autonomy/common/network/backend/engine.hpp"
#include "autonomy/common/network/common/tensor.hpp"
#include "autonomy/perception/yolo_detector/inference/model_session.hpp"

#include <utility>

namespace autonomy {
namespace perception {
namespace uast {
namespace {

constexpr size_t kDepthCount = 1 * 1 * 96 * 160;
constexpr size_t kMaskCount = 1 * 1 * 24 * 40;
constexpr size_t kObsCount = 1 * 9 * 3 * 5;
constexpr size_t kEndstateCount = 9 * 3 * 5;
constexpr size_t kScoreCount = 3 * 5;

bool CopyOutput(const common::network::TensorMap& outputs,
                const std::string& name, float* dst, size_t count,
                std::string* error) {
    const auto it = outputs.find(name);
    if (it == outputs.end()) {
        *error = "UAST model output missing: " + name;
        return false;
    }
    const float* data = nullptr;
    size_t elements = 0;
    std::string view_error;
    if (!it->second.TryViewFloat32(&data, &elements, &view_error)) {
        *error = "UAST output " + name + " is not float32: " + view_error;
        return false;
    }
    if (elements != count) {
        *error = "UAST output " + name + " has " +
                 std::to_string(elements) + " elements, expected " +
                 std::to_string(count);
        return false;
    }
    for (size_t i = 0; i < count; ++i) {
        dst[i] = data[i];
    }
    return true;
}

}  // namespace

UastNetwork::UastNetwork() = default;
UastNetwork::~UastNetwork() = default;

bool UastNetwork::Load(const std::string& model_path,
                       const std::string& backend, std::string* error) {
    engine_.reset();
    last_error_.clear();
    if (model_path.empty()) {
        last_error_ = "UAST model path is empty";
        if (error != nullptr) *error = last_error_;
        return false;
    }
    engine_ = inference::LoadModelSession(model_path, backend, &last_error_);
    if (!engine_) {
        if (last_error_.empty()) last_error_ = "failed to load UAST model";
        if (error != nullptr) *error = last_error_;
        return false;
    }
    const auto inputs = engine_->GetInputInfos();
    const auto outputs = engine_->GetOutputInfos();
    if (inputs.size() != 3 || outputs.size() != 2) {
        last_error_ = "UAST model must expose 3 inputs (depth, mask, obs) and "
                      "2 outputs (endstate, score)";
        engine_.reset();
        if (error != nullptr) *error = last_error_;
        return false;
    }
    return true;
}

bool UastNetwork::Infer(const std::vector<float>& depth,
                        const std::vector<float>& mask,
                        const std::vector<float>& obs,
                        std::array<float, kEndstateCount>* endstate,
                        std::array<float, kScoreCount>* score,
                        std::string* error) {
    if (!engine_) {
        *error = "UAST network is not loaded";
        return false;
    }
    if (depth.size() != kDepthCount || mask.size() != kMaskCount ||
        obs.size() != kObsCount) {
        *error = "UAST input size mismatch";
        return false;
    }

    common::network::TensorMap inputs;
    inputs.emplace("depth", common::network::Tensor::FromFloat32(depth));
    inputs.emplace("mask", common::network::Tensor::FromFloat32(mask));
    inputs.emplace("obs", common::network::Tensor::FromFloat32(obs));

    common::network::TensorMap outputs;
    if (!engine_->Run(inputs, &outputs)) {
        *error = "UAST inference failed: " + engine_->GetLastError();
        return false;
    }
    if (!CopyOutput(outputs, "endstate", endstate->data(), kEndstateCount,
                    error) ||
        !CopyOutput(outputs, "score", score->data(), kScoreCount, error)) {
        return false;
    }
    return true;
}

}  // namespace uast
}  // namespace perception
}  // namespace autonomy
