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

#include "autonomy/perception/yolo_detector/tasks/semantic_seg/semantic_seg_task.hpp"

#include "autonomy/perception/yolo_detector/engine/binding.hpp"
#include "autonomy/perception/yolo_detector/engine/options.hpp"
#include "autonomy/perception/yolo_detector/inference/image_input.hpp"
#include "autonomy/perception/yolo_detector/tasks/task_base.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/imgproc.hpp>
#include <vector>

namespace autonomy::perception::base::semantic {
namespace {

bool IsImageShape(const std::vector<int64_t>& shape) {
    return shape.size() >= 3 && shape[0] == 1 &&
           shape[shape.size() - 2] > 0 && shape[shape.size() - 2] <= std::numeric_limits<int>::max() &&
           shape.back() > 0 && shape.back() <= std::numeric_limits<int>::max();
}

void ResizeToSource(const cv::Mat& input, const common::network::TransformMeta& meta,
                    const cv::Rect& content, const cv::Size& source_size,
                    int interpolation, cv::Mat* output) {
    if (content.empty()) {
        cv::resize(input, *output, source_size, 0, 0, interpolation);
    } else {
        cv::Mat network_size = input;
        if (input.size() != cv::Size(meta.input_width, meta.input_height))
            cv::resize(input, network_size, {meta.input_width, meta.input_height},
                       0, 0, interpolation);
        cv::resize(network_size(content), *output, source_size, 0, 0, interpolation);
    }
}

cv::Mat DenseArgmax(const float* logits, int classes, cv::Size grid, cv::Size source,
                    const common::network::TransformMeta& meta, const cv::Rect& content) {
    const auto pixels = static_cast<size_t>(grid.width) * grid.height;
    cv::Mat labels(source, CV_8UC1, cv::Scalar(255));
    cv::Mat best(source, CV_32FC1, cv::Scalar(-std::numeric_limits<float>::infinity()));
    cv::Mat score, better;
    for (int c = 0; c < classes; ++c) {
        cv::Mat plane(grid, CV_32FC1, const_cast<float*>(logits + c * pixels));
        ResizeToSource(plane, meta, content, source, cv::INTER_LINEAR, &score);
        cv::compare(score, best, better, cv::CMP_GT);
        score.copyTo(best, better);
        labels.setTo(cv::Scalar(c), better);
    }
    return labels;
}

}  // namespace

bool Decode(const common::network::Engine& engine,
            const proto::BaseOptions& options,
            const automsgs::msgs::sensor_msgs::Image& rgb, Outputs* outputs,
            std::string* error) {
    if (!outputs) {
        SetTaskError(error, "Missing semantic output.");
        return false;
    }
    using common::network::NormalizePolicy;
    using common::network::ResizePolicy;
    common::network::RunResult result;
    if (!RunImageInference(engine, options, rgb, ResizePolicy::kLetterbox, &result, error,
                           NormalizePolicy::kZeroOne))
        return false;

    const auto infos = engine.GetOutputInfos();
    const auto name = OutputName(options, proto::TASK_SEMANTIC, "output0");
    const auto tensor = result.outputs.find(name);
    const auto info = std::find_if(infos.begin(), infos.end(), [&](const auto& i) {
        return i.name == name;
    });
    std::vector<int64_t> shape;
    if (tensor == result.outputs.end() || info == infos.end() ||
        !common::network::ResolveShapeForElementCount(*info, tensor->second.element_count(), &shape, error) ||
        !IsImageShape(shape)) {
        SetTaskError(error, "Invalid semantic tensor: " + name);
        return false;
    }

    const cv::Size size(result.meta.source_width, result.meta.source_height);
    const cv::Size grid(static_cast<int>(shape.back()), static_cast<int>(shape[shape.size() - 2]));
    const size_t pixels = static_cast<size_t>(grid.width) * grid.height;
    const auto content = LetterboxContent(result.meta);
    if (content.empty()) {
        SetTaskError(error, "Invalid semantic letterbox geometry.");
        return false;
    }
    cv::Mat labels;
    if (shape.size() == 3) {
        // Official exports can bake ArgMax into the graph. Never interpolate IDs.
        cv::Mat grid_ids;
        if (tensor->second.element_type() == common::network::ElementType::kUint8) {
            grid_ids = cv::Mat(grid, CV_8UC1, const_cast<uint8_t*>(tensor->second.bytes()));
        } else {
            const auto classes = tensor->second.ToFloat32(error);
            if (classes.size() != pixels) {
                SetTaskError(error, "Semantic class map must contain one ID per pixel.");
                return false;
            }
            grid_ids.create(grid, CV_8UC1);
            for (size_t i = 0; i < pixels; ++i) {
                const float value = classes[i];
                grid_ids.data[i] = std::isfinite(value) && value >= 0 && value <= 255 &&
                                           std::floor(value) == value
                                       ? static_cast<uint8_t>(value) : 255;
            }
        }
        ResizeToSource(grid_ids, result.meta, content, size, cv::INTER_NEAREST, &labels);
    } else if (shape.size() == 4 && shape[1] >= 2 && shape[1] <= 255) {
        const float* data = nullptr;
        size_t count = 0;
        if (!tensor->second.TryViewFloat32(&data, &count, error) || !data)
            return false;
        labels = DenseArgmax(data, static_cast<int>(shape[1]), grid, size, result.meta, content);
    } else {
        SetTaskError(error, "Semantic output must be logits [1,C,H,W] or a YOLO class map [1,H,W].");
        return false;
    }

    auto& message = outputs->semantic;
    message.Clear();
    message.set_width(rgb.width());
    message.set_height(rgb.height());
    message.set_encoding("mono8");
    message.set_step(rgb.width());
    message.set_data(reinterpret_cast<const char*>(labels.data), labels.total());
    return true;
}

}  // namespace autonomy::perception::base::semantic
