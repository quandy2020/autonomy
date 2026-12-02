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

#include "autonomy/perception/tasks/depth/depth_task.hpp"

#include "autonomy/perception/engine/binding.hpp"
#include "autonomy/perception/inference/image_input.hpp"
#include "autonomy/perception/models/moge/moge_model.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
#include "autonomy/perception/tasks/task_base.hpp"
#include "autonomy/perception/engine/options.hpp"

namespace autonomy {
namespace perception {
namespace base {
namespace depth {
namespace {

struct ColumnSample {
    int left;
    int right;
    double weight;
};

void InterpolateRow(const float* source, const std::vector<ColumnSample>& columns,
                    double* output) {
    for (size_t x = 0; x < columns.size(); ++x) {
        const auto& p = columns[x];
        output[x] = std::lerp(source[p.left], source[p.right], p.weight);
    }
}

}  // namespace

cv::Mat ResizeDepthAlignCorners(const cv::Mat& input, cv::Size size) {
    if (input.size() == size)
        return input.clone();
    cv::Mat output(size, CV_32FC1);
    const double sy = size.height > 1 ? (input.rows - 1.0) / (size.height - 1) : 0.0;
    const double sx = size.width > 1 ? (input.cols - 1.0) / (size.width - 1) : 0.0;
    std::vector<ColumnSample> columns;
    columns.reserve(size.width);
    for (int x = 0; x < size.width; ++x) {
        const double fx = x * sx;
        const int x0 = static_cast<int>(fx);
        columns.push_back({x0, std::min(x0 + 1, input.cols - 1), fx - x0});
    }
    if (size.height <= input.rows) {
        // Downsampling rarely reuses a source row pair; avoid the scratch buffers.
        for (int y = 0; y < size.height; ++y) {
            const double fy = y * sy;
            const int y0 = static_cast<int>(fy);
            const auto* top = input.ptr<float>(y0);
            const auto* bottom = input.ptr<float>(std::min(y0 + 1, input.rows - 1));
            auto* row = output.ptr<float>(y);
            for (int x = 0; x < size.width; ++x) {
                const auto& p = columns[x];
                row[x] = static_cast<float>(std::lerp(std::lerp(top[p.left], top[p.right], p.weight),
                                                    std::lerp(bottom[p.left], bottom[p.right], p.weight),
                                                    fy - y0));
            }
        }
        return output;
    }

    // During upsampling consecutive rows share source rows. Keep the same
    // double-precision lerps but interpolate each source row only once.
    std::vector<double> top(size.width), bottom(size.width);
    int cached_top = -1, cached_bottom = -1;
    for (int y = 0; y < size.height; ++y) {
        const double fy = y * sy;
        const int y0 = static_cast<int>(fy);
        const int y1 = std::min(y0 + 1, input.rows - 1);
        if (cached_top != y0) {
            if (cached_bottom == y0) {
                top.swap(bottom);
                std::swap(cached_top, cached_bottom);
            } else {
                InterpolateRow(input.ptr<float>(y0), columns, top.data());
                cached_top = y0;
            }
        }
        if (y1 != y0 && cached_bottom != y1) {
            InterpolateRow(input.ptr<float>(y1), columns, bottom.data());
            cached_bottom = y1;
        }
        const auto& next = y1 == y0 ? top : bottom;
        auto* row = output.ptr<float>(y);
        for (int x = 0; x < size.width; ++x)
            row[x] = static_cast<float>(std::lerp(top[x], next[x], fy - y0));
    }
    return output;
}

namespace {

bool DecodeYolo(const common::network::Engine& engine, const proto::BaseOptions& options,
                const automsgs::msgs::sensor_msgs::Image& rgb, Outputs* outputs,
                std::string* error) {
    common::network::RunResult result;
    if (!RunImageInference(engine, options, rgb, common::network::ResizePolicy::kStretch,
                           &result, error))
        return false;
    const float* data = nullptr;
    size_t count = 0;
    std::vector<int64_t> shape;
    if (!ReadPrimaryOutput(result, engine.GetOutputInfos(),
                           OutputName(options, proto::TASK_DEPTH, "depth"),
                           &data, &count, &shape, error))
        return false;
    if ((shape.size() != 3 && shape.size() != 4) || shape[0] != 1 ||
        (shape.size() == 4 && shape[1] != 1) ||
        shape[shape.size() - 2] <= 0 || shape[shape.size() - 2] > std::numeric_limits<int>::max() ||
        shape.back() <= 0 || shape.back() > std::numeric_limits<int>::max()) {
        SetTaskError(error, "YOLO26 depth requires [1,1,H,W] or [1,H,W].");
        return false;
    }
    const cv::Mat raw(static_cast<int>(shape[shape.size() - 2]), static_cast<int>(shape.back()),
                      CV_32FC1, const_cast<float*>(data));
    const cv::Size model_size(result.meta.input_width, result.meta.input_height);
    const auto network_depth = raw.size() == model_size ? raw : ResizeDepthAlignCorners(raw, model_size);
    auto depth = ResizeDepthAlignCorners(network_depth, {result.meta.source_width, result.meta.source_height});
    auto* pixels = depth.ptr<float>();
    const size_t pixel_count = depth.total();
    bool has_valid_depth = false;
    for (size_t i = 0; i < pixel_count; ++i) {
        if (!std::isfinite(pixels[i]) || pixels[i] <= 0) {
            pixels[i] = std::numeric_limits<float>::quiet_NaN();
        } else {
            has_valid_depth = true;
        }
    }
    if (!has_valid_depth) {
        SetTaskError(error, "YOLO26 depth contains no positive finite values.");
        return false;
    }
    auto& message = outputs->depth;
    message.Clear();
    message.set_encoding("32FC1");
    message.set_width(rgb.width());
    message.set_height(rgb.height());
    message.set_step(rgb.width() * sizeof(float));
    message.set_data(reinterpret_cast<const char*>(pixels), pixel_count * sizeof(float));
    return true;
}

}  // namespace

bool Decode(const common::network::Engine& engine,
            const proto::BaseOptions& options,
            const automsgs::msgs::sensor_msgs::Image& rgb, Outputs* outputs,
            std::string* error) {
    if (outputs == nullptr) {
        SetTaskError(error, "outputs must not be null.");
        return false;
    }
    const auto* task = FindTask(options, proto::TASK_DEPTH);
    if (task == nullptr) {
        SetTaskError(error, "TASK_DEPTH options are missing.");
        return false;
    }
    switch (task->depth_backend()) {
        case proto::DEPTH_BACKEND_MOGE:
            return moge::Decode(engine, options, rgb, outputs, error);
        case proto::DEPTH_BACKEND_YOLO26:
            return DecodeYolo(engine, options, rgb, outputs, error);
        default:
            SetTaskError(error, "Unsupported monocular depth backend.");
            return false;
    }
}

}  // namespace depth
}  // namespace base
}  // namespace perception
}  // namespace autonomy
