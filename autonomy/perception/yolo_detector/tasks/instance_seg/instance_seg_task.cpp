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

#include "autonomy/perception/yolo_detector/engine/binding.hpp"
#include "autonomy/perception/yolo_detector/tasks/instance_seg/instance_seg_task.hpp"

#include "autonomy/perception/yolo_detector/tasks/task_base.hpp"
#include "autonomy/perception/yolo_detector/engine/options.hpp"
#include "autonomy/perception/yolo_detector/inference/image_input.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>
#include <opencv2/imgproc.hpp>

namespace autonomy {
namespace perception {
namespace base {
namespace segment {
namespace {

cv::Mat InstanceMask(const cv::Mat& bank, const float* row, size_t row_index,
                     int columns, cv::Size grid, const common::network::TransformMeta& meta,
                     const cv::Rect& content, const cv::Rect& source_box) {
    cv::Mat prediction;
    if (columns > 6) {
        const cv::Mat weights(1, columns - 6, CV_32FC1, const_cast<float*>(row + 6));
        cv::gemm(weights, bank, 1, cv::noArray(), 0, prediction);
        prediction = prediction.reshape(1, grid.height);
        // Prototype masks are logits on the model grid. Crop to the predicted
        // box before removing letterbox padding and restoring source pixels.
        const double sx = grid.width / static_cast<double>(meta.input_width);
        const double sy = grid.height / static_cast<double>(meta.input_height);
        const auto bound = [](double v, int extent) {
            return static_cast<int>(std::ceil(std::clamp(v, 0.0, static_cast<double>(extent))));
        };
        const int l = bound(row[0] * sx, grid.width);
        const int t = bound(row[1] * sy, grid.height);
        const int r = bound(row[2] * sx, grid.width);
        const int b = bound(row[3] * sy, grid.height);
        cv::Mat cropped = cv::Mat::zeros(grid, CV_32FC1);
        if (r > l && b > t) {
            const cv::Rect box(l, t, r - l, b - t);
            prediction(box).copyTo(cropped(box));
        }
        prediction = std::move(cropped);
    } else {
        prediction = bank.row(static_cast<int>(row_index)).reshape(1, grid.height);
    }

    cv::Mat network_size;
    cv::resize(prediction, network_size, {meta.input_width, meta.input_height}, 0, 0, cv::INTER_LINEAR);
    cv::Mat restored;
    cv::resize(network_size(content), restored, {meta.source_width, meta.source_height}, 0, 0, cv::INTER_LINEAR);
    cv::Mat binary = cv::Mat::zeros(restored.size(), CV_8UC1);
    if (!source_box.empty()) {
        cv::Mat roi = binary(source_box);
        cv::compare(restored(source_box), columns > 6 ? 0.0 : 0.5, roi,
                    columns > 6 ? cv::CMP_GT : cv::CMP_GE);
    }
    return binary;
}

}  // namespace

bool Decode(const common::network::Engine& engine,
            const proto::BaseOptions& options,
            const automsgs::msgs::sensor_msgs::Image& rgb, Outputs* outputs,
            std::string* error) {
    if (!outputs) {
        SetTaskError(error, "Missing task output.");
        return false;
    }
    common::network::RunResult result;
    if (!RunImageInference(engine, options, rgb, common::network::ResizePolicy::kLetterbox,
                           &result, error))
        return false;
    const auto infos = engine.GetOutputInfos();
    const float* data = nullptr;
    size_t count = 0;
    std::vector<int64_t> shape;
    const auto name = OutputName(options, proto::TASK_SEGMENT, "output0");
    if (!ReadPrimaryOutput(result, infos, name, &data, &count, &shape, error))
        return false;
    if (shape.size() != 3 || shape[0] != 1 || shape[1] <= 0 ||
        shape[1] > std::numeric_limits<int>::max() || shape[2] < 6 ||
        shape[2] > std::numeric_limits<int>::max() ||
        !std::isfinite(result.meta.scale_gain) || result.meta.scale_gain <= 0.0) {
        SetTaskError(error, "YOLO26 segment requires [1,N,6] or [1,N,6+mask_coefficients].");
        return false;
    }
    const int columns = static_cast<int>(shape[2]);
    const bool prototype = columns > 6;
    const auto* task = FindTask(options, proto::TASK_SEGMENT);
    const bool decode_masks = task && (!task->instance_masks_topic().empty() || !task->preview_topic().empty());
    cv::Mat mask_bank;
    cv::Size mask_grid;
    cv::Rect content;
    if (decode_masks) {
        const auto mask_name = task->mask_output_name().empty()
            ? (prototype ? "output1" : "masks") : task->mask_output_name();
        const float* masks = nullptr;
        size_t mask_count = 0;
        std::vector<int64_t> dims;
        if (!ReadPrimaryOutput(result, infos, mask_name, &masks, &mask_count, &dims, error))
            return false;
        content = LetterboxContent(result.meta);
        if (content.empty() || dims.size() != 4 || dims[0] != 1 ||
            dims[1] != (prototype ? columns - 6 : shape[1]) ||
            dims[2] <= 0 || dims[3] <= 0 || dims[2] > std::numeric_limits<int>::max() / dims[3] ||
            (!prototype && (dims[2] != result.meta.input_height || dims[3] != result.meta.input_width))) {
            SetTaskError(error, "Segment mask output must be [1,C,H,W] prototypes or [1,N,input_height,input_width].");
            return false;
        }
        mask_grid = {static_cast<int>(dims[3]), static_cast<int>(dims[2])};
        mask_bank = cv::Mat(static_cast<int>(dims[1]), mask_grid.area(), CV_32FC1,
                            const_cast<float*>(masks));
    }

    outputs->instance_masks.Clear();
    outputs->instance_masks.mutable_header()->CopyFrom(rgb.header());
    auto& detections = outputs->masks;
    detections.Clear();
    detections.mutable_header()->CopyFrom(rgb.header());
    for (size_t i = 0; i < count; i += columns) {
        const auto* row = data + i;
        if (!std::all_of(row, row + (decode_masks ? columns : 6), [](float value) { return std::isfinite(value); }) ||
            row[4] < options.confidence_threshold() || row[4] > 1 ||
            row[5] < 0 || static_cast<double>(row[5]) >= options.class_names_size() ||
            std::floor(row[5]) != row[5]) {
            continue;
        }
        const auto map = [&](float coord, int pad, uint32_t extent) {
            return std::clamp((coord - pad) / result.meta.scale_gain, 0.0,
                              static_cast<double>(extent));
        };
        const double x1 = map(row[0], result.meta.padding_left, rgb.width());
        const double y1 = map(row[1], result.meta.padding_top, rgb.height());
        const double x2 = map(row[2], result.meta.padding_left, rgb.width());
        const double y2 = map(row[3], result.meta.padding_top, rgb.height());
        if (x2 <= x1 || y2 <= y1)
            continue;
        auto* detection = detections.add_detections();
        detection->mutable_header()->CopyFrom(rgb.header());
        auto* box = detection->mutable_bbox();
        box->mutable_center()->mutable_position()->set_x((x1 + x2) / 2);
        box->mutable_center()->mutable_position()->set_y((y1 + y2) / 2);
        box->set_size_x(x2 - x1);
        box->set_size_y(y2 - y1);
        auto* hypothesis = detection->add_results()->mutable_hypothesis();
        hypothesis->set_class_id(options.class_names(static_cast<int>(row[5])));
        hypothesis->set_score(row[4]);
        if (decode_masks) {
            const cv::Rect source_box(cv::Point(std::ceil(x1), std::ceil(y1)),
                                      cv::Point(std::ceil(x2), std::ceil(y2)));
            const auto mask = InstanceMask(mask_bank, row, i / columns, columns, mask_grid,
                                           result.meta, content, source_box);
            auto* image = outputs->instance_masks.add_masks();
            image->set_width(rgb.width());
            image->set_height(rgb.height());
            image->set_step(rgb.width());
            image->set_encoding("mono8");
            image->set_data(reinterpret_cast<const char*>(mask.data), mask.total());
        }
        if (static_cast<uint32_t>(detections.detections_size()) >= options.max_detections())
            break;
    }
    return true;
}

}  // namespace segment
}  // namespace base
}  // namespace perception
}  // namespace autonomy
