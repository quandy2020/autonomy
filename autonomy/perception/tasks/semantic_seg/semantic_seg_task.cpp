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

#include "autonomy/perception/tasks/semantic_seg/semantic_seg_task.hpp"

#include "autonomy/perception/engine/binding.hpp"
#include "autonomy/perception/engine/options.hpp"
#include "autonomy/perception/inference/image_input.hpp"
#include "autonomy/perception/tasks/task_base.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <opencv2/core/utility.hpp>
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
                    const common::network::TransformMeta& meta = {}, const cv::Rect& content = {}) {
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

struct Span {
    int begin;
    int end;
    int lo;
    int hi;
};

std::vector<Span> LinearSpans(int input, std::vector<float>* weights) {
    const double scale = static_cast<double>(input) / weights->size();
    std::vector<Span> spans;
    spans.reserve(input + 1U);
    for (int i = 0; i < static_cast<int>(weights->size()); ++i) {
        // Match cv::INTER_LINEAR: half-pixel centres with replicated borders.
        const float coord = std::clamp(static_cast<float>((i + 0.5) * scale - 0.5),
                                       0.0F, static_cast<float>(input - 1));
        const int lo = static_cast<int>(coord);
        const int hi = std::min(lo + 1, input - 1);
        (*weights)[i] = coord - lo;
        if (spans.empty() || spans.back().lo != lo)
            spans.push_back({i, i + 1, lo, hi});
        else
            spans.back().end = i + 1;
    }
    return spans;
}

}  // namespace

cv::Mat ResizeStretchLogits(const float* logits, int classes, cv::Size grid, cv::Size source) {
    if (source.width < grid.width || source.height < grid.height || source == grid ||
        grid.height > std::numeric_limits<int>::max() / grid.width)
        return DenseArgmax(logits, classes, grid, source);

    const cv::Mat planar(classes, grid.area(), CV_32FC1, const_cast<float*>(logits));
    // Unusual scores keep the dense path's NaN/Inf semantics.
    if (!cv::checkRange(planar, true, nullptr, -1e20, 1e20))
        return DenseArgmax(logits, classes, grid, source);
    cv::Mat interleaved;
    cv::transpose(planar, interleaved);
    cv::Mat labels(source, CV_8UC1);
    std::vector<float> wx(source.width), wy(source.height);
    const auto xs = LinearSpans(grid.width, &wx);
    const auto ys = LinearSpans(grid.height, &wy);
    struct Candidate {
        float tl, tr, bl, br;
        uint8_t id;
    };
    const auto render_rows = [&](const cv::Range& range) {
        std::array<float, 255> upper{};
        std::array<Candidate, 255> candidates{};
        for (int band = range.start; band < range.end; ++band) {
            const auto& y = ys[band];
            for (const auto& x : xs) {
                const auto* tl = interleaved.ptr<float>(y.lo * grid.width + x.lo);
                const auto* tr = interleaved.ptr<float>(y.lo * grid.width + x.hi);
                const auto* bl = interleaved.ptr<float>(y.hi * grid.width + x.lo);
                const auto* br = interleaved.ptr<float>(y.hi * grid.width + x.hi);
                float best_lower = -std::numeric_limits<float>::infinity();
                float magnitude = 0.0F;
                for (int c = 0; c < classes; ++c) {
                    const float lo = std::min(std::min(tl[c], tr[c]), std::min(bl[c], br[c]));
                    const float hi = std::max(std::max(tl[c], tr[c]), std::max(bl[c], br[c]));
                    best_lower = std::max(best_lower, lo);
                    magnitude = std::max(magnitude, std::max(std::abs(lo), std::abs(hi)));
                    upper[c] = hi;
                }
                // A bilinear score lies between its four corners. If a class's
                // upper bound is below another's lower bound it cannot win. Keep
                // a margin around the bound for float rounding (including ties).
                const float threshold = best_lower - 8.0F * std::numeric_limits<float>::epsilon() *
                                                         std::max(1.0F, magnitude);
                size_t n = 0;
                for (int c = 0; c < classes; ++c) {
                    if (upper[c] >= threshold)
                        candidates[n++] = {tl[c], tr[c], bl[c], br[c], static_cast<uint8_t>(c)};
                }
                for (int row = y.begin; row < y.end; ++row) {
                    auto* out = labels.ptr<uint8_t>(row);
                    if (n == 1) {
                        std::fill(out + x.begin, out + x.end, candidates[0].id);
                        continue;
                    }
                    for (int col = x.begin; col < x.end; ++col) {
                        float best = -std::numeric_limits<float>::infinity();
                        uint8_t id = 255;
                        for (size_t i = 0; i < n; ++i) {
                            const auto& value = candidates[i];
                            const float top = value.tl * (1.0F - wx[col]) + value.tr * wx[col];
                            const float bottom = value.bl * (1.0F - wx[col]) + value.br * wx[col];
                            const float score = top * (1.0F - wy[row]) + bottom * wy[row];
                            if (score > best) {
                                best = score;
                                id = value.id;
                            }
                        }
                        out[col] = id;
                    }
                }
            }
        }
    };
    const cv::Range bands(0, static_cast<int>(ys.size()));
    // Each band owns disjoint output rows and its own candidate scratch.
    // Cap the work at four stripes so this decoder does not fan out across
    // all cores while the other perception heads are running.
    if (static_cast<int64_t>(grid.area()) * classes >= 256 * 1024 && bands.size() >= 4)
        cv::parallel_for_(bands, render_rows, 4);
    else
        render_rows(bands);
    return labels;
}

bool Decode(const common::network::Engine& engine,
            const proto::BaseOptions& options,
            const automsgs::msgs::sensor_msgs::Image& rgb, Outputs* outputs,
            std::string* error) {
    if (!outputs) {
        SetTaskError(error, "Missing semantic output.");
        return false;
    }
    const auto* task = FindTask(options, proto::TASK_SEMANTIC);
    const auto binding = task ? ResolveBinding(options, *task) : std::nullopt;
    const bool yolo = binding && binding->family == proto::MODEL_FAMILY_YOLO;
    using common::network::NormalizePolicy;
    using common::network::ResizePolicy;
    common::network::RunResult result;
    if (!RunImageInference(engine, options, rgb,
                           yolo ? ResizePolicy::kLetterbox : ResizePolicy::kStretch,
                           &result, error,
                           yolo ? NormalizePolicy::kZeroOne : NormalizePolicy::kImageNet))
        return false;

    const auto infos = engine.GetOutputInfos();
    const auto name = OutputName(options, proto::TASK_SEMANTIC, yolo ? "output0" : "logits");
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
    const auto content = yolo ? LetterboxContent(result.meta) : cv::Rect();
    if (yolo && content.empty()) {
        SetTaskError(error, "Invalid semantic letterbox geometry.");
        return false;
    }
    cv::Mat labels;
    if (yolo && shape.size() == 3) {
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
        const auto classes = static_cast<int>(shape[1]);
        labels = yolo ? DenseArgmax(data, classes, grid, size, result.meta, content)
                      : ResizeStretchLogits(data, classes, grid, size);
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
