#include "autonomy/perception/yolo_detector/inference/image_input.hpp"

#include "autonomy/perception/yolo_detector/tasks/task_base.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

namespace autonomy::perception::base {

bool RunImageInference(
    const common::network::Engine& engine, const proto::BaseOptions& options,
    const automsgs::msgs::sensor_msgs::Image& rgb,
    common::network::ResizePolicy resize, common::network::RunResult* result,
    std::string* error, common::network::NormalizePolicy normalize) {
    if (rgb.width() == 0 || rgb.height() == 0 ||
        rgb.width() > std::numeric_limits<int>::max() ||
        rgb.height() > std::numeric_limits<int>::max() ||
        rgb.step() < 3ULL * rgb.width() ||
        rgb.data().size() < static_cast<uint64_t>(rgb.step()) * rgb.height() ||
        (rgb.encoding() != "rgb8" && rgb.encoding() != "bgr8")) {
        SetTaskError(error, "Invalid RGB input.");
        return false;
    }

    cv::Mat image(rgb.height(), rgb.width(), CV_8UC3,
                  const_cast<char*>(rgb.data().data()), rgb.step());
    common::network::PreprocessOptions prep;
    prep.resize = resize;
    prep.normalize = normalize;
    prep.default_width = options.input_width();
    prep.default_height = options.input_height();
    prep.swap_red_blue = rgb.encoding() == "bgr8";
    cv::Mat bgr;
    if (!prep.swap_red_blue && normalize == common::network::NormalizePolicy::kImageNet) {
        // Shared ImageNet preprocessing expects BGR input with its RGB swap.
        cv::cvtColor(image, bgr, cv::COLOR_RGB2BGR);
        image = bgr;
        prep.swap_red_blue = true;
    }
    return common::network::RunPipeline(
        const_cast<common::network::Engine*>(&engine), image, prep, result, error);
}

cv::Rect LetterboxContent(const common::network::TransformMeta& meta) {
    if (!std::isfinite(meta.scale_gain) || meta.scale_gain <= 0 ||
        meta.input_width <= 0 || meta.input_height <= 0 ||
        meta.source_width <= 0 || meta.source_height <= 0 ||
        meta.padding_left < 0 || meta.padding_left >= meta.input_width ||
        meta.padding_top < 0 || meta.padding_top >= meta.input_height)
        return {};
    return {meta.padding_left, meta.padding_top,
            std::min(meta.input_width - meta.padding_left,
                     static_cast<int>(std::round(meta.source_width * meta.scale_gain))),
            std::min(meta.input_height - meta.padding_top,
                     static_cast<int>(std::round(meta.source_height * meta.scale_gain)))};
}

bool ReadPrimaryOutput(
    const common::network::RunResult& result,
    const std::vector<common::network::ModelTensorInfo>& infos,
    const std::string& name, const float** data, size_t* count,
    std::vector<int64_t>* shape,
    std::string* error) {
    const auto output = result.outputs.find(name);
    const auto info = std::find_if(infos.begin(), infos.end(), [&](const auto& item) {
        return item.name == name;
    });
    if (output == result.outputs.end() || info == infos.end() ||
        !output->second.TryViewFloat32(data, count, error) || !*data) {
        SetTaskError(error, "Missing or invalid float32 output tensor: " + name);
        return false;
    }
    return common::network::ResolveShapeForElementCount(*info, *count, shape, error);
}

}  // namespace autonomy::perception::base

