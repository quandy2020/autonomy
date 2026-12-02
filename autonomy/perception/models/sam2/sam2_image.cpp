#include "autonomy/perception/models/sam2/sam2_image.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

#include <opencv2/imgproc.hpp>

namespace autonomy::perception::models::sam2 {
namespace {
namespace proto = base::proto;
constexpr int kInputSize = 1024;
constexpr int kLowMaskSize = 256;

void Add(proto::ObjectInferenceRequest* request, const char* name,
         const std::vector<float>& floats) {
    auto* tensor = request->add_inputs();
    tensor->set_name(name);
    tensor->set_type(proto::OBJECT_TENSOR_FLOAT32);
    tensor->set_data(reinterpret_cast<const char*>(floats.data()), floats.size() * sizeof(float));
}

const std::string& FloatOutput(const proto::ObjectInferenceResponse& response,
                               const char* name) {
    for (const auto& tensor : response.outputs()) {
        if (tensor.name() == name && tensor.type() == proto::OBJECT_TENSOR_FLOAT32 &&
            !tensor.data().empty() && tensor.data().size() % sizeof(float) == 0)
            return tensor.data();
    }
    throw std::runtime_error(std::string("Missing or invalid SAM2 output: ") + name);
}
}  // namespace

void Prepare(const cv::Mat& bgr, const std::vector<float>& point,
             const std::vector<float>& box, proto::ObjectInferenceRequest* request) {
    if (bgr.empty() || bgr.type() != CV_8UC3 || !request ||
        !((point.size() == 2 && box.empty()) || (box.size() == 4 && point.empty())))
        throw std::runtime_error("SAM2 requires a BGR image and one point or one box");
    std::vector<float> coordinates = point.empty() ? box : point;
    if (coordinates.size() == 4 && (coordinates[0] >= coordinates[2] || coordinates[1] >= coordinates[3]))
        throw std::runtime_error("SAM2 box must have positive area");
    for (size_t i = 0; i < coordinates.size(); ++i) {
        const float size = i % 2 == 0 ? bgr.cols : bgr.rows;
        if (!std::isfinite(coordinates[i]) || coordinates[i] < 0 || coordinates[i] >= size)
            throw std::runtime_error("SAM2 prompt lies outside the source image");
        coordinates[i] = coordinates[i] * kInputSize / size;
    }

    cv::Mat image;
    cv::resize(bgr, image, cv::Size(kInputSize, kInputSize));
    constexpr size_t plane = kInputSize * kInputSize;
    constexpr float mean[]{0.485f, 0.456f, 0.406f};
    constexpr float stddev[]{0.229f, 0.224f, 0.225f};
    std::vector<float> pixels(plane * 3);
    for (int y = 0; y < kInputSize; ++y) {
        const auto* row = image.ptr<cv::Vec3b>(y);
        for (int x = 0; x < kInputSize; ++x) {
            const size_t offset = static_cast<size_t>(y) * kInputSize + x;
            for (int c = 0; c < 3; ++c)
                pixels[c * plane + offset] = (row[x][2 - c] / 255.f - mean[c]) / stddev[c];
        }
    }
    Add(request, "image", pixels);
    Add(request, "point_coords", coordinates);
    Add(request, "point_labels", point.empty() ? std::vector<float>{2, 3} : std::vector<float>{1});
    Add(request, "mask_input", std::vector<float>(kLowMaskSize * kLowMaskSize));
    Add(request, "has_mask_input", {0});
}

Prediction Decode(const proto::ObjectInferenceResponse& response, cv::Size original_size) {
    const auto& raw_scores = FloatOutput(response, "iou_predictions");
    const auto& raw_masks = FloatOutput(response, "masks");
    const size_t count = raw_scores.size() / sizeof(float);
    if (count != 3 || original_size.width <= 0 || original_size.height <= 0 ||
        raw_masks.size() % (count * sizeof(float)) != 0)
        throw std::runtime_error("SAM2 expects three masks and three predicted IoUs");
    float scores[3];
    std::memcpy(scores, raw_scores.data(), sizeof(scores));
    if (!std::all_of(scores, scores + count, [](float score) { return std::isfinite(score); }))
        throw std::runtime_error("SAM2 returned a non-finite predicted IoU");
    const size_t index = std::max_element(scores, scores + count) - scores;
    const size_t pixels = raw_masks.size() / (count * sizeof(float));
    const auto side = static_cast<int>(std::sqrt(static_cast<double>(pixels)));
    if ((side != kInputSize && side != kLowMaskSize) || static_cast<size_t>(side) * side != pixels)
        throw std::runtime_error("SAM2 returned an unsupported mask raster");
    cv::Mat logits(side, side, CV_32F);
    std::memcpy(logits.data, raw_masks.data() + index * pixels * sizeof(float), pixels * sizeof(float));
    if (!cv::checkRange(logits, true)) throw std::runtime_error("SAM2 returned non-finite mask logits");
    cv::Mat fitted;
    cv::resize(logits, fitted, original_size);
    Prediction result;
    cv::compare(fitted, 0, result.mask, cv::CMP_GT);
    result.score = scores[index];
    return result;
}

}  // namespace autonomy::perception::models::sam2
