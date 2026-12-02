#ifndef AUTONOMY_PERCEPTION_MODELS_SAM2_IMAGE_HPP_
#define AUTONOMY_PERCEPTION_MODELS_SAM2_IMAGE_HPP_

#include <opencv2/core.hpp>

#include <vector>

#include "autonomy/perception/proto/perception.pb.h"

namespace autonomy::perception::models::sam2 {

// Native preparation for the Hiera-T ONNX image encoder/decoder.
// A point is (x,y) and a box is (x1,y1,x2,y2) in source-image pixels.
void Prepare(const cv::Mat& bgr, const std::vector<float>& point,
             const std::vector<float>& box, base::proto::ObjectInferenceRequest* request);

struct Prediction {
    cv::Mat mask;
    float score = 0.f;
};

Prediction Decode(const base::proto::ObjectInferenceResponse& response,
                  cv::Size original_size);

}  // namespace autonomy::perception::models::sam2

#endif  // AUTONOMY_PERCEPTION_MODELS_SAM2_IMAGE_HPP_
