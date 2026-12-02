#ifndef AUTONOMY_PERCEPTION_TASKS_ROOM_SEGMENTATION_RRCE_IMAGE_HPP_
#define AUTONOMY_PERCEPTION_TASKS_ROOM_SEGMENTATION_RRCE_IMAGE_HPP_

#include <opencv2/core.hpp>

#include "autonomy/perception/proto/perception.pb.h"

namespace autonomy::perception::room_segmentation {

// Native client for the upstream 512x512 standardized RRCE demo raster.
// Origin is the lower-left map corner; rows in a raster image are top-down.
void PrepareRrceImage(const cv::Mat& bgr, double metres_per_cell,
                      cv::Point2d origin, double yaw,
                      base::proto::ObjectInferenceRequest* request);

cv::Mat DrawRrceContours(const cv::Mat& bgr, double metres_per_cell,
                        cv::Point2d origin, double yaw,
                        const base::proto::ObjectInferenceResponse& response);

}  // namespace autonomy::perception::room_segmentation

#endif  // AUTONOMY_PERCEPTION_TASKS_ROOM_SEGMENTATION_RRCE_IMAGE_HPP_
