/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#ifndef AUTONOMY_PERCEPTION_DEPTH_ESTIMATION_COMPONENT_HPP_
#define AUTONOMY_PERCEPTION_DEPTH_ESTIMATION_COMPONENT_HPP_

#include "autonomy/perception/depth_estimation/depth_estimator.hpp"
#include "autonomy/perception/depth_estimation/proto/depth_estimator_component_config.pb.h"

#include "autolink/component/component.hpp"

#include <automsgs/msgs/sensor_msgs/image.pb.h>

#include <memory>
#include <string>

namespace autonomy {
namespace perception {
namespace depthestimation {

// LingBot-Depth RGB-D refinement component:
//   readers: /perception/depth_estimation/rgb + .../raw_depth
//   writers: refined 32FC1 depth, mono8 mask, preview image, frame stats.
class DepthEstimatorComponent final
    : public autolink::Component<automsgs::msgs::sensor_msgs::Image,
                                 automsgs::msgs::sensor_msgs::Image>
{
public:
    using Image = automsgs::msgs::sensor_msgs::Image;

    ~DepthEstimatorComponent() override;

    bool Init() override;
    bool Proc(const std::shared_ptr<Image>& rgb,
              const std::shared_ptr<Image>& depth) override;

protected:
    void Clear() override;

private:
    void Publish(const Image& rgb, const cv::Mat& bgr, const cv::Mat& raw_depth,
                 const DepthResult& result);

    proto::DepthEstimatorComponentConfig options_;
    std::unique_ptr<DepthEstimator> estimator_;
    std::shared_ptr<autolink::Writer<Image>> refined_writer_;
    std::shared_ptr<autolink::Writer<Image>> mask_writer_;
    std::shared_ptr<autolink::Writer<Image>> preview_writer_;
    std::shared_ptr<autolink::Writer<proto::DepthEstimationFrame>>
        frame_writer_;
    std::string frame_id_;
    int frame_count_ = 0;
};

}  // namespace depthestimation
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_DEPTH_ESTIMATION_COMPONENT_HPP_
