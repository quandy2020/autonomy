/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#ifndef AUTONOMY_PERCEPTION_CENTER_POINT_DETECTOR_COMPONENT_HPP_
#define AUTONOMY_PERCEPTION_CENTER_POINT_DETECTOR_COMPONENT_HPP_

#include "autonomy/perception/center_point_detector/center_point_detector.hpp"
#include "autonomy/perception/center_point_detector/proto/center_point_detector_component_config.pb.h"

#include "autolink/component/component.hpp"

#include <automsgs/msgs/sensor_msgs/image.pb.h>
#include <automsgs/msgs/sensor_msgs/point_cloud2.pb.h>
#include <automsgs/msgs/vision_msgs/detection3d_array.pb.h>

#include <memory>
#include <string>
#include <vector>

namespace autonomy {
namespace perception {
namespace centerpoint {

// Apollo/Autoware-style perception component:
//   input : sensor_msgs/PointCloud2
//   output: vision_msgs/Detection3DArray + CenterPointFrame (velocities,
//           timings) + BEV preview image.
class CenterPointDetectorComponent final
    : public autolink::Component<automsgs::msgs::sensor_msgs::PointCloud2>
{
public:
    using PointCloud2 = automsgs::msgs::sensor_msgs::PointCloud2;
    using Image = automsgs::msgs::sensor_msgs::Image;
    using Detection3DArray = automsgs::msgs::vision_msgs::Detection3DArray;

    ~CenterPointDetectorComponent() override;

    bool Init() override;
    bool Proc(const std::shared_ptr<PointCloud2>& cloud) override;

protected:
    void Clear() override;

private:
    void PublishDetections(const PointCloud2& cloud,
                           const std::vector<CenterPointBox>& boxes);

    void PublishFrame(const PointCloud2& cloud,
                      const std::vector<CenterPointBox>& boxes);

    proto::CenterPointDetectorComponentConfig options_;
    std::unique_ptr<CenterPointDetector> detector_;
    std::shared_ptr<autolink::Writer<Detection3DArray>> detections_writer_;
    std::shared_ptr<autolink::Writer<proto::CenterPointFrame>> frame_writer_;
    std::shared_ptr<autolink::Writer<Image>> preview_writer_;
    std::string frame_id_;
    int frame_count_ = 0;
    std::vector<float> points_;
};

}  // namespace centerpoint
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_CENTER_POINT_DETECTOR_COMPONENT_HPP_
