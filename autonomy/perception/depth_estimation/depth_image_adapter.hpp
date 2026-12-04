/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#ifndef AUTONOMY_PERCEPTION_DEPTH_ESTIMATION_DEPTH_IMAGE_ADAPTER_HPP_
#define AUTONOMY_PERCEPTION_DEPTH_ESTIMATION_DEPTH_IMAGE_ADAPTER_HPP_

#include <automsgs/msgs/sensor_msgs/image.pb.h>
#include <opencv2/core.hpp>

#include <string>

namespace autonomy {
namespace perception {
namespace depthestimation {

// sensor_msgs/Image (bgr8, rgb8, bgra8, rgba8, mono8) -> BGR8 cv::Mat.
bool DecodeColorImage(const automsgs::msgs::sensor_msgs::Image& message,
                      cv::Mat* bgr, std::string* error);

// sensor_msgs/Image (32FC1 metres, 16UC1 scaled by `scale`) -> CV_32F metres.
bool DecodeDepthImage(const automsgs::msgs::sensor_msgs::Image& message,
                      float scale, cv::Mat* metres, std::string* error);

// Fills a 32FC1 Image message from a CV_32F depth map.
void EncodeDepthImage(const cv::Mat& metres,
                      automsgs::msgs::sensor_msgs::Image* message);

// Fills a mono8 Image message from a CV_8U mask.
void EncodeMaskImage(const cv::Mat& mask,
                     automsgs::msgs::sensor_msgs::Image* message);

}  // namespace depthestimation
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_DEPTH_ESTIMATION_DEPTH_IMAGE_ADAPTER_HPP_
