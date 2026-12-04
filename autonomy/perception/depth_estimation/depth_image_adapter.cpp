/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include "autonomy/perception/depth_estimation/depth_image_adapter.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cstdint>
#include <cstring>

namespace autonomy {
namespace perception {
namespace depthestimation {
namespace {

using Image = automsgs::msgs::sensor_msgs::Image;

bool CheckGeometry(const Image& message, int channels, int element_size,
                   const char* what, std::string* error) {
    if (message.width() == 0 || message.height() == 0) {
        *error = std::string(what) + ": empty image";
        return false;
    }
    const std::size_t row_bytes =
        static_cast<std::size_t>(message.width()) * channels * element_size;
    if (message.step() < row_bytes) {
        *error = std::string(what) + ": step smaller than the row size";
        return false;
    }
    const std::size_t required =
        static_cast<std::size_t>(message.step()) * message.height();
    if (message.data().size() < required) {
        *error = std::string(what) + ": truncated image buffer";
        return false;
    }
    return true;
}

}  // namespace

bool DecodeColorImage(const Image& message, cv::Mat* bgr, std::string* error) {
    const std::string& encoding = message.encoding();
    int channels = 0;
    if (encoding == "bgr8" || encoding == "rgb8") {
        channels = 3;
    } else if (encoding == "bgra8" || encoding == "rgba8") {
        channels = 4;
    } else if (encoding == "mono8") {
        channels = 1;
    } else {
        *error = "unsupported colour encoding: " + encoding;
        return false;
    }
    if (!CheckGeometry(message, channels, 1, "colour", error)) {
        return false;
    }
    const int height = static_cast<int>(message.height());
    const int width = static_cast<int>(message.width());
    cv::Mat view(height, width, CV_MAKETYPE(CV_8U, channels),
                 const_cast<char*>(message.data().data()), message.step());
    if (encoding == "bgr8") {
        *bgr = view.clone();
    } else if (encoding == "rgb8") {
        cv::cvtColor(view, *bgr, cv::COLOR_RGB2BGR);
    } else if (encoding == "bgra8") {
        cv::cvtColor(view, *bgr, cv::COLOR_BGRA2BGR);
    } else if (encoding == "rgba8") {
        cv::cvtColor(view, *bgr, cv::COLOR_RGBA2BGR);
    } else {
        cv::cvtColor(view, *bgr, cv::COLOR_GRAY2BGR);
    }
    return true;
}

bool DecodeDepthImage(const Image& message, float scale, cv::Mat* metres,
                      std::string* error) {
    const std::string& encoding = message.encoding();
    if (encoding == "32FC1") {
        if (!CheckGeometry(message, 1, 4, "depth", error)) {
            return false;
        }
        cv::Mat view(static_cast<int>(message.height()),
                     static_cast<int>(message.width()), CV_32F,
                     const_cast<char*>(message.data().data()), message.step());
        *metres = view.clone();
    } else if (encoding == "16UC1") {
        if (!CheckGeometry(message, 1, 2, "depth", error)) {
            return false;
        }
        cv::Mat view(static_cast<int>(message.height()),
                     static_cast<int>(message.width()), CV_16U,
                     const_cast<char*>(message.data().data()), message.step());
        view.convertTo(*metres, CV_32F, 1.0 / scale);
    } else {
        *error = "unsupported depth encoding: " + encoding;
        return false;
    }
    return true;
}

void EncodeDepthImage(const cv::Mat& metres, Image* message) {
    cv::Mat contiguous = metres.isContinuous() ? metres : metres.clone();
    message->set_height(static_cast<uint32_t>(contiguous.rows));
    message->set_width(static_cast<uint32_t>(contiguous.cols));
    message->set_encoding("32FC1");
    message->set_is_bigendian(false);
    message->set_step(static_cast<uint32_t>(contiguous.cols * sizeof(float)));
    message->set_data(
        contiguous.data,
        static_cast<std::size_t>(contiguous.total()) * sizeof(float));
}

void EncodeMaskImage(const cv::Mat& mask, Image* message) {
    cv::Mat contiguous = mask.isContinuous() ? mask : mask.clone();
    message->set_height(static_cast<uint32_t>(contiguous.rows));
    message->set_width(static_cast<uint32_t>(contiguous.cols));
    message->set_encoding("mono8");
    message->set_is_bigendian(false);
    message->set_step(static_cast<uint32_t>(contiguous.cols));
    message->set_data(contiguous.data,
                      static_cast<std::size_t>(contiguous.total()));
}

}  // namespace depthestimation
}  // namespace perception
}  // namespace autonomy
