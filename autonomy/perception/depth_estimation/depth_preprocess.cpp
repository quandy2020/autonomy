/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include "autonomy/perception/depth_estimation/depth_preprocess.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>

namespace autonomy {
namespace perception {
namespace depthestimation {

bool Letterbox(const cv::Mat& src, int dst_width, int dst_height, cv::Mat* dst,
               LetterboxInfo* info) {
    if (src.empty() || dst_width <= 0 || dst_height <= 0) {
        return false;
    }
    const double scale = std::min(
        static_cast<double>(dst_width) / static_cast<double>(src.cols),
        static_cast<double>(dst_height) / static_cast<double>(src.rows));
    const int new_width =
        std::max(1, static_cast<int>(std::lround(src.cols * scale)));
    const int new_height =
        std::max(1, static_cast<int>(std::lround(src.rows * scale)));
    cv::Mat resized;
    cv::resize(src, resized, cv::Size(new_width, new_height), 0.0, 0.0,
               cv::INTER_LINEAR);
    *dst = cv::Mat::zeros(dst_height, dst_width, src.type());
    const int offset_x = (dst_width - new_width) / 2;
    const int offset_y = (dst_height - new_height) / 2;
    resized.copyTo(dst->rowRange(offset_y, offset_y + new_height)
                       .colRange(offset_x, offset_x + new_width));
    if (info != nullptr) {
        *info = LetterboxInfo{src.cols,   src.rows, new_width,
                              new_height, offset_x, offset_y};
    }
    return true;
}

void ToImageTensor(const cv::Mat& bgr, std::vector<float>* tensor) {
    const int height = bgr.rows;
    const int width = bgr.cols;
    tensor->resize(static_cast<std::size_t>(3) * height * width);
    const int plane = height * width;
    for (int y = 0; y < height; ++y) {
        const cv::Vec3b* row = bgr.ptr<cv::Vec3b>(y);
        for (int x = 0; x < width; ++x) {
            const cv::Vec3b& pixel = row[x];
            const std::size_t offset = static_cast<std::size_t>(y) * width + x;
            // OpenCV is BGR, the graph expects RGB.
            (*tensor)[offset] = pixel[2] / 255.0f;
            (*tensor)[plane + offset] = pixel[1] / 255.0f;
            (*tensor)[2 * plane + offset] = pixel[0] / 255.0f;
        }
    }
}

void ToDepthTensor(const cv::Mat& metres, std::vector<float>* tensor) {
    const int height = metres.rows;
    const int width = metres.cols;
    tensor->resize(static_cast<std::size_t>(height) * width);
    for (int y = 0; y < height; ++y) {
        const float* row = metres.ptr<float>(y);
        for (int x = 0; x < width; ++x) {
            const float value = row[x];
            (*tensor)[static_cast<std::size_t>(y) * width + x] =
                std::isfinite(value) && value > 0.0f ? value : 0.0f;
        }
    }
}

}  // namespace depthestimation
}  // namespace perception
}  // namespace autonomy
