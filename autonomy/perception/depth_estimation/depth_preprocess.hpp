/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#ifndef AUTONOMY_PERCEPTION_DEPTH_ESTIMATION_DEPTH_PREPROCESS_HPP_
#define AUTONOMY_PERCEPTION_DEPTH_ESTIMATION_DEPTH_PREPROCESS_HPP_

#include <opencv2/core.hpp>

#include <vector>

namespace autonomy {
namespace perception {
namespace depthestimation {

// Where the resized frame sits inside the network canvas.
struct LetterboxInfo {
    int src_width = 0;
    int src_height = 0;
    int new_width = 0;
    int new_height = 0;
    int offset_x = 0;
    int offset_y = 0;
};

// Resize keeping the aspect ratio and centre the result on a zero canvas.
// Kept identical to scripts/make_fixture.py so fixtures stay comparable.
bool Letterbox(const cv::Mat& src, int dst_width, int dst_height, cv::Mat* dst,
               LetterboxInfo* info);

// BGR8 canvas -> RGB float32 NCHW in [0, 1].
void ToImageTensor(const cv::Mat& bgr, std::vector<float>* tensor);

// CV_32F metres canvas -> NCHW (1, 1, H, W); non-finite and <= 0 become 0.
void ToDepthTensor(const cv::Mat& metres, std::vector<float>* tensor);

}  // namespace depthestimation
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_DEPTH_ESTIMATION_DEPTH_PREPROCESS_HPP_
