/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#ifndef AUTONOMY_PERCEPTION_MINICPM_TRACKER_HTTP_HPP_
#define AUTONOMY_PERCEPTION_MINICPM_TRACKER_HTTP_HPP_

#include <opencv2/core.hpp>

#include <array>
#include <string>
#include <vector>

namespace autonomy {
namespace perception {
namespace minicpm {

struct MiniCpmResult {
    bool ok = false;
    std::string error;
    std::vector<std::array<float, 3>> waypoints;
    float vx = 0.0f;
    float vy = 0.0f;
    float wz = 0.0f;
    float e2e_ms = 0.0f;
    float vision_ms = 0.0f;
    float policy_ms = 0.0f;
    bool native = false;
};

class MiniCpmHttpClient {
public:
    MiniCpmHttpClient(std::string url, std::string instruction,
                      int upload_width, int timeout_ms);

    bool Predict(const cv::Mat& bgr, MiniCpmResult* result) const;

    // Exposed for unit tests; parses the official /eval_dual JSON response.
    static bool ParseResponse(const std::string& json, MiniCpmResult* result);

private:
    std::string url_;
    std::string instruction_;
    int upload_width_ = 384;
    int timeout_ms_ = 5000;
};

}  // namespace minicpm
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_MINICPM_TRACKER_HTTP_HPP_
