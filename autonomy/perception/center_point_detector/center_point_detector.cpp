/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include "autonomy/perception/center_point_detector/center_point_detector.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <vector>

namespace autonomy {
namespace perception {
namespace centerpoint {
namespace {

const cv::Scalar kClassColors[5] = {
    cv::Scalar(80, 220, 80),   // CAR
    cv::Scalar(60, 160, 255),  // TRUCK
    cv::Scalar(255, 160, 60),  // BUS
    cv::Scalar(200, 80, 220),  // BICYCLE
    cv::Scalar(60, 60, 255),   // PEDESTRIAN
};

}  // namespace

bool CenterPointDetector::Init(const CenterPointConfig& config,
                               std::string* error) {
    config_ = config;
    config_.Derive();
    if (!config_.Normalize("center_point_detector", error)) {
        return false;
    }
    voxelizer_ = std::make_unique<CenterPointVoxelizer>(config_);
    postprocess_ = std::make_unique<CenterPointPostprocess>(config_);
    return network_.Load(config_, error);
}

bool CenterPointDetector::Detect(const float* points, int num_points,
                                 int point_stride,
                                 std::vector<CenterPointBox>* boxes,
                                 std::string* error) {
    if (!voxelizer_ || !postprocess_) {
        *error = "detector is not initialised";
        return false;
    }
    stats_ = CenterPointStats();
    stats_.num_points = num_points;
    const auto start = std::chrono::steady_clock::now();
    if (!voxelizer_->Run(points, num_points, point_stride, &voxels_, error)) {
        return false;
    }
    stats_.preprocess_ms = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - start)
                               .count();
    stats_.num_voxels = voxels_.num_voxels;
    if (voxels_.num_voxels == 0) {
        boxes->clear();
        stats_.num_raw_boxes = 0;
        stats_.num_boxes = 0;
        return true;
    }
    if (!network_.Run(voxels_, &outputs_, &stats_, error)) {
        return false;
    }
    const auto post_start = std::chrono::steady_clock::now();
    int raw = 0;
    if (!postprocess_->Run(outputs_, boxes, &raw, error)) {
        return false;
    }
    stats_.postprocess_ms = std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() - post_start)
                                .count();
    stats_.num_raw_boxes = raw;
    stats_.num_boxes = static_cast<int>(boxes->size());
    return true;
}

void CenterPointDetector::RenderPreview(
    const float* points, int num_points, int point_stride,
    const std::vector<CenterPointBox>& boxes, cv::Mat* image) const {
    if (image == nullptr) {
        return;
    }
    const int size = 800;
    *image = cv::Mat::zeros(size, size, CV_8UC3);
    const float meters = config_.range_max_x - config_.range_min_x;
    const float scale = static_cast<float>(size) / meters;
    const auto to_pixel = [&](float x, float y) {
        return cv::Point(
            static_cast<int>((x - config_.range_min_x) * scale),
            static_cast<int>(size - (y - config_.range_min_y) * scale));
    };
    for (int gx = -60; gx <= 60; gx += 20) {
        cv::line(*image, to_pixel(static_cast<float>(gx), -76.0f),
                 to_pixel(static_cast<float>(gx), 76.0f),
                 cv::Scalar(35, 35, 35), 1);
        cv::line(*image, to_pixel(-76.0f, static_cast<float>(gx)),
                 to_pixel(76.0f, static_cast<float>(gx)),
                 cv::Scalar(35, 35, 35), 1);
    }
    cv::line(*image, to_pixel(0.0f, -76.0f), to_pixel(0.0f, 76.0f),
             cv::Scalar(70, 70, 70), 1);
    cv::line(*image, to_pixel(-76.0f, 0.0f), to_pixel(76.0f, 0.0f),
             cv::Scalar(70, 70, 70), 1);

    for (int i = 0; i < num_points; ++i) {
        const float* p = points + static_cast<std::size_t>(i) * point_stride;
        if (p[0] < config_.range_min_x || p[0] >= config_.range_max_x ||
            p[1] < config_.range_min_y || p[1] >= config_.range_max_y) {
            continue;
        }
        if (p[2] < -2.0f || p[2] > 3.0f) {
            continue;
        }
        const cv::Point uv = to_pixel(p[0], p[1]);
        if (uv.x < 0 || uv.x >= size || uv.y < 0 || uv.y >= size) {
            continue;
        }
        const int shade = std::min(200, 90 + static_cast<int>(p[2] * 25.0f));
        image->at<cv::Vec3b>(uv.y, uv.x) = cv::Vec3b(shade, shade, shade);
    }

    std::vector<cv::Rect> label_rects;
    for (const auto& box : boxes) {
        const float c = std::cos(box.yaw);
        const float s = std::sin(box.yaw);
        const float hl = box.length * 0.5f;
        const float hw = box.width * 0.5f;
        const float corners[4][2] = {
            {hl, hw}, {hl, -hw}, {-hl, -hw}, {-hl, hw}};
        cv::Point pts[4];
        for (int k = 0; k < 4; ++k) {
            const float dx = corners[k][0] * c - corners[k][1] * s;
            const float dy = corners[k][0] * s + corners[k][1] * c;
            pts[k] = to_pixel(box.x + dx, box.y + dy);
        }
        const cv::Scalar color = kClassColors[std::clamp(box.label, 0, 4)];
        cv::polylines(*image, std::vector<cv::Point>(pts, pts + 4), true, color,
                      2);
        const cv::Point head =
            to_pixel(box.x + hl * c * 1.1f, box.y + hl * s * 1.1f);
        cv::line(*image, to_pixel(box.x, box.y), head, color, 2);
        const std::string text =
            config_.ClassName(box.label) + " " +
            std::to_string(static_cast<int>(box.score * 100)) + "%";
        constexpr double kFontScale = 0.42;
        constexpr int kThickness = 1;
        int baseline = 0;
        const cv::Size extent = cv::getTextSize(
            text, cv::FONT_HERSHEY_SIMPLEX, kFontScale, kThickness, &baseline);
        cv::Rect label(pts[0].x, pts[0].y - 6 - extent.height, extent.width + 4,
                       extent.height + baseline + 4);
        for (int attempt = 0; attempt < 8; ++attempt) {
            const bool clash =
                std::any_of(label_rects.begin(), label_rects.end(),
                            [&label](const cv::Rect& used) {
                                return (label & used).area() > 0;
                            });
            if (!clash) {
                break;
            }
            label.y += label.height;
        }
        label.x = std::clamp(label.x, 0, std::max(0, size - label.width));
        label.y = std::clamp(label.y, 28, std::max(28, size - label.height));
        label_rects.push_back(label);
        cv::rectangle(*image, label, cv::Scalar(0, 0, 0), cv::FILLED);
        cv::putText(*image, text,
                    cv::Point(label.x + 2, label.y + 2 + extent.height),
                    cv::FONT_HERSHEY_SIMPLEX, kFontScale, color, kThickness,
                    cv::LINE_AA);
    }
    cv::drawMarker(*image, to_pixel(0.0f, 0.0f), cv::Scalar(0, 255, 255),
                   cv::MARKER_TRIANGLE_UP, 14, 2);

    char line[256];
    std::snprintf(line, sizeof(line),
                  "CenterPoint  voxels=%d  boxes=%d  pre=%.1f enc=%.1f "
                  "head=%.1f post=%.1f ms",
                  stats_.num_voxels, stats_.num_boxes, stats_.preprocess_ms,
                  stats_.encoder_ms, stats_.head_ms, stats_.postprocess_ms);
    cv::rectangle(*image, cv::Rect(0, 0, size, 26), cv::Scalar(0, 0, 0), -1);
    cv::putText(*image, line, cv::Point(8, 19), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                cv::Scalar(220, 220, 220), 1);
}

}  // namespace centerpoint
}  // namespace perception
}  // namespace autonomy
