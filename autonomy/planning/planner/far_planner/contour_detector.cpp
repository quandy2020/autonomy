/*
 * Copyright 2026 The Openbot Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file contour_detector.cpp
 * @brief FAR image-domain contour extraction on the native route lattice.
 */
#include "autonomy/planning/planner/far_planner/contour_detector.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_set>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/geometry/2d.hpp>
#include <opencv2/imgproc.hpp>

#include "autonomy/planning/planner/far_planner/contour_polygon.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

/**
 * @brief Distance from one point to a polygon boundary, metres.
 */
double PointPolygonDistance(const std::vector<Pose2d>& polygon, const Pose2d& point) {
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < polygon.size(); ++i) {
        const Pose2d& a = polygon[i];
        const Pose2d& b = polygon[(i + 1) % polygon.size()];
        const double dx = b.x - a.x;
        const double dy = b.y - a.y;
        const double length_squared = dx * dx + dy * dy;
        if (length_squared <= 1e-12) continue;
        const double t = std::clamp(
            ((point.x - a.x) * dx + (point.y - a.y) * dy) / length_squared, 0.0, 1.0);
        best = std::min(best, std::hypot(point.x - (a.x + dx * t),
                                         point.y - (a.y + dy * t)));
    }
    return best;
}

/**
 * @brief True when the middle of three points is an almost straight wall.
 */
bool Collinear(const cv::Point2f& a, const cv::Point2f& b, const cv::Point2f& c) {
    const cv::Point2f first = b - a;
    const cv::Point2f second = c - b;
    const double cross = static_cast<double>(first.x) * second.y -
                         static_cast<double>(first.y) * second.x;
    return std::abs(cross) < 1e-3;
}

}  // namespace

ContourDetector::ContourDetector(ContourDetectorOptions options)
    : options_(options) {
    if (!std::isfinite(options_.sensor_range) || options_.sensor_range <= 0.0 ||
        !std::isfinite(options_.voxel_size) || options_.voxel_size <= 0.0 ||
        !std::isfinite(options_.resize_ratio) || options_.resize_ratio <= 0.0 ||
        options_.blur_size <= 0) {
        throw std::invalid_argument("invalid FAR contour detector options");
    }
}

std::vector<ContourPolygon> ContourDetector::Detect(
    const perception::MapReadView& view, const Pose2d& robot,
    const std::vector<Pose2d>& extra_occupied) const {
    std::vector<ContourPolygon> polygons;
    if (!view.grid) return polygons;
    const auto& map = *view.grid;
    int matrix_size = static_cast<int>(
        std::ceil(options_.sensor_range * 2.0 / options_.voxel_size));
    if (matrix_size < 16) matrix_size = 16;
    if (matrix_size % 2 == 0) ++matrix_size;
    const int center = matrix_size / 2;
    const double voxel_inverse = 1.0 / options_.voxel_size;
    cv::Mat image = cv::Mat::zeros(matrix_size, matrix_size, CV_32FC1);
    const auto robot_cell = map.WorldToCell(robot);
    const int span =
        static_cast<int>(std::ceil(options_.sensor_range / map.resolution())) + 2;
    int x0 = 0;
    int y0 = 0;
    int x1 = map.width() - 1;
    int y1 = map.height() - 1;
    if (robot_cell) {
        x0 = std::max(0, robot_cell->x - span);
        y0 = std::max(0, robot_cell->y - span);
        x1 = std::min(map.width() - 1, robot_cell->x + span);
        y1 = std::min(map.height() - 1, robot_cell->y + span);
    }

    /*
     * Rasterize occupied cells inside the sensor window with FAR's 3x3 inflation.
     */
    for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
            if (map.At(x, y).state != autonomy::navigation::CellState::kOccupied) continue;
            const Pose2d center_world = map.CellCenter(x, y);
            const int row = center - static_cast<int>(
                std::llround((center_world.y - robot.y) * voxel_inverse));
            const int col = center + static_cast<int>(
                std::llround((center_world.x - robot.x) * voxel_inverse));
            for (int dr = -1; dr <= 1; ++dr) {
                for (int dc = -1; dc <= 1; ++dc) {
                    const int rr = row + dr;
                    const int cc = col + dc;
                    if (rr < 0 || cc < 0 || rr >= matrix_size || cc >= matrix_size) continue;
                    image.at<float>(rr, cc) += 1.0F;
                }
            }
        }
    }
    auto stamp_world = [&](const Pose2d& center_world) {
        const int row = center - static_cast<int>(
            std::llround((center_world.y - robot.y) * voxel_inverse));
        const int col = center + static_cast<int>(
            std::llround((center_world.x - robot.x) * voxel_inverse));
        for (int dr = -1; dr <= 1; ++dr) {
            for (int dc = -1; dc <= 1; ++dc) {
                const int rr = row + dr;
                const int cc = col + dc;
                if (rr < 0 || cc < 0 || rr >= matrix_size || cc >= matrix_size) continue;
                image.at<float>(rr, cc) += 1.0F;
            }
        }
    };
    for (const auto& point : extra_occupied) stamp_world(point);

    /*
     * FAR's finite sensor window: occupancy that reaches the image edge is a
     * closed wall. A 1-pixel occupied border yields the enclosing free-space
     * contour (the ~104-pt global_contour in the reference run).
     */
    for (int i = 0; i < matrix_size; ++i) {
        image.at<float>(0, i) += 1.0F;
        image.at<float>(matrix_size - 1, i) += 1.0F;
        image.at<float>(i, 0) += 1.0F;
        image.at<float>(i, matrix_size - 1) += 1.0F;
    }
    if (!options_.static_environment) {
        cv::threshold(image, image, options_.threshold_value, 1.0, cv::THRESH_BINARY);
    }
    cv::Mat resized;
    image.convertTo(resized, CV_8UC1, 255.0);
    cv::resize(resized, resized, cv::Size(), options_.resize_ratio,
               options_.resize_ratio, cv::INTER_LINEAR);
    cv::boxFilter(resized, resized, -1, cv::Size(options_.blur_size, options_.blur_size),
                  cv::Point(-1, -1), false);
    std::vector<std::vector<cv::Point>> raw;
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(resized, raw, hierarchy, cv::RETR_TREE, cv::CHAIN_APPROX_TC89_L1);
    if (raw.empty()) return polygons;
    const double distance_limit = options_.resize_ratio * 1.5;
    std::vector<std::vector<cv::Point2f>> refined(raw.size());
    for (std::size_t i = 0; i < raw.size(); ++i) {
        if (raw[i].size() < 3) continue;
        std::vector<cv::Point2f> converted(raw[i].size());
        for (std::size_t j = 0; j < raw[i].size(); ++j) {
            converted[j] = cv::Point2f(static_cast<float>(raw[i][j].x),
                                       static_cast<float>(raw[i][j].y));
        }
        cv::approxPolyDP(converted, refined[i], distance_limit, true);
    }

    /*
     * TopoFilterContours: a contour that does not contain the robot and its
     * children are removed.
     */
    const cv::Point2f robot_pixel(static_cast<float>(matrix_size * options_.resize_ratio / 2.0),
                                  static_cast<float>(matrix_size * options_.resize_ratio / 2.0));
    std::unordered_set<int> removed;
    auto remove_subtree = [&](int index) {
        std::vector<int> stack{index};
        while (!stack.empty()) {
            const int current = stack.back();
            stack.pop_back();
            if (!removed.insert(current).second) continue;
            int child = hierarchy[static_cast<std::size_t>(current)][2];
            while (child != -1) {
                stack.push_back(child);
                child = hierarchy[static_cast<std::size_t>(child)][0];
            }
        }
    };
    for (std::size_t i = 0; i < refined.size(); ++i) {
        if (refined[i].size() < 3 || removed.count(static_cast<int>(i))) continue;
        if (cv::pointPolygonTest(refined[i], robot_pixel, false) < 0.0) {
            remove_subtree(static_cast<int>(i));
        }
    }
    std::uint64_t next_id = 1;
    for (std::size_t i = 0; i < refined.size(); ++i) {
        if (removed.count(static_cast<int>(i)) || refined[i].size() < 3) continue;

        /*
         * AdjacentDistanceFilter: drop near-duplicate and wall-collinear points.
         */
        std::vector<cv::Point2f> filtered;
        for (const auto& point : refined[i]) {
            if (!filtered.empty() &&
                std::hypot(point.x - filtered.back().x, point.y - filtered.back().y) <=
                    distance_limit) {
                continue;
            }
            if (filtered.size() >= 2 && Collinear(filtered[filtered.size() - 2],
                                                  filtered.back(), point)) {
                filtered.back() = point;
                continue;
            }
            filtered.push_back(point);
        }
        if (filtered.size() > 1 &&
            std::hypot(filtered.front().x - filtered.back().x,
                       filtered.front().y - filtered.back().y) <= distance_limit) {
            filtered.pop_back();
        }
        if (filtered.size() < 3) continue;
        ContourPolygon polygon;
        polygon.id = next_id++;
        polygon.vertices.reserve(filtered.size());
        const double scale = options_.voxel_size / options_.resize_ratio;
        const double half = matrix_size * options_.resize_ratio / 2.0;
        for (const auto& point : filtered) {
            polygon.vertices.push_back(
                {robot.x + (point.x - half) * scale, robot.y - (point.y - half) * scale,
                 0.0});
        }
        polygon.bounds = perception::Bounds2d{
            polygon.vertices.front().x, polygon.vertices.front().y,
            polygon.vertices.front().x, polygon.vertices.front().y};
        for (const auto& vertex : polygon.vertices) {
            polygon.bounds.min_x = std::min(polygon.bounds.min_x, vertex.x);
            polygon.bounds.min_y = std::min(polygon.bounds.min_y, vertex.y);
            polygon.bounds.max_x = std::max(polygon.bounds.max_x, vertex.x);
            polygon.bounds.max_y = std::max(polygon.bounds.max_y, vertex.y);
        }
        polygon.perimeter = 0.0;
        for (std::size_t v = 0; v < polygon.vertices.size(); ++v) {
            const Pose2d& a = polygon.vertices[v];
            const Pose2d& b = polygon.vertices[(v + 1) % polygon.vertices.size()];
            polygon.perimeter += std::hypot(b.x - a.x, b.y - a.y);
        }
        polygon.pillar = false;
        polygon.robot_inside = PointInPolygon(polygon.vertices, robot);
        polygon.hole = polygon.robot_inside;
        polygons.push_back(std::move(polygon));
    }
    return polygons;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
