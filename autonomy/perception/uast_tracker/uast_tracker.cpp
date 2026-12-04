/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "autonomy/perception/uast_tracker/uast_tracker.hpp"

#include <opencv2/imgproc.hpp>
#include <opencv2/photo.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace autonomy {
namespace perception {
namespace uast {
namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr int kDepthWidth = 160;
constexpr int kDepthHeight = 96;
constexpr int kMaskWidth = 40;
constexpr int kMaskHeight = 24;
constexpr int kCells = 15;

float Clamp(float value, float low, float high) {
    return std::max(low, std::min(value, high));
}

}  // namespace

bool UastTracker::Init(const TrackerConfig& config, std::string* error) {
    config_ = config;
    if (config_.camera.width != kDepthWidth ||
        config_.camera.height != kDepthHeight) {
        if (error != nullptr) {
            *error = "UAST camera image must be 160x96";
        }
        return false;
    }
    if (config_.camera.mask_width != kMaskWidth ||
        config_.camera.mask_height != kMaskHeight) {
        if (error != nullptr) {
            *error = "UAST mask must be 40x24";
        }
        return false;
    }
    lattice_ = Lattice(config_.lattice);
    const float ratio = config_.velocity / std::max(1e-3f, config_.vel_align);
    vel_max_ = ratio * config_.vel_align;
    acc_max_ = ratio * ratio * config_.acc_align;
    segment_time_ = 2.0f * config_.lattice.radio_range /
                    std::max(1e-3f, vel_max_);
    goal_length_ = 2.0f * config_.lattice.radio_range;
    rotation_bc_ =
        Eigen::AngleAxisf(config_.camera.pitch_deg / 180.0f * kPi,
                          Eigen::Vector3f::UnitY())
            .toRotationMatrix();

    goal_ = config_.initial_goal;
    target_world_ = config_.initial_goal;
    search_radius_current_ = config_.search_radius;
    BuildSphere();

    const int map_cells = config_.map_size * config_.map_size;
    voxel_map_.assign(static_cast<size_t>(map_cells), 0);
    map_origin_ = Eigen::Vector2f(
        -0.5f * config_.map_size * config_.map_resolution,
        -0.5f * config_.map_size * config_.map_resolution);

    depth_raw_.assign(static_cast<size_t>(kDepthWidth * kDepthHeight), 0.0f);
    mask_full_.assign(depth_raw_.size(), 0.0f);
    depth_input_.assign(depth_raw_.size(), 0.0f);
    mask_input_.assign(static_cast<size_t>(kMaskWidth * kMaskHeight), 0.0f);
    obs_input_.assign(static_cast<size_t>(9 * kCells), 0.0f);
    preview_ = cv::Mat::zeros(720, 1280, CV_8UC3);
    occupancy_image_ = cv::Mat::zeros(360, 640, CV_8UC3);

    if (!network_.Load(config_.model_path, config_.backend, error)) {
        return false;
    }
    initialised_ = true;
    return true;
}

void UastTracker::BuildSphere() {
    constexpr int kPoints = 900;
    sphere_points_.clear();
    sphere_points_.reserve(kPoints + 1);
    const float golden = kPi * (3.0f - std::sqrt(5.0f));
    for (int i = 0; i < kPoints; ++i) {
        const float y = 1.0f - 2.0f * (static_cast<float>(i) + 0.5f) / kPoints;
        const float radius = std::sqrt(std::max(0.0f, 1.0f - y * y));
        const float theta = golden * static_cast<float>(i);
        sphere_points_.emplace_back(radius * std::cos(theta), y,
                                    radius * std::sin(theta));
    }
    // A dense centre point keeps the mask non-empty when the target is far.
    sphere_points_.emplace_back(Eigen::Vector3f::Zero());
}

void UastTracker::SetGoal(const Eigen::Vector3f& goal) {
    std::lock_guard<std::mutex> lock(mutex_);
    target_world_ = goal;
    goal_ = goal;
    target_filter_.Reset(goal);
    filter_initialized_ = true;
    last_filter_time_ = last_update_time_;
    if ((odom_.position - goal).norm() > config_.goal_tolerance) {
        arrived_ = false;
        stats_.arrived = false;
    }
}

void UastTracker::SetExternalDetection(const cv::Rect& bbox, float score) {
    std::lock_guard<std::mutex> lock(mutex_);
    external_bbox_ = bbox;
    external_score_ = score;
    external_time_ = last_update_time_;
}

void UastTracker::SampleBestTrajectory(
    float step_sec, std::vector<Eigen::Vector3f>* points) const {
    if (points == nullptr) {
        return;
    }
    points->clear();
    if (!have_trajectory_ || step_sec <= 0.0f) {
        return;
    }
    for (float t = 0.0f; t <= segment_time_ + 1e-4f; t += step_sec) {
        points->emplace_back(poly_x_.Position(t), poly_y_.Position(t),
                             poly_z_.Position(t));
    }
}

void UastTracker::PrepareMaskAndDepth(const OdometryState& odom,
                                      double now_sec) {
    const int width = config_.camera.width;
    const int height = config_.camera.height;
    const float max_depth = config_.max_depth;
    const float min_ratio = config_.min_depth / std::max(1e-3f, max_depth);
    const Eigen::Matrix3f rotation_wb = odom.orientation.toRotationMatrix();
    const Eigen::Matrix3f rotation_wc = rotation_wb * rotation_bc_;
    const Eigen::Matrix3f rotation_cw = rotation_wc.transpose();

    // Project a 0.3 m target sphere into depth and mask. This mirrors the
    // depth/mask synthesis in test_uast_track.py: the target point cloud is
    // z-buffered against the observed depth and only visible pixels get mask=1.
    mask_full_.assign(static_cast<size_t>(width * height), 0.0f);
    std::vector<float>& mask_full = mask_full_;
    bool mask_from_detection = false;
    if (external_bbox_.area() > 0 && external_time_ >= 0.0 &&
        now_sec - external_time_ < 0.5) {
        const cv::Rect roi = external_bbox_ &
                             cv::Rect(0, 0, width, height);
        std::vector<float> roi_depths;
        roi_depths.reserve(static_cast<size_t>(roi.area()));
        for (int r = roi.y; r < roi.y + roi.height; ++r) {
            for (int c = roi.x; c < roi.x + roi.width; ++c) {
                const float depth = depth_raw_[static_cast<size_t>(r * width + c)];
                if (depth > 0.0f) {
                    roi_depths.push_back(depth);
                }
            }
        }
        if (!roi_depths.empty()) {
            const size_t near_index = roi_depths.size() / 4;
            std::nth_element(roi_depths.begin(), roi_depths.begin() + near_index,
                             roi_depths.end());
            const float near_depth = roi_depths[near_index];
            for (int r = roi.y; r < roi.y + roi.height; ++r) {
                for (int c = roi.x; c < roi.x + roi.width; ++c) {
                    const size_t index = static_cast<size_t>(r * width + c);
                    const float depth = depth_raw_[index];
                    if (depth > 0.0f && depth <= near_depth + 0.8f) {
                        mask_full[index] = 1.0f;
                    }
                }
            }
            mask_from_detection = true;
        }
    }
    if (!mask_from_detection) {
        const Eigen::Vector3f target = target_world_;
        for (const auto& unit : sphere_points_) {
            const Eigen::Vector3f point_world =
                target + config_.target_radius * unit;
            const Eigen::Vector3f point_camera =
                rotation_cw * (point_world - odom.position);
            if (point_camera.x() <= 0.05f) {
                continue;
            }
            float u = point_camera.y() * config_.camera.fx / point_camera.x() +
                      config_.camera.cx;
            float v = point_camera.z() * config_.camera.fy / point_camera.x() +
                      config_.camera.cy;
            u = static_cast<float>(width - 1) - u;
            v = static_cast<float>(height - 1) - v;
            if (u < 0.0f || u >= static_cast<float>(width) || v < 0.0f ||
                v >= static_cast<float>(height)) {
                continue;
            }
            const int ui = static_cast<int>(u);
            const int vi = static_cast<int>(v);
            const size_t index = static_cast<size_t>(vi * width + ui);
            if (depth_raw_[index] <= 0.0f ||
                depth_raw_[index] > point_camera.x()) {
                depth_raw_[index] = point_camera.x();
                mask_full[index] = 1.0f;
            }
        }
    }

    visible_pixels_ = 0;
    int min_u = width - 1;
    int max_u = 0;
    int min_v = height - 1;
    int max_v = 0;
    double sum_u = 0.0;
    double sum_v = 0.0;
    std::vector<float> depths;
    depths.reserve(static_cast<size_t>(width * height / 8));
    for (int r = 0; r < height; ++r) {
        for (int c = 0; c < width; ++c) {
            const size_t index = static_cast<size_t>(r * width + c);
            if (mask_full[index] <= 0.0f || depth_raw_[index] <= 0.0f) {
                continue;
            }
            min_u = std::min(min_u, c);
            max_u = std::max(max_u, c);
            min_v = std::min(min_v, r);
            max_v = std::max(max_v, r);
            sum_u += c;
            sum_v += r;
            depths.push_back(depth_raw_[index]);
            ++visible_pixels_;
        }
    }

    if (visible_pixels_ > 8) {
        stats_.target_predicted = false;
        // Paper Eq.(2)-(3): median depth in the central quarter of the
        // bounding box, then back-project the box centre.
        const float center_u =
            static_cast<float>(sum_u / std::max(1, visible_pixels_));
        const float center_v =
            static_cast<float>(sum_v / std::max(1, visible_pixels_));
        const float half_w = 0.25f * (max_u - min_u + 1);
        const float half_h = 0.25f * (max_v - min_v + 1);
        std::vector<float> central;
        central.reserve(depths.size());
        for (int r = min_v; r <= max_v; ++r) {
            for (int c = min_u; c <= max_u; ++c) {
                if (std::abs(c - center_u) > half_w ||
                    std::abs(r - center_v) > half_h) {
                    continue;
                }
                const size_t index = static_cast<size_t>(r * width + c);
                if (mask_full[index] > 0.0f && depth_raw_[index] > 0.0f) {
                    central.push_back(depth_raw_[index]);
                }
            }
        }
        if (central.empty()) {
            central = depths;
        }
        const size_t middle = central.size() / 2;
        std::nth_element(central.begin(), central.begin() + middle,
                         central.end());
        // The projected target is a sphere: its visible surface is one radius
        // in front of the centre, so compensate before back-projection.
        const float median =
            central[middle] + (mask_from_detection ? 0.0f : config_.target_radius);
        const float uc = static_cast<float>(width - 1) - center_u;
        const float vc = static_cast<float>(height - 1) - center_v;
        const Eigen::Vector3f point_camera(
            median, (uc - config_.camera.cx) * median / config_.camera.fx,
            (vc - config_.camera.cy) * median / config_.camera.fy);
        const Eigen::Vector3f measurement =
            rotation_wc * point_camera + odom.position;

        const float dt = last_filter_time_ > 0.0
                             ? static_cast<float>(now_sec - last_filter_time_)
                             : 0.1f;
        const bool reliable =
            min_u > 1 && max_u < width - 2 && min_v > 1 &&
            max_v < height - 2;
        const bool reacquired = search_mode_;
        if (reacquired || !filter_initialized_) {
            // After a long loss the stale filter has no useful prediction;
            // seed it with the first reliable detection.
            target_filter_.Reset(measurement);
            filter_initialized_ = true;
        } else if (!reliable) {
            // A clipped box means the target fills the frame; the bbox centre
            // no longer represents the target and the depth median is biased.
            stats_.target_predicted = true;
        } else {
            target_filter_.Predict(dt);
            const bool accepted = target_filter_.Update(measurement, 9.0f);
            stats_.target_predicted = !accepted;
        }
        target_world_ = target_filter_.position();
        goal_ = target_world_;
        target_bbox_ = cv::Rect(min_u, min_v, max_u - min_u + 1,
                                max_v - min_v + 1);
        target_depth_median_ = median;
        last_filter_time_ = now_sec;
        last_seen_time_ = now_sec;
        if ((odom.position - goal_).norm() > config_.goal_tolerance) {
            arrived_ = false;
            stats_.arrived = false;
        }
        if (search_mode_) {
            search_mode_ = false;
        }
    } else if (config_.enable_search && !search_mode_ &&
               filter_initialized_ &&
               now_sec - last_seen_time_ <= config_.lost_timeout) {
        // Short occlusion: propagate the constant-velocity guidance point.
        const float dt = last_filter_time_ > 0.0
                             ? static_cast<float>(now_sec - last_filter_time_)
                             : 0.1f;
        target_filter_.Predict(dt);
        target_world_ = target_filter_.position();
        goal_ = target_world_;
        last_filter_time_ = now_sec;
        stats_.target_predicted = true;
    } else if (config_.enable_search && !search_mode_ &&
               now_sec - last_seen_time_ > config_.lost_timeout) {
        search_mode_ = true;
        std::fill(voxel_map_.begin(), voxel_map_.end(), 0);
        search_radius_current_ = config_.search_radius;
        search_direction_deg_ = 0.0f;
        if (!filter_initialized_) {
            // Never-seen target: start the search around the current pose
            // instead of flying to the stale initial goal.
            goal_ = odom.position;
        }
        target_bbox_ = cv::Rect();
        stats_.target_predicted = false;
    }
    stats_.target_visible = visible_pixels_ > 8;
    stats_.visible_pixels = visible_pixels_;
    stats_.search_mode = search_mode_;

    cv::Mat mask_small;
    cv::Mat mask_view(height, width, CV_32F, mask_full.data());
    mask_view.copyTo(mask_small);
    cv::Mat resized;
    cv::resize(mask_small, resized,
               cv::Size(config_.camera.mask_width, config_.camera.mask_height),
               0.0, 0.0, cv::INTER_NEAREST);
    for (int r = 0; r < config_.camera.mask_height; ++r) {
        for (int c = 0; c < config_.camera.mask_width; ++c) {
            mask_input_[static_cast<size_t>(r * config_.camera.mask_width + c)] =
                resized.at<float>(r, c) > 0.5f ? 1.0f : 0.0f;
        }
    }

    // Normalise and inpaint invalid depth exactly like the Python driver.
    cv::Mat depth8(height, width, CV_8U);
    cv::Mat invalid(height, width, CV_8U);
    for (int r = 0; r < height; ++r) {
        for (int c = 0; c < width; ++c) {
            const size_t index = static_cast<size_t>(r * width + c);
            const float meters = depth_raw_[index];
            const bool bad = !std::isfinite(meters) || meters <= 0.0f;
            const float normalised =
                bad ? 0.0f : Clamp(meters / max_depth, 0.0f, 1.0f);
            depth8.at<uint8_t>(r, c) =
                static_cast<uint8_t>(Clamp(normalised * 255.0f, 0.0f, 255.0f));
            invalid.at<uint8_t>(r, c) =
                (bad || normalised < min_ratio) ? 255 : 0;
        }
    }
    cv::Mat filled;
    cv::inpaint(depth8, invalid, filled, 1.0, cv::INPAINT_NS);
    for (int r = 0; r < height; ++r) {
        for (int c = 0; c < width; ++c) {
            depth_input_[static_cast<size_t>(r * width + c)] =
                static_cast<float>(filled.at<uint8_t>(r, c)) / 255.0f;
        }
    }
}

void UastTracker::PrepareObservation(const OdometryState& odom,
                                     std::vector<float>* obs) const {
    const Eigen::Matrix3f rotation_wc =
        odom.orientation.toRotationMatrix() * rotation_bc_;
    const Eigen::Matrix3f rotation_cw = rotation_wc.transpose();

    Eigen::Vector3f velocity = rotation_cw * odom.velocity / vel_max_;
    Eigen::Vector3f acceleration =
        rotation_cw * last_acceleration_ / acc_max_;
    Eigen::Vector3f goal = rotation_cw * (goal_ - odom.position) / goal_length_;
    const float goal_norm = goal.norm();
    if (goal_norm > 1.0f) {
        goal /= goal_norm;
    }

    const float values[9] = {
        velocity.x(), velocity.y(), velocity.z(),
        acceleration.x(), acceleration.y(), acceleration.z(),
        goal.x(), goal.y(), goal.z(),
    };
    obs->assign(static_cast<size_t>(9 * kCells), 0.0f);
    for (int cell = 0; cell < kCells; ++cell) {
        const int lattice_id = kCells - 1 - cell;
        const Eigen::Matrix3f& rotation = lattice_.rotation(lattice_id);
        for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) {
                float sum = 0.0f;
                for (int k = 0; k < 3; ++k) {
                    sum += values[row * 3 + k] * rotation(k, col);
                }
                (*obs)[static_cast<size_t>((row * 3 + col) * kCells + cell)] =
                    sum;
            }
        }
    }
}

bool UastTracker::Update(const float* depth, int width, int height,
                         const OdometryState& odom, double now_sec,
                         std::string* error) {
    if (!initialised_) {
        if (error != nullptr) *error = "UAST tracker is not initialised";
        return false;
    }
    if (depth == nullptr || width <= 0 || height <= 0) {
        if (error != nullptr) *error = "UAST depth frame is empty";
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    odom_ = odom;

    const int target_width = config_.camera.width;
    const int target_height = config_.camera.height;
    depth_raw_.assign(static_cast<size_t>(target_width * target_height), 0.0f);
    if (width == target_width && height == target_height) {
        for (size_t i = 0; i < depth_raw_.size(); ++i) {
            const float value = depth[i] * config_.depth_scale;
            depth_raw_[i] = std::isfinite(value)
                                ? Clamp(value, 0.0f, config_.max_depth)
                                : 0.0f;
        }
    } else {
        cv::Mat source(height, width, CV_32F, const_cast<float*>(depth));
        cv::Mat resized;
        cv::resize(source, resized, cv::Size(target_width, target_height), 0.0,
                   0.0, cv::INTER_NEAREST);
        for (int r = 0; r < target_height; ++r) {
            for (int c = 0; c < target_width; ++c) {
                const float value =
                    resized.at<float>(r, c) * config_.depth_scale;
                depth_raw_[static_cast<size_t>(r * target_width + c)] =
                    std::isfinite(value)
                        ? Clamp(value, 0.0f, config_.max_depth)
                        : 0.0f;
            }
        }
    }

    if (!initialised_ || last_seen_time_ <= 0.0) {
        last_seen_time_ = now_sec;
    }
    if (last_update_time_ > 0.0 && now_sec > last_update_time_) {
        const double instant = 1.0 / (now_sec - last_update_time_);
        update_hz_ = update_hz_ <= 0.0 ? instant : 0.8 * update_hz_ + 0.2 * instant;
    }
    last_update_time_ = now_sec;

    PrepareMaskAndDepth(odom, now_sec);
    UpdateOccupancy(odom);
    if (trail_.empty() ||
        (trail_.back() - odom.position.head<2>()).norm() > 0.25f) {
        trail_.emplace_back(odom.position.head<2>());
    }
    PrepareObservation(odom, &obs_input_);

    std::array<float, 135> endstate{};
    std::array<float, 15> score{};
    const auto start = std::chrono::steady_clock::now();
    if (!network_.Infer(depth_input_, mask_input_, obs_input_, &endstate, &score,
                        error)) {
        return false;
    }
    const auto end = std::chrono::steady_clock::now();
    stats_.inference_ms =
        std::chrono::duration<double, std::milli>(end - start).count();

    DecodePrediction(endstate, score, odom);
    last_position_ = odom.position;
    RenderPreview(odom);
    return true;
}

void UastTracker::DecodePrediction(const std::array<float, 135>& endstate,
                                   const std::array<float, 15>& score,
                                   const OdometryState& odom) {
    const Eigen::Matrix3f rotation_wc =
        odom.orientation.toRotationMatrix() * rotation_bc_;

    std::array<float, 15> cell_pred[9];
    for (int channel = 0; channel < 9; ++channel) {
        for (int cell = 0; cell < kCells; ++cell) {
            cell_pred[channel][cell] =
                endstate[static_cast<size_t>(channel * kCells + cell)];
        }
    }
    for (int cell = 0; cell < kCells; ++cell) {
        const int lattice_id = kCells - 1 - cell;
        float prediction[9];
        for (int channel = 0; channel < 9; ++channel) {
            prediction[channel] = cell_pred[channel][cell];
        }
        const Eigen::Matrix<float, 9, 1> endstate_body =
            PredToEndstate(lattice_, prediction, lattice_id, vel_max_,
                           acc_max_);
        cell_positions_world_[cell] = rotation_wc * endstate_body.head<3>();
        cell_velocities_world_[cell] =
            rotation_wc * endstate_body.segment<3>(3);
        cell_accelerations_world_[cell] =
            rotation_wc * endstate_body.segment<3>(6);
        cell_scores_[cell] = score[cell];
    }

    best_cell_ = 0;
    for (int cell = 1; cell < kCells; ++cell) {
        if (cell_scores_[cell] < cell_scores_[best_cell_]) {
            best_cell_ = cell;
        }
    }
    stats_.best_score = cell_scores_[best_cell_];
    stats_.action_id = best_cell_;
    stats_.lattice_id = kCells - 1 - best_cell_;
    stats_.target_world = target_world_;
    stats_.update_hz = update_hz_;

    const Eigen::Vector3f start = odom.position;
    const Eigen::Vector3f end = start + cell_positions_world_[best_cell_];
    poly_x_ = Poly5(start.x(), odom.velocity.x(), last_acceleration_.x(), end.x(),
                    cell_velocities_world_[best_cell_].x(),
                    cell_accelerations_world_[best_cell_].x(), segment_time_);
    poly_y_ = Poly5(start.y(), odom.velocity.y(), last_acceleration_.y(), end.y(),
                    cell_velocities_world_[best_cell_].y(),
                    cell_accelerations_world_[best_cell_].y(), segment_time_);
    poly_z_ = Poly5(start.z(), odom.velocity.z(), last_acceleration_.z(), end.z(),
                    cell_velocities_world_[best_cell_].z(),
                    cell_accelerations_world_[best_cell_].z(), segment_time_);
    control_time_ = 0.0f;
    have_trajectory_ = true;
}

void UastTracker::UpdateOccupancy(const OdometryState& odom) {
    if (voxel_map_.empty()) {
        return;
    }
    const Eigen::Matrix3f rotation_wc =
        odom.orientation.toRotationMatrix() * rotation_bc_;
    const int width = config_.camera.width;
    const int height = config_.camera.height;
    const int size = config_.map_size;
    for (int r = 0; r < height; r += 2) {
        for (int c = 0; c < width; c += 2) {
            const float depth =
                depth_raw_[static_cast<size_t>(r * width + c)];
            if (!(depth > 0.0f)) {
                continue;
            }
            const float uc = static_cast<float>(width - 1 - c);
            const float vc = static_cast<float>(height - 1 - r);
            const Eigen::Vector3f point_camera(
                depth, (uc - config_.camera.cx) * depth / config_.camera.fx,
                (vc - config_.camera.cy) * depth / config_.camera.fy);
            const Eigen::Vector3f point_world =
                rotation_wc * point_camera + odom.position;
            // Keep a 2D slice around the flight altitude: floor and ceiling
            // would otherwise fill the whole grid.
            if (std::abs(point_world.z() - odom.position.z()) > 0.8f) {
                continue;
            }
            const Eigen::Vector3f middle_world =
                rotation_wc * (0.5f * point_camera) + odom.position;
            const int free_x = static_cast<int>(
                (middle_world.x() - map_origin_.x()) / config_.map_resolution);
            const int free_y = static_cast<int>(
                (middle_world.y() - map_origin_.y()) / config_.map_resolution);
            if (free_x >= 0 && free_x < size && free_y >= 0 && free_y < size) {
                uint8_t& cell = voxel_map_[static_cast<size_t>(free_y * size + free_x)];
                if (cell == 0) {
                    cell = 2;  // visible free space, no longer unexplored
                }
            }
            const int mx = static_cast<int>(
                (point_world.x() - map_origin_.x()) / config_.map_resolution);
            const int my = static_cast<int>(
                (point_world.y() - map_origin_.y()) / config_.map_resolution);
            if (mx >= 0 && mx < size && my >= 0 && my < size) {
                voxel_map_[static_cast<size_t>(my * size + mx)] = 1;
            }
        }
    }
}

void UastTracker::SearchForTarget(const OdometryState& odom, double now_sec) {
    (void)now_sec;
    const float distance =
        (odom.position.head<2>() - goal_.head<2>()).norm();
    if (distance >= 5.0f) {
        return;
    }
    const int size = config_.map_size;
    // Paper Sec.3.4: randomly sample the unexplored region, keep the farthest
    // valid candidate. This avoids scanning the whole 200x200 grid every tick.
    float best_distance = -1.0f;
    Eigen::Vector2f best_point = Eigen::Vector2f::Zero();
    const Eigen::Vector2f forward =
        (odom.orientation * Eigen::Vector3f::UnitX()).head<2>().normalized();
    const auto free_line = [&](const Eigen::Vector2f& point) {
        const Eigen::Vector2f delta = point - odom.position.head<2>();
        const float length = delta.norm();
        const int steps = std::max(1, static_cast<int>(length / 0.5f));
        for (int i = 1; i < steps; ++i) {
            const Eigen::Vector2f sample =
                odom.position.head<2>() + delta * (static_cast<float>(i) / steps);
            const int mx = static_cast<int>(
                (sample.x() - map_origin_.x()) / config_.map_resolution);
            const int my = static_cast<int>(
                (sample.y() - map_origin_.y()) / config_.map_resolution);
            if (mx < 0 || mx >= size || my < 0 || my >= size) {
                return false;
            }
            if (voxel_map_[static_cast<size_t>(my * size + mx)] == 1) {
                return false;
            }
        }
        return true;
    };
    std::uniform_int_distribution<int> cell(0, size - 1);
    for (int attempt = 0; attempt < 2000; ++attempt) {
        const int mx = cell(rng_);
        const int my = cell(rng_);
        if (voxel_map_[static_cast<size_t>(my * size + mx)] != 0) {
            continue;
        }
        const Eigen::Vector2f point(
            map_origin_.x() + static_cast<float>(mx) * config_.map_resolution,
            map_origin_.y() + static_cast<float>(my) * config_.map_resolution);
        const float d = (point - odom.position.head<2>()).norm();
        const bool behind =
            (point - odom.position.head<2>()).dot(forward) < -2.0f;
        if (!behind && d <= search_radius_current_ && d > best_distance &&
            free_line(point)) {
            best_distance = d;
            best_point = point;
        }
    }
    if (best_distance > 0.0f) {
        goal_ = Eigen::Vector3f(best_point.x(), best_point.y(),
                                odom.position.z());
        return;
    }
    // Saturated frontier: expand the search radius (paper's 1.5x rule) and
    // fall back to the spiral parametrisation r(theta) = r0 + eps * theta.
    search_radius_current_ =
        std::min(search_radius_current_ * 1.5f, config_.search_radius * 4.0f);
    search_direction_deg_ =
        std::fmod(search_direction_deg_ + config_.search_step_deg, 360.0f);
    const float angle = search_direction_deg_ / 180.0f * kPi;
    goal_ = Eigen::Vector3f(
        odom.position.x() + search_radius_current_ * std::cos(angle),
        odom.position.y() + search_radius_current_ * std::sin(angle),
        odom.position.z());
}

bool UastTracker::Step(double now_sec, ControlCommand* command) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (command == nullptr || !initialised_) {
        return false;
    }
    if (search_mode_) {
        SearchForTarget(odom_, now_sec);
    }
    if (arrived_) {
        command->ready = false;
        command->position = odom_.position;
        command->velocity.setZero();
        command->acceleration.setZero();
        command->yaw = last_yaw_;
        command->yaw_dot = 0.0f;
        command->action_id = stats_.action_id;
        command->lattice_id = stats_.lattice_id;
        command->score = stats_.best_score;
        stats_.arrived = true;
        return true;
    }
    if (!have_trajectory_ || control_time_ > segment_time_) {
        return false;
    }

    control_time_ += config_.control_dt;
    if (control_time_ > segment_time_) {
        control_time_ = segment_time_;
    }
    const float t = control_time_;
    command->ready = true;
    command->position =
        Eigen::Vector3f(poly_x_.Position(t), poly_y_.Position(t),
                        poly_z_.Position(t));
    command->velocity =
        Eigen::Vector3f(poly_x_.Velocity(t), poly_y_.Velocity(t),
                        poly_z_.Velocity(t));
    command->acceleration =
        Eigen::Vector3f(poly_x_.Acceleration(t), poly_y_.Acceleration(t),
                        poly_z_.Acceleration(t));
    CalculateYawTrack(command->velocity, goal_ - command->position, last_yaw_,
                      config_.control_dt, &command->yaw, &command->yaw_dot);
    command->action_id = stats_.action_id;
    command->lattice_id = stats_.lattice_id;
    command->score = stats_.best_score;
    last_yaw_ = command->yaw;
    last_acceleration_ = command->acceleration;
    if ((command->position - goal_).norm() < config_.goal_tolerance) {
        arrived_ = true;
        stats_.arrived = true;
    }
    return true;
}

void UastTracker::RenderPreview(const OdometryState& odom) {
    const int tile_w = 640;
    const int tile_h = 360;
    preview_ = cv::Mat::zeros(tile_h * 2, tile_w * 2, CV_8UC3);

    // Depth + target mask.
    cv::Mat depth_vis(config_.camera.height, config_.camera.width, CV_32F,
                      depth_raw_.data());
    cv::Mat depth_norm;
    depth_vis.convertTo(depth_norm, CV_8U,
                        255.0 / std::max(1e-3f, config_.max_depth));
    cv::Mat depth_color;
    cv::applyColorMap(depth_norm, depth_color, cv::COLORMAP_JET);
    cv::Mat depth_tile;
    cv::resize(depth_color, depth_tile, cv::Size(tile_w, tile_h), 0.0, 0.0,
               cv::INTER_NEAREST);
    cv::Mat mask_view(config_.camera.height, config_.camera.width, CV_32F,
                      mask_full_.data());
    cv::Mat mask_tile;
    cv::resize(mask_view, mask_tile, cv::Size(tile_w, tile_h), 0.0, 0.0,
               cv::INTER_NEAREST);
    for (int r = 0; r < tile_h; ++r) {
        const float* mask_row = mask_tile.ptr<float>(r);
        cv::Vec3b* color_row = depth_tile.ptr<cv::Vec3b>(r);
        for (int c = 0; c < tile_w; ++c) {
            if (mask_row[c] <= 0.5f) {
                continue;
            }
            color_row[c] = cv::Vec3b(0.25f * color_row[c][0],
                                     0.25f * color_row[c][1],
                                     0.75f * 255.0f + 0.25f * color_row[c][2]);
        }
    }
    if (target_bbox_.area() > 0) {
        const float sx = static_cast<float>(tile_w) / config_.camera.width;
        const float sy = static_cast<float>(tile_h) / config_.camera.height;
        cv::rectangle(
            depth_tile,
            cv::Point(static_cast<int>(target_bbox_.x * sx),
                      static_cast<int>(target_bbox_.y * sy)),
            cv::Point(static_cast<int>((target_bbox_.x + target_bbox_.width) * sx),
                      static_cast<int>((target_bbox_.y + target_bbox_.height) * sy)),
            cv::Scalar(0, 255, 255), 2);
    }
    depth_tile.copyTo(preview_(cv::Rect(0, 0, tile_w, tile_h)));
    cv::putText(preview_, "UAST depth + tracked-target mask", cv::Point(12, 26),
                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2);

    // Primitive fan and best trajectory, top-down in the body frame.
    cv::Mat topdown = cv::Mat::zeros(tile_h, tile_w, CV_8UC3);
    float reach = 1.0f;
    for (const auto& p : cell_positions_world_) {
        reach = std::max(reach, p.head<2>().norm());
    }
    const float scale =
        std::min(48.0f, std::max(10.0f, 0.36f * tile_h / reach));
    const cv::Point center(tile_w / 2, tile_h - 40);
    cv::line(topdown, cv::Point(0, center.y), cv::Point(tile_w, center.y),
             cv::Scalar(40, 40, 40), 1);
    cv::line(topdown, cv::Point(center.x, 0), cv::Point(center.x, tile_h),
             cv::Scalar(40, 40, 40), 1);
    for (int cell = 0; cell < kCells; ++cell) {
        const Eigen::Vector3f& p = cell_positions_world_[cell];
        const cv::Point end(center.x + static_cast<int>(p.y() * scale),
                            center.y - static_cast<int>(p.x() * scale));
        const bool best = cell == best_cell_;
        cv::line(topdown, center, end,
                 best ? cv::Scalar(80, 255, 80) : cv::Scalar(120, 120, 120),
                 best ? 3 : 1);
        cv::circle(topdown, end, best ? 5 : 3,
                   best ? cv::Scalar(80, 255, 80) : cv::Scalar(180, 180, 180),
                   -1);
    }
    // 15 sampled polynomial points of the selected trajectory.
    std::vector<cv::Point> curve;
    for (int i = 0; i <= 20; ++i) {
        const float t = segment_time_ * static_cast<float>(i) / 20.0f;
        const Eigen::Vector3f p(poly_x_.Position(t), poly_y_.Position(t),
                                poly_z_.Position(t));
        const Eigen::Vector3f delta = p - odom.position;
        curve.emplace_back(center.x + static_cast<int>(delta.y() * scale),
                           center.y - static_cast<int>(delta.x() * scale));
    }
    cv::polylines(topdown, curve, false, cv::Scalar(0, 220, 255), 2);
    const Eigen::Vector3f goal_delta = goal_ - odom.position;
    cv::arrowedLine(
        topdown, center,
        cv::Point(center.x + static_cast<int>(goal_delta.y() * scale),
                  center.y - static_cast<int>(goal_delta.x() * scale)),
        cv::Scalar(255, 80, 80), 2, cv::LINE_AA, 0, 0.08);
    cv::putText(topdown, "primitive fan / best trajectory (body x-y)",
                cv::Point(12, 26), cv::FONT_HERSHEY_SIMPLEX, 0.65,
                cv::Scalar(255, 255, 255), 2);
    topdown.copyTo(preview_(cv::Rect(tile_w, 0, tile_w, tile_h)));

    // Occupancy map.
    constexpr int kOccSize = 360;
    constexpr float kViewMeters = 40.0f;
    const float meters_per_pixel = kViewMeters / kOccSize;
    cv::Mat occ_small = cv::Mat::zeros(kOccSize, kOccSize, CV_8UC3);
    for (int py = 0; py < kOccSize; ++py) {
        for (int px = 0; px < kOccSize; ++px) {
            const float wx = odom.position.x() +
                             (static_cast<float>(px) - 0.5f * kOccSize) *
                                 meters_per_pixel;
            const float wy = odom.position.y() +
                             (0.5f * kOccSize - static_cast<float>(py)) *
                                 meters_per_pixel;
            const int mx = static_cast<int>(
                (wx - map_origin_.x()) / config_.map_resolution);
            const int my = static_cast<int>(
                (wy - map_origin_.y()) / config_.map_resolution);
            uint8_t value = 0;
            if (mx >= 0 && mx < config_.map_size && my >= 0 &&
                my < config_.map_size) {
                const uint8_t occupancy =
                    voxel_map_[static_cast<size_t>(my * config_.map_size + mx)];
                value = occupancy == 1 ? 235 : (occupancy == 2 ? 70 : 25);
            }
            occ_small.at<cv::Vec3b>(py, px) =
                cv::Vec3b(value, value, value);
        }
    }
    const auto to_occ_pixel = [&](const Eigen::Vector3f& point) {
        return cv::Point(
            static_cast<int>(0.5f * kOccSize +
                             (point.x() - odom.position.x()) /
                                 meters_per_pixel),
            static_cast<int>(0.5f * kOccSize -
                             (point.y() - odom.position.y()) /
                                 meters_per_pixel));
    };
    cv::circle(occ_small, to_occ_pixel(odom.position), 5,
               cv::Scalar(0, 255, 0), -1);
    cv::circle(occ_small, to_occ_pixel(goal_), 5, cv::Scalar(0, 0, 255), -1);
    for (size_t i = 1; i < trail_.size(); ++i) {
        cv::line(occ_small,
                 to_occ_pixel(Eigen::Vector3f(trail_[i - 1].x(),
                                              trail_[i - 1].y(), 0.0f)),
                 to_occ_pixel(Eigen::Vector3f(trail_[i].x(), trail_[i].y(),
                                              0.0f)),
                 cv::Scalar(0, 200, 255), 2);
    }
    cv::Mat map_tile;
    cv::resize(occ_small, map_tile, cv::Size(tile_w, tile_h), 0.0, 0.0,
               cv::INTER_NEAREST);
    cv::putText(map_tile, "occupancy 0.5 m/cell, 40 m window",
                cv::Point(12, 26), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                cv::Scalar(255, 255, 255), 2);
    map_tile.copyTo(preview_(cv::Rect(0, tile_h, tile_w, tile_h)));

    // Stats panel.
    cv::Mat panel = cv::Mat::zeros(tile_h, tile_w, CV_8UC3);
    int y = 42;
    const auto line = [&](const std::string& text, const cv::Scalar& color) {
        cv::putText(panel, text, cv::Point(24, y), cv::FONT_HERSHEY_SIMPLEX,
                    0.68, color, 2);
        y += 34;
    };
    line("UAST tracking policy (C++ / ONNX Runtime)", cv::Scalar(255, 255, 255));
    line("inference: " + std::to_string(stats_.inference_ms).substr(0, 5) +
             " ms   update: " + std::to_string(update_hz_).substr(0, 4) + " Hz",
         cv::Scalar(200, 220, 255));
    line("target: " +
             std::string(stats_.target_visible
                             ? (stats_.target_predicted ? "visible(pred)"
                                                        : "visible")
                             : (stats_.target_predicted ? "occluded(pred)"
                                                        : "lost")) +
             "   pixels: " + std::to_string(visible_pixels_) +
             "   z: " + std::to_string(target_depth_median_).substr(0, 5),
         stats_.target_visible ? cv::Scalar(120, 255, 120)
                               : cv::Scalar(120, 120, 255));
    line("mode: " + std::string(search_mode_ ? "SEARCH" : "TRACK") +
             "   action: " + std::to_string(stats_.action_id) +
             "   cost: " + std::to_string(stats_.best_score).substr(0, 6),
         search_mode_ ? cv::Scalar(120, 200, 255) : cv::Scalar(120, 255, 120));
    line("goal: [" + std::to_string(goal_.x()).substr(0, 6) + ", " +
             std::to_string(goal_.y()).substr(0, 6) + ", " +
             std::to_string(goal_.z()).substr(0, 6) + "]",
         cv::Scalar(220, 220, 220));
    // Cost bars, one per primitive.
    const int bar_x = 24;
    const int bar_y = 240;
    const float max_score = *std::max_element(cell_scores_.begin(),
                                              cell_scores_.end());
    for (int cell = 0; cell < kCells; ++cell) {
        const int h = static_cast<int>(
            90.0f * cell_scores_[cell] / std::max(1e-3f, max_score));
        const int x = bar_x + cell * 40;
        cv::rectangle(panel, cv::Rect(x, bar_y + 100 - h, 24, h),
                      cell == best_cell_ ? cv::Scalar(80, 255, 80)
                                         : cv::Scalar(140, 140, 140),
                      -1);
        cv::putText(panel, std::to_string(cell), cv::Point(x + 2, bar_y + 130),
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(200, 200, 200),
                    1);
    }
    cv::putText(panel, "primitive cost (lower is better)", cv::Point(24, 225),
                cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(200, 200, 200), 1);
    panel.copyTo(preview_(cv::Rect(tile_w, tile_h, tile_w, tile_h)));

    // Occupancy image for the component publisher (top-down only).
    occupancy_image_ = cv::Mat::zeros(360, 640, CV_8UC3);
    occ_small.copyTo(occupancy_image_(cv::Rect(0, 0, 360, 360)));
    cv::putText(occupancy_image_, "occupancy", cv::Point(372, 30),
                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2);
}

}  // namespace uast
}  // namespace perception
}  // namespace autonomy
