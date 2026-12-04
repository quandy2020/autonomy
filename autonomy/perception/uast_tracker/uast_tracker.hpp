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

#ifndef AUTONOMY_PERCEPTION_UAST_TRACKER_HPP_
#define AUTONOMY_PERCEPTION_UAST_TRACKER_HPP_

#include "autonomy/perception/uast_tracker/uast_math.hpp"
#include "autonomy/perception/uast_tracker/uast_network.hpp"
#include "autonomy/perception/uast_tracker/uast_target_filter.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>

#include <array>
#include <mutex>
#include <random>
#include <string>
#include <vector>

namespace autonomy {
namespace perception {
namespace uast {

struct CameraConfig {
    int width = 160;
    int height = 96;
    int mask_width = 40;
    int mask_height = 24;
    float fx = 80.0f;
    float fy = 80.0f;
    float cx = 80.0f;
    float cy = 45.0f;
    float pitch_deg = 0.0f;
};

struct TrackerConfig {
    CameraConfig camera;
    LatticeParams lattice;
    std::string model_path;
    std::string backend = "onnx";
    float velocity = 6.0f;
    float vel_align = 6.0f;
    float acc_align = 6.0f;
    float max_depth = 20.0f;
    float min_depth = 0.04f;
    float depth_scale = 1.0f;
    float control_dt = 0.02f;
    float lost_timeout = 2.0f;
    float target_radius = 0.3f;
    float goal_tolerance = 2.0f;
    Eigen::Vector3f initial_goal = Eigen::Vector3f(-45.0f, -45.0f, 2.0f);
    bool enable_search = true;
    int map_size = 200;
    float map_resolution = 0.5f;
    float search_radius = 25.0f;
    float search_step_deg = 45.0f;
};

struct OdometryState {
    Eigen::Vector3f position = Eigen::Vector3f::Zero();
    Eigen::Quaternionf orientation = Eigen::Quaternionf::Identity();
    Eigen::Vector3f velocity = Eigen::Vector3f::Zero();
};

struct ControlCommand {
    bool ready = false;
    Eigen::Vector3f position = Eigen::Vector3f::Zero();
    Eigen::Vector3f velocity = Eigen::Vector3f::Zero();
    Eigen::Vector3f acceleration = Eigen::Vector3f::Zero();
    float yaw = 0.0f;
    float yaw_dot = 0.0f;
    int action_id = -1;
    int lattice_id = -1;
    float score = 0.0f;
};

struct TrackerStats {
    double inference_ms = 0.0;
    double update_hz = 0.0;
    float best_score = 0.0f;
    int action_id = -1;
    int lattice_id = -1;
    int visible_pixels = 0;
    bool target_visible = false;
    bool target_predicted = false;
    bool search_mode = false;
    bool arrived = false;
    Eigen::Vector3f target_world = Eigen::Vector3f::Zero();
};

// C++ port of test_uast_track.py: depth/mask preprocessing, network inference,
// primitive end-state decoding, quintic trajectory generation, target
// re-localisation and the occupancy-grid search fallback.
class UastTracker {
public:
    UastTracker() = default;
    ~UastTracker() = default;

    bool Init(const TrackerConfig& config, std::string* error);
    bool Update(const float* depth, int width, int height,
                const OdometryState& odom, double now_sec, std::string* error);
    bool Step(double now_sec, ControlCommand* command);

    void SetGoal(const Eigen::Vector3f& goal);
    void SetExternalDetection(const cv::Rect& bbox, float score);

    const TrackerConfig& config() const { return config_; }
    const TrackerStats& stats() const { return stats_; }
    const cv::Mat& preview() const { return preview_; }
    const cv::Mat& occupancy_image() const { return occupancy_image_; }
    const Lattice& lattice() const { return lattice_; }
    const std::array<Eigen::Vector3f, 15>& cell_positions_world() const {
        return cell_positions_world_;
    }
    const std::array<float, 15>& cell_costs() const { return cell_scores_; }
    void SampleBestTrajectory(float step_sec,
                              std::vector<Eigen::Vector3f>* points) const;

private:
    void PrepareMaskAndDepth(const OdometryState& odom, double now_sec);
    void PrepareObservation(const OdometryState& odom,
                            std::vector<float>* obs) const;
    void DecodePrediction(const std::array<float, 135>& endstate,
                          const std::array<float, 15>& score,
                          const OdometryState& odom);
    void UpdateOccupancy(const OdometryState& odom);
    void SearchForTarget(const OdometryState& odom, double now_sec);
    void RenderPreview(const OdometryState& odom);
    void BuildSphere();

    TrackerConfig config_;
    Lattice lattice_{LatticeParams{}};
    UastNetwork network_;

    float vel_max_ = 6.0f;
    float acc_max_ = 6.0f;
    float segment_time_ = 2.0f;
    float goal_length_ = 10.0f;
    Eigen::Matrix3f rotation_bc_ = Eigen::Matrix3f::Identity();

    std::vector<Eigen::Vector3f> sphere_points_;
    std::vector<uint8_t> voxel_map_;
    std::vector<Eigen::Vector2f> trail_;
    TargetFilter target_filter_;
    bool filter_initialized_ = false;
    double last_filter_time_ = 0.0;
    cv::Rect target_bbox_;
    float target_depth_median_ = 0.0f;
    cv::Rect external_bbox_;
    float external_score_ = 0.0f;
    double external_time_ = -1.0;
    Eigen::Vector2f map_origin_ = Eigen::Vector2f::Zero();
    std::vector<float> depth_raw_;
    std::vector<float> mask_full_;
    std::vector<float> depth_input_;
    std::vector<float> mask_input_;
    std::vector<float> obs_input_;
    int visible_pixels_ = 0;

    Eigen::Vector3f goal_ = Eigen::Vector3f::Zero();
    Eigen::Vector3f target_world_ = Eigen::Vector3f::Zero();
    Eigen::Vector3f last_acceleration_ = Eigen::Vector3f::Zero();
    Eigen::Vector3f last_position_ = Eigen::Vector3f::Zero();
    OdometryState odom_;
    bool initialised_ = false;
    bool search_mode_ = false;
    bool arrived_ = false;
    double last_seen_time_ = 0.0;
    double last_update_time_ = 0.0;
    double update_hz_ = 0.0;

    Poly5 poly_x_;
    Poly5 poly_y_;
    Poly5 poly_z_;
    float control_time_ = 0.0f;
    bool have_trajectory_ = false;
    float last_yaw_ = 0.0f;
    float search_direction_deg_ = 0.0f;
    float search_radius_current_ = 25.0f;
    std::mt19937 rng_{42};

    std::array<Eigen::Vector3f, 15> cell_positions_world_{};
    std::array<Eigen::Vector3f, 15> cell_velocities_world_{};
    std::array<Eigen::Vector3f, 15> cell_accelerations_world_{};
    std::array<float, 15> cell_scores_{};
    int best_cell_ = 0;

    TrackerStats stats_;
    cv::Mat preview_;
    cv::Mat occupancy_image_;
    std::mutex mutex_;
};

}  // namespace uast
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_UAST_TRACKER_HPP_
