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

#ifndef AUTONOMY_PERCEPTION_UAST_MATH_HPP_
#define AUTONOMY_PERCEPTION_UAST_MATH_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cmath>
#include <vector>

namespace autonomy {
namespace perception {
namespace uast {

// Lattice primitive geometry, ported from UAST/policy/primitive.py.
struct LatticeParams {
    int horizon_num = 5;
    int vertical_num = 3;
    int radio_num = 1;
    float horizon_fov_deg = 90.0f;
    float vertical_fov_deg = 60.0f;
    float horizon_anchor_fov_deg = 30.0f;
    float vertical_anchor_fov_deg = 30.0f;
    float radio_range = 5.0f;
};

class Lattice {
public:
    explicit Lattice(const LatticeParams& params);

    int traj_num() const { return traj_num_; }
    int horizon_num() const { return params_.horizon_num; }
    int vertical_num() const { return params_.vertical_num; }
    float radio_range() const { return params_.radio_range; }
    float yaw_diff() const { return yaw_diff_; }
    float pitch_diff() const { return pitch_diff_; }

    float yaw(int id) const { return yaw_[id]; }
    float pitch(int id) const { return pitch_[id]; }
    const Eigen::Matrix3f& rotation(int id) const { return rotation_[id]; }
    const Eigen::Vector3f& position(int id) const { return position_[id]; }

private:
    LatticeParams params_;
    int traj_num_ = 0;
    float yaw_diff_ = 0.0f;
    float pitch_diff_ = 0.0f;
    std::vector<float> yaw_;
    std::vector<float> pitch_;
    std::vector<Eigen::Matrix3f> rotation_;
    std::vector<Eigen::Vector3f> position_;
};

// Quintic polynomial per axis, ported from UAST/policy/poly_solver.py.
class Poly5 {
public:
    Poly5() = default;
    Poly5(float p0, float v0, float a0, float p1, float v1, float a1,
          float tf);

    float Position(float t) const;
    float Velocity(float t) const;
    float Acceleration(float t) const;

private:
    float a_[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
};

// Port of calculate_yaw_track() from UAST/policy/poly_solver.py. The goal
// direction dominates so the camera keeps pointing at the tracked target.
void CalculateYawTrack(const Eigen::Vector3f& vel_dir,
                       const Eigen::Vector3f& goal_dir, float last_yaw,
                       float dt, float* yaw, float* yaw_dot,
                       float max_yaw_rate = 0.3f);

// StateTransform.pred_to_endstate_cpu for one lattice cell.
Eigen::Matrix<float, 9, 1> PredToEndstate(const Lattice& lattice,
                                         const float* prediction,
                                         int lattice_id, float vel_max,
                                         float acc_max);

}  // namespace uast
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_UAST_MATH_HPP_
