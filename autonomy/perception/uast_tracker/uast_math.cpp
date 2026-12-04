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

#include "autonomy/perception/uast_tracker/uast_math.hpp"

#include <algorithm>

namespace autonomy {
namespace perception {
namespace uast {
namespace {

constexpr float kPi = 3.14159265358979323846f;

float WrapAngle(float angle) {
    angle = std::fmod(angle + kPi, 2.0f * kPi);
    if (angle < 0.0f) {
        angle += 2.0f * kPi;
    }
    return angle - kPi;
}

}  // namespace

Lattice::Lattice(const LatticeParams& params) : params_(params) {
    traj_num_ = params_.vertical_num * params_.horizon_num * params_.radio_num;
    const float direction_diff =
        params_.horizon_num == 1
            ? 0.0f
            : params_.horizon_fov_deg / 180.0f * kPi / params_.horizon_num;
    const float altitude_diff =
        params_.vertical_num == 1
            ? 0.0f
            : params_.vertical_fov_deg / 180.0f * kPi / params_.vertical_num;
    const float radio_diff =
        params_.radio_range / static_cast<float>(params_.radio_num);

    yaw_.reserve(traj_num_);
    pitch_.reserve(traj_num_);
    rotation_.reserve(traj_num_);
    position_.reserve(traj_num_);
    for (int h = 0; h < params_.radio_num; ++h) {
        for (int i = 0; i < params_.vertical_num; ++i) {
            for (int j = 0; j < params_.horizon_num; ++j) {
                const float radio = static_cast<float>(h + 1) * radio_diff;
                const float alpha =
                    -direction_diff * (params_.horizon_num - 1) / 2.0f +
                    static_cast<float>(j) * direction_diff;
                const float beta =
                    -altitude_diff * (params_.vertical_num - 1) / 2.0f +
                    static_cast<float>(i) * altitude_diff;
                const Eigen::Vector3f pos(
                    std::cos(beta) * std::cos(alpha) * radio,
                    std::cos(beta) * std::sin(alpha) * radio,
                    std::sin(beta) * radio);
                // scipy Rotation.from_euler('ZYX', [alpha, -beta, 0])
                const Eigen::Matrix3f rotation =
                    Eigen::AngleAxisf(alpha, Eigen::Vector3f::UnitZ())
                        .toRotationMatrix() *
                    Eigen::AngleAxisf(-beta, Eigen::Vector3f::UnitY())
                        .toRotationMatrix();
                yaw_.push_back(alpha);
                pitch_.push_back(beta);
                rotation_.push_back(rotation);
                position_.push_back(pos);
            }
        }
    }
    yaw_diff_ = 0.5f * params_.horizon_anchor_fov_deg / 180.0f * kPi;
    pitch_diff_ = 0.5f * params_.vertical_anchor_fov_deg / 180.0f * kPi;
}

Poly5::Poly5(float p0, float v0, float a0, float p1, float v1, float a1,
             float tf) {
    if (tf <= 1e-6f) {
        a_[0] = p1;
        a_[1] = v1;
        a_[2] = 0.5f * a1;
        return;
    }
    const float t2 = tf * tf;
    const float t3 = t2 * tf;
    const float t4 = t3 * tf;
    const float t5 = t4 * tf;
    a_[0] = p0;
    a_[1] = v0;
    a_[2] = 0.5f * a0;
    a_[3] = -10.0f / t3 * p0 - 6.0f / t2 * v0 - 3.0f / (2.0f * tf) * a0 +
            10.0f / t3 * p1 - 4.0f / t2 * v1 + 1.0f / (2.0f * tf) * a1;
    a_[4] = 15.0f / t4 * p0 + 8.0f / t3 * v0 + 3.0f / (2.0f * t2) * a0 -
            15.0f / t4 * p1 + 7.0f / t3 * v1 - 1.0f / t2 * a1;
    a_[5] = -6.0f / t5 * p0 - 3.0f / t4 * v0 - 1.0f / (2.0f * t3) * a0 +
            6.0f / t5 * p1 - 3.0f / t4 * v1 + 1.0f / (2.0f * t3) * a1;
}

float Poly5::Position(float t) const {
    return a_[0] + t * (a_[1] + t * (a_[2] + t * (a_[3] + t * (a_[4] + t * a_[5]))));
}

float Poly5::Velocity(float t) const {
    return a_[1] + t * (2.0f * a_[2] +
                        t * (3.0f * a_[3] + t * (4.0f * a_[4] + 5.0f * a_[5] * t)));
}

float Poly5::Acceleration(float t) const {
    return 2.0f * a_[2] +
           t * (6.0f * a_[3] + t * (12.0f * a_[4] + 20.0f * a_[5] * t));
}

void CalculateYawTrack(const Eigen::Vector3f& vel_dir,
                       const Eigen::Vector3f& goal_dir, float last_yaw,
                       float dt, float* yaw, float* yaw_dot,
                       float max_yaw_rate) {
    const float max_yaw_dot = max_yaw_rate * kPi;
    const Eigen::Vector3f vel_norm =
        vel_dir / (vel_dir.norm() + 1e-5f);
    const float goal_dist = goal_dir.norm();
    const Eigen::Vector3f goal_norm = goal_dir / (goal_dist + 1e-5f);

    const float weight = 10.0f;
    const Eigen::Vector3f dir_des = 0.1f * vel_norm + weight * goal_norm;
    const float yaw_temp = std::atan2(dir_des.y(), dir_des.x());
    const float max_yaw_change = max_yaw_dot * dt;

    float out_yaw = last_yaw;
    float out_dot = 0.0f;
    const float delta = yaw_temp - last_yaw;
    if (delta > kPi) {
        if (delta - 2.0f * kPi < -max_yaw_change) {
            out_yaw = last_yaw - max_yaw_change;
            if (out_yaw < -kPi) out_yaw += 2.0f * kPi;
            out_dot = -max_yaw_dot;
        } else {
            out_yaw = yaw_temp;
            out_dot = (yaw_temp - last_yaw) > kPi
                          ? -max_yaw_dot
                          : (yaw_temp - last_yaw) / dt;
        }
    } else if (delta < -kPi) {
        if (delta + 2.0f * kPi > max_yaw_change) {
            out_yaw = last_yaw + max_yaw_change;
            if (out_yaw > kPi) out_yaw -= 2.0f * kPi;
            out_dot = max_yaw_dot;
        } else {
            out_yaw = yaw_temp;
            out_dot = (yaw_temp - last_yaw) < -kPi
                          ? max_yaw_dot
                          : (yaw_temp - last_yaw) / dt;
        }
    } else if (delta < -max_yaw_change) {
        out_yaw = last_yaw - max_yaw_change;
        if (out_yaw < -kPi) out_yaw += 2.0f * kPi;
        out_dot = -max_yaw_dot;
    } else if (delta > max_yaw_change) {
        out_yaw = last_yaw + max_yaw_change;
        if (out_yaw > kPi) out_yaw -= 2.0f * kPi;
        out_dot = max_yaw_dot;
    } else {
        out_yaw = yaw_temp;
        const float wrapped = WrapAngle(out_yaw - last_yaw);
        out_dot = wrapped / dt;
    }
    if (yaw != nullptr) *yaw = out_yaw;
    if (yaw_dot != nullptr) *yaw_dot = out_dot;
}

Eigen::Matrix<float, 9, 1> PredToEndstate(const Lattice& lattice,
                                         const float* prediction,
                                         int lattice_id, float vel_max,
                                         float acc_max) {
    const float delta_yaw = prediction[0] * lattice.yaw_diff();
    const float delta_pitch = prediction[1] * lattice.pitch_diff();
    const float radio = (prediction[2] + 1.0f) * lattice.radio_range();
    const float yaw = lattice.yaw(lattice_id) + delta_yaw;
    const float pitch = lattice.pitch(lattice_id) + delta_pitch;

    Eigen::Matrix<float, 9, 1> endstate;
    endstate[0] = std::cos(pitch) * std::cos(yaw) * radio;
    endstate[1] = std::cos(pitch) * std::sin(yaw) * radio;
    endstate[2] = std::sin(pitch) * radio;
    const Eigen::Vector3f velocity =
        lattice.rotation(lattice_id) *
        Eigen::Vector3f(prediction[3] * vel_max, prediction[4] * vel_max,
                        prediction[5] * vel_max);
    const Eigen::Vector3f acceleration =
        lattice.rotation(lattice_id) *
        Eigen::Vector3f(prediction[6] * acc_max, prediction[7] * acc_max,
                        prediction[8] * acc_max);
    endstate.segment<3>(3) = velocity;
    endstate.segment<3>(6) = acceleration;
    return endstate;
}

}  // namespace uast
}  // namespace perception
}  // namespace autonomy
