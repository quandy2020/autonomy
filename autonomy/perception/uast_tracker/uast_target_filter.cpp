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

#include "autonomy/perception/uast_tracker/uast_target_filter.hpp"

#include <Eigen/LU>

#include <algorithm>

namespace autonomy {
namespace perception {
namespace uast {

void TargetFilter::Reset(const Eigen::Vector3f& position) {
    state_.setZero();
    state_.head<3>() = position;
    covariance_.setIdentity();
    covariance_.block<3, 3>(0, 0) *= 1.0f;
    covariance_.block<3, 3>(3, 3) *= 4.0f;
    initialized_ = true;
}

void TargetFilter::Predict(float dt) {
    if (!initialized_ || dt <= 0.0f) {
        return;
    }
    Eigen::Matrix<float, 6, 6> transition =
        Eigen::Matrix<float, 6, 6>::Identity();
    transition.block<3, 3>(0, 3) =
        dt * Eigen::Matrix3f::Identity();
    state_ = transition * state_;

    const float dt2 = dt * dt;
    const float dt3 = dt2 * dt;
    const float dt4 = dt3 * dt;
    Eigen::Matrix<float, 6, 6> process =
        Eigen::Matrix<float, 6, 6>::Zero();
    process.block<3, 3>(0, 0) = 2.0f * dt4 * Eigen::Matrix3f::Identity();
    process.block<3, 3>(0, 3) = 2.0f * dt3 * Eigen::Matrix3f::Identity();
    process.block<3, 3>(3, 0) = 2.0f * dt3 * Eigen::Matrix3f::Identity();
    process.block<3, 3>(3, 3) = 2.0f * dt2 * Eigen::Matrix3f::Identity();
    covariance_ =
        transition * covariance_ * transition.transpose() + process;
}

bool TargetFilter::Update(const Eigen::Vector3f& measurement, float gate) {
    if (!initialized_) {
        Reset(measurement);
        return true;
    }
    const Eigen::Vector3f innovation = measurement - state_.head<3>();
    Eigen::Matrix3f innovation_cov =
        covariance_.block<3, 3>(0, 0) +
        0.25f * Eigen::Matrix3f::Identity();
    const float distance =
        innovation.transpose() * innovation_cov.inverse() * innovation;
    if (distance > gate) {
        return false;
    }
    const Eigen::Matrix<float, 6, 3> gain =
        covariance_.block<6, 3>(0, 0) * innovation_cov.inverse();
    state_ += gain * innovation;
    Eigen::Matrix<float, 6, 6> identity =
        Eigen::Matrix<float, 6, 6>::Identity();
    identity.block<3, 3>(0, 0) -= gain.topRows<3>();
    identity.block<3, 3>(3, 0) -= gain.bottomRows<3>();
    covariance_ = identity * covariance_;
    return true;
}

}  // namespace uast
}  // namespace perception
}  // namespace autonomy
