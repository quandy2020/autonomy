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

#ifndef AUTONOMY_PERCEPTION_UAST_TARGET_FILTER_HPP_
#define AUTONOMY_PERCEPTION_UAST_TARGET_FILTER_HPP_

#include <Eigen/Core>

namespace autonomy {
namespace perception {
namespace uast {

// Constant-velocity Kalman filter for the 3D guidance point, following
// Section 3.4 of the UAST paper: state [p_world, v_world], measurement p_world,
// innovation gating so an unreliable detection falls back to the prediction.
class TargetFilter {
public:
    void Reset(const Eigen::Vector3f& position);
    void Predict(float dt);

    // Returns false when the Mahalanobis innovation exceeds the gate; the
    // caller should keep the predicted state in that case.
    bool Update(const Eigen::Vector3f& measurement, float gate);

    bool initialized() const { return initialized_; }
    const Eigen::Vector3f position() const { return state_.head<3>(); }
    const Eigen::Vector3f velocity() const { return state_.tail<3>(); }

private:
    bool initialized_ = false;
    Eigen::Matrix<float, 6, 1> state_ = Eigen::Matrix<float, 6, 1>::Zero();
    Eigen::Matrix<float, 6, 6> covariance_ =
        Eigen::Matrix<float, 6, 6>::Identity();
};

}  // namespace uast
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_UAST_TARGET_FILTER_HPP_
