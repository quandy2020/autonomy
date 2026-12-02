/*
 * Copyright 2026 The Openbot Authors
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

/**
 * @file so3.hpp
 * @brief SO(3) Rodrigues Exp / Log and ZYX Euler helpers (FAST-LIVO2 numerics).
 * Ported from `argus/livo/include/utils/so3_math.h`. Prefer these formulas in
 * Argus / LIVO hot paths for bit-compatible propagation with the original
 * stack. Related quaternion-based helpers live in
 * `autonomy/common/math/so3.hpp`.
 */

#ifndef ARGUS_COMMON_SO3_HPP_
#define ARGUS_COMMON_SO3_HPP_

#include <algorithm>
#include <cmath>

#include "Eigen/Core"
#include "Eigen/Geometry"

namespace argus {
namespace math {

/**
 * @brief Comma-init list for `Matrix3 << SkewSymmetricList(v)`.
 * Expands to nine scalars: 0, -z, y, z, 0, -x, -y, x, 0.
 */
#define ARGUS_SKEW_SYM_LIST(v) \
  0.0, -(v)[2], (v)[1], (v)[2], 0.0, -(v)[0], -(v)[1], (v)[0], 0.0

/** @brief Legacy alias used throughout FAST-LIVO2 call sites. */
#ifndef SKEW_SYM_MATRX
#define SKEW_SYM_MATRX(v) ARGUS_SKEW_SYM_LIST(v)
#endif

/**
 * @brief Build the skew-symmetric matrix \([v]_{\times} \in \mathfrak{so}(3)\).
 * @tparam Derived Eigen 3-vector expression type.
 * @param[in] vector 3-vector \(v\).
 * @return \(3 \times 3\) matrix such that \([v]_{\times} w = v \times w\).
 */
template <typename Derived>
Eigen::Matrix<typename Derived::Scalar, 3, 3> SkewSymmetric(
    const Eigen::MatrixBase<Derived>& vector) {
  using Scalar = typename Derived::Scalar;
  Eigen::Matrix<Scalar, 3, 3> skew;
  skew << Scalar(0), -vector(2), vector(1), vector(2), Scalar(0), -vector(0),
      -vector(1), vector(0), Scalar(0);
  return skew;
}

/**
 * @brief SO(3) exponential map (Rodrigues): \(\phi \mapsto
 * \mathrm{Exp}([\phi]_{\times})\).
 * @tparam Derived Eigen 3-vector expression type.
 * @param[in] angle Angle-axis vector (radians times unit axis). Accepts Eigen
 *                  expressions.
 * @return Rotation matrix in SO(3). Near-zero angles use a Taylor expansion.
 */
template <typename Derived>
Eigen::Matrix<typename Derived::Scalar, 3, 3> Exp(
    const Eigen::MatrixBase<Derived>& angle) {
  using T = typename Derived::Scalar;
  const Eigen::Matrix<T, 3, 1> phi = angle;
  const T squared_angle = phi.squaredNorm();
  T a, b;
  if (squared_angle < T(1e-8)) {
    // Preserve the derivative at zero. Returning Identity for tiny angles
    // discards small gyro-bias corrections while the Jacobian remains nonzero.
    a = T(1) - squared_angle / T(6) + squared_angle * squared_angle / T(120);
    b = T(0.5) - squared_angle / T(24) + squared_angle * squared_angle / T(720);
  } else {
    const T theta = std::sqrt(squared_angle);
    a = std::sin(theta) / theta;
    b = (T(1) - std::cos(theta)) / squared_angle;
  }
  const auto skew = SkewSymmetric(phi);
  return Eigen::Matrix<T, 3, 3>::Identity() + a * skew + b * skew * skew;
}

/**
 * @brief Integrated exponential map: \(\mathrm{Exp}(\omega \cdot \Delta t)\).
 * @tparam Derived Eigen 3-vector expression type for \(\omega\).
 * @tparam Ts      Scalar type of the time step.
 * @param[in] angular_velocity Body angular velocity \(\omega\) (rad/s).
 * @param[in] dt               Time step in seconds (may be negative).
 * @return Rotation matrix integrating constant \(\omega\) over \(\Delta t\).
 */
template <typename Derived, typename Ts>
Eigen::Matrix<typename Derived::Scalar, 3, 3> Exp(
    const Eigen::MatrixBase<Derived>& angular_velocity, const Ts& dt) {
  using T = typename Derived::Scalar;
  return Exp((angular_velocity * static_cast<T>(dt)).eval());
}

/**
 * @brief Exponential map from three scalar angle-axis components.
 * @tparam T Scalar type.
 * @param[in] v1 X-component of the angle-axis vector (radians).
 * @param[in] v2 Y-component of the angle-axis vector (radians).
 * @param[in] v3 Z-component of the angle-axis vector (radians).
 * @return Rotation matrix \(\mathrm{Exp}([v]_{\times})\) with
 * \(v=(v_1,v_2,v_3)\).
 */
template <typename T>
Eigen::Matrix<T, 3, 3> Exp(const T& v1, const T& v2, const T& v3) {
  return Exp(Eigen::Matrix<T, 3, 1>(v1, v2, v3));
}

/**
 * @brief SO(3) logarithm: \(R \mapsto \phi\) with
 * \(\mathrm{Exp}([\phi]_{\times}) = R\).
 * @tparam T Scalar type.
 * @param[in] rotation Rotation matrix in SO(3) (assumed orthonormal).
 * @return Angle-axis vector \(\phi\) in radians.
 */
template <typename T>
Eigen::Matrix<T, 3, 1> Log(const Eigen::Matrix<T, 3, 3>& rotation) {
  const T trace = rotation.trace();
  const T cosine = std::clamp(T(0.5) * (trace - T(1)), T(-1), T(1));
  if (cosine < T(-0.999999)) {
    // The antisymmetric part vanishes at a half turn. The quaternion keeps
    // the rotation axis well-defined as the angle approaches pi.
    const Eigen::Quaternion<T> q(rotation);
    Eigen::Matrix<T, 3, 1> axis = q.vec();
    if (q.w() < T(0)) axis = -axis;
    const T sin_half = axis.norm();
    return (T(2) * std::atan2(sin_half, std::abs(q.w())) / sin_half) * axis;
  }
  const T theta = trace > T(3) - T(1e-6) ? T(0) : std::acos(cosine);
  const Eigen::Matrix<T, 3, 1> K(rotation(2, 1) - rotation(1, 2),
                                 rotation(0, 2) - rotation(2, 0),
                                 rotation(1, 0) - rotation(0, 1));
  return (std::abs(theta) < T(0.001)) ? (T(0.5) * K)
                                      : (T(0.5) * theta / std::sin(theta) * K);
}

/**
 * @brief Extract ZYX Euler angles (roll, pitch, yaw) from a rotation matrix.
 * Uses the same convention as historical FAST-LIVO2 `RotMtoEuler`, including
 * a singularity fallback when the projected yaw sine is near zero.
 * @tparam T Scalar type.
 * @param[in] rotation Rotation matrix in SO(3).
 * @return Vector \((\mathrm{roll}, \mathrm{pitch}, \mathrm{yaw})\) in radians.
 */
template <typename T>
Eigen::Matrix<T, 3, 1> RotationMatrixToRollPitchYaw(
    const Eigen::Matrix<T, 3, 3>& rotation) {
  const T sine_yaw = std::sqrt(rotation(0, 0) * rotation(0, 0) +
                               rotation(1, 0) * rotation(1, 0));
  const bool singular = sine_yaw < T(1e-6);
  T roll;
  T pitch;
  T yaw;
  if (!singular) {
    roll = std::atan2(rotation(2, 1), rotation(2, 2));
    pitch = std::atan2(-rotation(2, 0), sine_yaw);
    yaw = std::atan2(rotation(1, 0), rotation(0, 0));
  } else {
    roll = std::atan2(-rotation(1, 2), rotation(1, 1));
    pitch = std::atan2(-rotation(2, 0), sine_yaw);
    yaw = T(0);
  }
  return Eigen::Matrix<T, 3, 1>(roll, pitch, yaw);
}

/**
 * @brief Legacy FAST-LIVO2 alias of @ref RotationMatrixToRollPitchYaw.
 * @tparam T Scalar type.
 * @param[in] rotation Rotation matrix in SO(3).
 * @return Euler angles (roll, pitch, yaw) in radians.
 */
template <typename T>
Eigen::Matrix<T, 3, 1> RotMtoEuler(const Eigen::Matrix<T, 3, 3>& rotation) {
  return RotationMatrixToRollPitchYaw(rotation);
}

}  // namespace math
}  // namespace argus

#endif  // ARGUS_COMMON_SO3_HPP_
