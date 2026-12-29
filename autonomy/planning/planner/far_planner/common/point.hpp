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
 * @file point.hpp
 * @brief Point3D used by FAR geometry, clouds, and graph nodes.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_POINT_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_POINT_HPP_

#include <cmath>
#include <cstddef>
#include <functional>
#include <iosfwd>
#include <string>

#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "autonomy/common/math/math.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::Point3D
 * @brief XYZ point with optional intensity.
 *
 * Accessors follow protobuf style (`x()`, `set_x()`). Methods are PascalCase.
 * Squared norms avoid a square root on range tests.
 */
class Point3D {
public:
    // Geometric zero used by equality and normalization.
    static constexpr float kEpsilon = 1e-7f;

    class Hash {
    public:
        /**
         * @brief Hash xyz; intensity is ignored.
         * @param[in] point Point to hash.
         * @return Combined hash of x, y, and z.
         */
        std::size_t operator()(const Point3D& point) const noexcept {
            std::size_t seed = 0;
            seed ^= std::hash<float>{}(point.x()) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
            seed ^= std::hash<float>{}(point.y()) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
            seed ^= std::hash<float>{}(point.z()) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
            return seed;
        }
    };

    class Equal {
    public:
        /**
         * @brief Compare two points with Point3D::operator==.
         * @param[in] left Left-hand point.
         * @param[in] right Right-hand point.
         * @return true when xyz match within kEpsilon.
         */
        bool operator()(const Point3D& left, const Point3D& right) const noexcept {
            return left == right;
        }
    };

    class IntensityLess {
    public:
        /**
         * @brief Order points by increasing intensity.
         * @param[in] left Left-hand point.
         * @param[in] right Right-hand point.
         * @return true when left.intensity() < right.intensity().
         */
        bool operator()(const Point3D& left, const Point3D& right) const noexcept {
            return left.intensity() < right.intensity();
        }
    };

    /**
     * @brief Construct the origin with zero intensity.
     */
    constexpr Point3D() noexcept = default;

    /**
     * @brief Construct from xyz; intensity is zero.
     * @param[in] x World-frame x.
     * @param[in] y World-frame y.
     * @param[in] z World-frame z.
     */
    constexpr Point3D(float x, float y, float z) noexcept : x_(x), y_(y), z_(z) {}

    /**
     * @brief Construct from xyz and intensity.
     * @param[in] x World-frame x.
     * @param[in] y World-frame y.
     * @param[in] z World-frame z.
     * @param[in] intensity Point intensity.
     */
    constexpr Point3D(float x, float y, float z, float intensity) noexcept
        : x_(x), y_(y), z_(z), intensity_(intensity) {}

    /**
     * @brief Construct from an Eigen float vector; intensity is zero.
     * @param[in] vector Source xyz.
     */
    Point3D(const Eigen::Vector3f& vector) noexcept
        : x_(vector.x()), y_(vector.y()), z_(vector.z()) {}

    /**
     * @brief Construct from an Eigen double vector; intensity is zero.
     * @param[in] vector Source xyz, cast to float.
     */
    Point3D(const Eigen::Vector3d& vector) noexcept
        : x_(static_cast<float>(vector.x())),
          y_(static_cast<float>(vector.y())),
          z_(static_cast<float>(vector.z())) {}

    /**
     * @brief Construct from a PCL PointXYZI.
     * @param[in] point Source xyz and intensity.
     */
    Point3D(const pcl::PointXYZI& point) noexcept
        : x_(point.x), y_(point.y), z_(point.z), intensity_(point.intensity) {}

    /**
     * @brief World-frame x.
     * @return x coordinate.
     */
    float x() const noexcept { return x_; }

    /**
     * @brief World-frame y.
     * @return y coordinate.
     */
    float y() const noexcept { return y_; }

    /**
     * @brief World-frame z.
     * @return z coordinate.
     */
    float z() const noexcept { return z_; }

    /**
     * @brief Point intensity.
     * @return Intensity value.
     */
    float intensity() const noexcept { return intensity_; }

    /**
     * @brief Set world-frame x.
     * @param[in] x New x coordinate.
     */
    void set_x(float x) noexcept { x_ = x; }

    /**
     * @brief Set world-frame y.
     * @param[in] y New y coordinate.
     */
    void set_y(float y) noexcept { y_ = y; }

    /**
     * @brief Set world-frame z.
     * @param[in] z New z coordinate.
     */
    void set_z(float z) noexcept { z_ = z; }

    /**
     * @brief Set point intensity.
     * @param[in] intensity New intensity.
     */
    void set_intensity(float intensity) noexcept { intensity_ = intensity; }

    /**
     * @brief True when xyz match within kEpsilon; intensity is ignored.
     * @param[in] point Point to compare.
     * @return true when the points are equal.
     */
    bool operator==(const Point3D& point) const noexcept {
        return std::fabs(x_ - point.x_) < kEpsilon &&
               std::fabs(y_ - point.y_) < kEpsilon &&
               std::fabs(z_ - point.z_) < kEpsilon;
    }

    /**
     * @brief True when any xyz coordinate differs by more than kEpsilon.
     * @param[in] point Point to compare.
     * @return true when the points are not equal.
     */
    bool operator!=(const Point3D& point) const noexcept {
        return std::fabs(x_ - point.x_) > kEpsilon ||
               std::fabs(y_ - point.y_) > kEpsilon ||
               std::fabs(z_ - point.z_) > kEpsilon;
    }

    /**
     * @brief Dot product of xyz.
     * @param[in] point Right-hand point.
     * @return x*x' + y*y' + z*z'.
     */
    float operator*(const Point3D& point) const noexcept {
        return x_ * point.x_ + y_ * point.y_ + z_ * point.z_;
    }

    /**
     * @brief Scale xyz; intensity is not copied.
     * @param[in] factor Scale factor.
     * @return Scaled point.
     */
    Point3D operator*(float factor) const noexcept {
        return Point3D(x_ * factor, y_ * factor, z_ * factor);
    }

    /**
     * @brief Divide xyz by `factor`; intensity is not copied.
     * @param[in] factor Divisor.
     * @return Scaled point.
     */
    Point3D operator/(float factor) const noexcept {
        return Point3D(x_ / factor, y_ / factor, z_ / factor);
    }

    /**
     * @brief Add xyz; intensity is not copied.
     * @param[in] point Right-hand point.
     * @return Sum of xyz.
     */
    Point3D operator+(const Point3D& point) const noexcept {
        return Point3D(x_ + point.x_, y_ + point.y_, z_ + point.z_);
    }

    /**
     * @brief Subtract xyz; intensity is not copied.
     * @param[in] point Right-hand point.
     * @return Difference of xyz.
     */
    Point3D operator-(const Point3D& point) const noexcept {
        return Point3D(x_ - point.x_, y_ - point.y_, z_ - point.z_);
    }

    /**
     * @brief Subtract a PCL point from xyz; intensity is not copied.
     * @param[in] point Right-hand PCL point.
     * @return Difference of xyz.
     */
    Point3D operator-(const pcl::PointXYZI& point) const noexcept {
        return Point3D(x_ - point.x, y_ - point.y, z_ - point.z);
    }

    /**
     * @brief Negate xyz; intensity is not copied.
     * @return Negated point.
     */
    Point3D operator-() const noexcept { return Point3D(-x_, -y_, -z_); }

    /**
     * @brief Squared Euclidean length of xyz.
     * @return x^2 + y^2 + z^2.
     */
    float SquaredNorm() const noexcept { return x_ * x_ + y_ * y_ + z_ * z_; }

    /**
     * @brief Squared planar length of xy.
     * @return x^2 + y^2.
     */
    float SquaredPlanarNorm() const noexcept { return x_ * x_ + y_ * y_; }

    /**
     * @brief Euclidean length of xyz.
     * @return sqrt(SquaredNorm()).
     */
    float Norm() const noexcept { return std::sqrt(SquaredNorm()); }

    /**
     * @brief Planar length of xy.
     * @return sqrt(SquaredPlanarNorm()).
     */
    float PlanarNorm() const noexcept { return std::sqrt(SquaredPlanarNorm()); }

    /**
     * @brief Unit vector of xyz, or the origin when the length is near zero.
     * @return Normalized point with intensity 0.
     */
    Point3D Normalize() const noexcept {
        const float squared_norm = SquaredNorm();
        if (squared_norm > kEpsilon * kEpsilon) {
            const float inverse_length = 1.f / std::sqrt(squared_norm);
            return Point3D(x_ * inverse_length, y_ * inverse_length, z_ * inverse_length);
        }
        return Point3D();
    }

    /**
     * @brief Unit vector of xy with z = 0, or the origin when the length is near zero.
     * @return Normalized planar point with intensity 0.
     */
    Point3D NormalizePlanar() const noexcept {
        const float squared_norm = SquaredPlanarNorm();
        if (squared_norm > kEpsilon * kEpsilon) {
            const float inverse_length = 1.f / std::sqrt(squared_norm);
            return Point3D(x_ * inverse_length, y_ * inverse_length, 0.f);
        }
        return Point3D();
    }

    /**
     * @brief Cosine of the 3D angle, clamped to [-1, 1].
     * @param[in] point Right-hand point.
     * @return Cosine, or 0 when either length is near zero.
     */
    float NormalizedDot(const Point3D& point) const noexcept {
        const float left = SquaredNorm();
        const float right = point.SquaredNorm();
        if (left < kEpsilon * kEpsilon || right < kEpsilon * kEpsilon) {
            return 0.f;
        }
        const float dot_value = (*this * point) / std::sqrt(left * right);
        return autonomy::common::Clamp(dot_value, -1.f, 1.f);
    }

    /**
     * @brief Cosine of the planar angle, clamped to [-1, 1].
     * @param[in] point Right-hand point.
     * @return Cosine, or 0 when either planar length is near zero.
     */
    float PlanarNormalizedDot(const Point3D& point) const noexcept {
        const float left = SquaredPlanarNorm();
        const float right = point.SquaredPlanarNorm();
        if (left < kEpsilon * kEpsilon || right < kEpsilon * kEpsilon) {
            return 0.f;
        }
        const float dot_value = (x_ * point.x_ + y_ * point.y_) / std::sqrt(left * right);
        return autonomy::common::Clamp(dot_value, -1.f, 1.f);
    }

    /**
     * @brief Format xyz for logs.
     * @return String of the form "x = ...; y = ...; z = ... ".
     */
    std::string ToString() const;

    friend std::ostream& operator<<(std::ostream& stream, const Point3D& point);

    /**
     * @brief Read x from Point3D, PCL, or OpenCV points.
     * @tparam Point Type that exposes x() or .x.
     * @param[in] point Source point.
     * @return x as float.
     */
    template <typename Point>
    static float CoordinateX(const Point& point) noexcept {
        if constexpr (requires { point.x(); }) {
            return static_cast<float>(point.x());
        } else {
            return static_cast<float>(point.x);
        }
    }

    /**
     * @brief Read y from Point3D, PCL, or OpenCV points.
     * @tparam Point Type that exposes y() or .y.
     * @param[in] point Source point.
     * @return y as float.
     */
    template <typename Point>
    static float CoordinateY(const Point& point) noexcept {
        if constexpr (requires { point.y(); }) {
            return static_cast<float>(point.y());
        } else {
            return static_cast<float>(point.y);
        }
    }

    /**
     * @brief Read z from Point3D, PCL, or OpenCV points.
     * @tparam Point Type that exposes z() or .z.
     * @param[in] point Source point.
     * @return z as float.
     */
    template <typename Point>
    static float CoordinateZ(const Point& point) noexcept {
        if constexpr (requires { point.z(); }) {
            return static_cast<float>(point.z());
        } else {
            return static_cast<float>(point.z);
        }
    }

    /**
     * @brief Write x on Point3D, PCL, or OpenCV points.
     * @tparam Point Type that exposes set_x() or .x.
     * @param[in,out] point Point to update.
     * @param[in] x New x coordinate.
     */
    template <typename Point>
    static void SetCoordinateX(Point& point, float x) noexcept {
        if constexpr (requires { point.set_x(x); }) {
            point.set_x(x);
        } else {
            point.x = x;
        }
    }

    /**
     * @brief Write y on Point3D, PCL, or OpenCV points.
     * @tparam Point Type that exposes set_y() or .y.
     * @param[in,out] point Point to update.
     * @param[in] y New y coordinate.
     */
    template <typename Point>
    static void SetCoordinateY(Point& point, float y) noexcept {
        if constexpr (requires { point.set_y(y); }) {
            point.set_y(y);
        } else {
            point.y = y;
        }
    }

    /**
     * @brief Write z on Point3D, PCL, or OpenCV points.
     * @tparam Point Type that exposes set_z() or .z.
     * @param[in,out] point Point to update.
     * @param[in] z New z coordinate.
     */
    template <typename Point>
    static void SetCoordinateZ(Point& point, float z) noexcept {
        if constexpr (requires { point.set_z(z); }) {
            point.set_z(z);
        } else {
            point.z = z;
        }
    }

private:
    // World-frame x.
    float x_ = 0.f;
    // World-frame y.
    float y_ = 0.f;
    // World-frame z.
    float z_ = 0.f;
    // Point intensity; default 0.
    float intensity_ = 0.f;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_POINT_HPP_
