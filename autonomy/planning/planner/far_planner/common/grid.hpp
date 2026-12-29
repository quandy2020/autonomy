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
 * @file grid.hpp
 * @brief 3D grid used by FAR map, scan, and terrain modules.
 *
 * Method bodies stay in this header because Grid is a class template.
 * grid.cpp emits explicit instantiations for the cell types FAR uses.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_GRID_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_GRID_HPP_

#include <cfloat>
#include <vector>
#include <Eigen/Core>
#include <algorithm>

#include "autonomy/common/math/math.hpp"


namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::Grid
 * @brief Dense 3D lattice of cells with origin, resolution, and index maps.
 *
 * Cells are stored in x-major order. `dimension_` limits range tests and
 * coordinate conversions to 2 or 3 axes; unused axes keep size 1.
 *
 * @tparam CellType Value stored in each cell.
 */
template <typename CellType>
class Grid
{
public:
  /**
   * @brief Allocate a filled grid and cache the linear-to-subscript table.
   * @param[in] size Cell counts along x, y, and z.
   * @param[in] init_value Value written into every cell.
   * @param[in] origin World position of the grid corner.
   * @param[in] resolution Cell size along x, y, and z.
   * @param[in] dimension Axes used by range tests and conversions (2 or 3).
   */
  explicit Grid(const Eigen::Vector3i& size, CellType init_value,
                const Eigen::Vector3d& origin = Eigen::Vector3d(0, 0, 0),
                const Eigen::Vector3d& resolution = Eigen::Vector3d(1, 1, 1),
                int dimension = 3)
  {
    origin_ = origin;
    size_ = size;
    resolution_ = resolution;
    dimension_ = dimension;

    for (int axis = 0; axis < dimension_; axis++)
    {
      inverse_resolution_(axis) = 1.0 / resolution_(axis);
    }
    cell_number_ = size_.x() * size_.y() * size_.z();
    cells_.resize(cell_number_);
    subscripts_.resize(cell_number_);
    for (int index = 0; index < cell_number_; index++)
    {
      cells_[index] = init_value;
      subscripts_[index] = ComputeSubscriptFromIndex(index);
    }
  }

  /**
   * @brief Destroy the grid and release cell storage.
   */
  virtual ~Grid() = default;

  /**
   * @brief Number of allocated cells.
   * @return Product of the three size components.
   */
  int GetCellNumber() const
  {
    return cell_number_;
  }

  /**
   * @brief Cell counts along x, y, and z.
   * @return Grid size in cells.
   */
  Eigen::Vector3i GetSize() const
  {
    return size_;
  }

  /**
   * @brief World position of the grid corner.
   * @return Origin used by position conversions.
   */
  Eigen::Vector3d GetOrigin() const
  {
    return origin_;
  }

  /**
   * @brief Move the grid corner without reallocating cells.
   * @param[in] origin New world origin.
   */
  void SetOrigin(const Eigen::Vector3d& origin)
  {
    origin_ = origin;
  }

  /**
   * @brief Overwrite every cell with `init_value`.
   * @param[in] init_value Fill value.
   */
  void ReinitializeGrid(const CellType& init_value)
  {
    std::fill(cells_.begin(), cells_.end(), init_value);
  }

  /**
   * @brief Update cell size and refresh the inverse resolution.
   * @param[in] resolution New cell size along x, y, and z.
   */
  void SetResolution(const Eigen::Vector3d& resolution)
  {
    resolution_ = resolution;
    for (int axis = 0; axis < dimension_; axis++)
    {
      inverse_resolution_(axis) = 1.0 / resolution(axis);
    }
  }

  /**
   * @brief Cell size along x, y, and z.
   * @return Current resolution.
   */
  Eigen::Vector3d GetResolution() const
  {
    return resolution_;
  }

  /**
   * @brief Reciprocal of the cell size, used by PositionToSubscript.
   * @return Inverse resolution.
   */
  Eigen::Vector3d GetInverseResolution() const
  {
    return inverse_resolution_;
  }

  /**
   * @brief True if `(x, y, z)` lies inside the grid.
   * @param[in] x Cell subscript along x.
   * @param[in] y Cell subscript along y.
   * @param[in] z Cell subscript along z.
   * @return true when the subscript is in range.
   */
  bool InRange(int x, int y, int z) const
  {
    return InRange(Eigen::Vector3i(x, y, z));
  }

  /**
   * @brief True if `subscript` lies inside the active axes.
   * @param[in] subscript Cell index along each axis.
   * @return true when every active axis is in [0, size).
   */
  bool InRange(const Eigen::Vector3i& subscript) const
  {
    bool in_range = true;
    for (int axis = 0; axis < dimension_; axis++)
    {
      in_range &= subscript(axis) >= 0 && subscript(axis) < size_(axis);
    }
    return in_range;
  }

  /**
   * @brief True if `index` addresses an allocated cell.
   * @param[in] index Linear cell index.
   * @return true when `index` is in [0, cell_number_).
   */
  bool InRange(int index) const
  {
    return index >= 0 && index < cell_number_;
  }

  /**
   * @brief Look up the cached subscript of a linear index.
   * @param[in] index Linear cell index; caller must keep it in range.
   * @return Cell subscript.
   */
  Eigen::Vector3i IndexToSubscript(int index) const
  {
    return subscripts_[index];
  }

  /**
   * @brief Convert a cell subscript to a linear index.
   * @param[in] x Cell subscript along x.
   * @param[in] y Cell subscript along y.
   * @param[in] z Cell subscript along z.
   * @return Linear index in x-major order.
   */
  int SubscriptToIndex(int x, int y, int z) const
  {
    return x + (y * size_.x()) + (z * size_.x() * size_.y());
  }

  /**
   * @brief Convert a cell subscript to a linear index.
   * @param[in] subscript Cell index along each axis.
   * @return Linear index in x-major order.
   */
  int SubscriptToIndex(const Eigen::Vector3i& subscript) const
  {
    return SubscriptToIndex(subscript.x(), subscript.y(), subscript.z());
  }

  /**
   * @brief World position of the cell center.
   * @param[in] x Cell subscript along x.
   * @param[in] y Cell subscript along y.
   * @param[in] z Cell subscript along z.
   * @return Center of the cell in the world frame.
   */
  Eigen::Vector3d SubscriptToPosition(int x, int y, int z) const
  {
    return SubscriptToPosition(Eigen::Vector3i(x, y, z));
  }

  /**
   * @brief World position of the cell center.
   * @param[in] subscript Cell index along each axis.
   * @return Center of the cell in the world frame.
   */
  Eigen::Vector3d SubscriptToPosition(const Eigen::Vector3i& subscript) const
  {
    Eigen::Vector3d position(0, 0, 0);
    for (int axis = 0; axis < dimension_; axis++)
    {
      position(axis) = origin_(axis) + subscript(axis) * resolution_(axis) +
                       resolution_(axis) / 2.0;
    }
    return position;
  }

  /**
   * @brief World position of the cell center for a linear index.
   * @param[in] index Linear cell index.
   * @return Center of the cell in the world frame.
   */
  Eigen::Vector3d IndexToPosition(int index) const
  {
    return SubscriptToPosition(IndexToSubscript(index));
  }

  /**
   * @brief Convert a world position to a cell subscript.
   * Positions more than 1e-7 below the origin map to -1 on that axis.
   * @param[in] x World x.
   * @param[in] y World y.
   * @param[in] z World z.
   * @return Cell subscript; an axis may be -1 when the point is below origin.
   */
  Eigen::Vector3i PositionToSubscript(double x, double y, double z) const
  {
    return PositionToSubscript(Eigen::Vector3d(x, y, z));
  }

  /**
   * @brief Convert a world position to a cell subscript.
   * Positions more than 1e-7 below the origin map to -1 on that axis.
   * @param[in] position World position.
   * @return Cell subscript; an axis may be -1 when the point is below origin.
   */
  Eigen::Vector3i PositionToSubscript(const Eigen::Vector3d& position) const
  {
    Eigen::Vector3i subscript(0, 0, 0);
    for (int axis = 0; axis < dimension_; axis++)
    {
      subscript(axis) = position(axis) - origin_(axis) > -1e-7
          ? static_cast<int>((position(axis) - origin_(axis)) * inverse_resolution_(axis))
          : -1;
    }
    return subscript;
  }

  /**
   * @brief Convert a world position to a linear cell index.
   * @param[in] position World position.
   * @return Linear index of the containing cell.
   */
  int PositionToIndex(const Eigen::Vector3d& position) const
  {
    return SubscriptToIndex(PositionToSubscript(position));
  }

  /**
   * @brief Mutable cell at `(x, y, z)`.
   * @param[in] x Cell subscript along x.
   * @param[in] y Cell subscript along y.
   * @param[in] z Cell subscript along z.
   * @return Reference to the cell.
   */
  CellType& GetCell(int x, int y, int z)
  {
    return GetCell(Eigen::Vector3i(x, y, z));
  }

  /**
   * @brief Mutable cell at `subscript`.
   * @param[in] subscript Cell index along each axis.
   * @return Reference to the cell.
   */
  CellType& GetCell(const Eigen::Vector3i& subscript)
  {
    int index = SubscriptToIndex(subscript);
    return cells_[index];
  }

  /**
   * @brief Mutable cell at a linear index.
   * @param[in] index Linear cell index.
   * @return Reference to the cell.
   */
  CellType& GetCell(int index)
  {
    return cells_[index];
  }

  /**
   * @brief Copy of the cell at `(x, y, z)`.
   * @param[in] x Cell subscript along x.
   * @param[in] y Cell subscript along y.
   * @param[in] z Cell subscript along z.
   * @return Cell value.
   */
  CellType GetCellValue(int x, int y, int z) const
  {
    int index = SubscriptToIndex(x, y, z);
    return cells_[index];
  }

  /**
   * @brief Copy of the cell at `subscript`.
   * @param[in] subscript Cell index along each axis.
   * @return Cell value.
   */
  CellType GetCellValue(const Eigen::Vector3i& subscript) const
  {
    return GetCellValue(subscript.x(), subscript.y(), subscript.z());
  }

  /**
   * @brief Copy of the cell at a linear index.
   * @param[in] index Linear cell index.
   * @return Cell value.
   */
  CellType GetCellValue(int index) const
  {
    return cells_[index];
  }

  /**
   * @brief Write `value` into the cell at `(x, y, z)`.
   * @param[in] x Cell subscript along x.
   * @param[in] y Cell subscript along y.
   * @param[in] z Cell subscript along z.
   * @param[in] value Value to store.
   */
  void SetCellValue(int x, int y, int z, CellType value)
  {
    int index = SubscriptToIndex(x, y, z);
    cells_[index] = value;
  }

  /**
   * @brief Write `value` into the cell at `subscript`.
   * @param[in] subscript Cell index along each axis.
   * @param[in] value Value to store.
   */
  void SetCellValue(const Eigen::Vector3i& subscript, CellType value)
  {
    SetCellValue(subscript.x(), subscript.y(), subscript.z(), value);
  }

  /**
   * @brief Write `value` into the cell at a linear index.
   * @param[in] index Linear cell index.
   * @param[in] value Value to store.
   */
  void SetCellValue(int index, const CellType& value)
  {
    cells_[index] = value;
  }

  /**
   * @brief Collect in-range cell subscripts along the segment from start to end.
   * Uses a 3D Amanatides-Woo traversal and stops at `end_subscript` or when
   * the walk leaves the grid.
   * @param[in] start_subscript First cell of the ray.
   * @param[in] end_subscript Last cell of the ray.
   * @param[out] subscripts Visited cell subscripts, including start and end
   *                        when they stay in range.
   */
  void RayTraceSubscripts(const Eigen::Vector3i& start_subscript,
                    const Eigen::Vector3i& end_subscript,
                    std::vector<Eigen::Vector3i>& subscripts)
  {
    subscripts.clear();
    const Eigen::Vector3i difference_subscript = end_subscript - start_subscript;
    const double max_distance = difference_subscript.squaredNorm();
    const int step_x = Sign(difference_subscript.x());
    const int step_y = Sign(difference_subscript.y());
    const int step_z = Sign(difference_subscript.z());
    const double delta_x = step_x == 0 ? DBL_MAX : static_cast<double>(step_x) /
                           static_cast<double>(difference_subscript.x());
    const double delta_y = step_y == 0 ? DBL_MAX : static_cast<double>(step_y) /
                           static_cast<double>(difference_subscript.y());
    const double delta_z = step_z == 0 ? DBL_MAX : static_cast<double>(step_z) /
                           static_cast<double>(difference_subscript.z());

    double next_boundary_x = step_x == 0 ? DBL_MAX
        : IntegerBound(start_subscript.x(), difference_subscript.x());
    double next_boundary_y = step_y == 0 ? DBL_MAX
        : IntegerBound(start_subscript.y(), difference_subscript.y());
    double next_boundary_z = step_z == 0 ? DBL_MAX
        : IntegerBound(start_subscript.z(), difference_subscript.z());
    double distance = 0;
    Eigen::Vector3i current_subscript = start_subscript;

    while (InRange(current_subscript)) {
      subscripts.push_back(current_subscript);
      distance = (current_subscript - start_subscript).squaredNorm();
      if (current_subscript == end_subscript || distance > max_distance)
      {
        return;
      }
      if (next_boundary_x < next_boundary_y)
      {
        if (next_boundary_x < next_boundary_z)
        {
          current_subscript.x() += step_x;
          next_boundary_x += delta_x;
        }
        else
        {
          current_subscript.z() += step_z;
          next_boundary_z += delta_z;
        }
      }
      else
      {
        if (next_boundary_y < next_boundary_z)
        {
          current_subscript.y() += step_y;
          next_boundary_y += delta_y;
        }
        else
        {
          current_subscript.z() += step_z;
          next_boundary_z += delta_z;
        }
      }
    }
  }

private:
  // World position of the grid corner.
  Eigen::Vector3d origin_;
  // Cell counts along x, y, and z.
  Eigen::Vector3i size_;
  // Cell size along x, y, and z.
  Eigen::Vector3d resolution_;
  // Reciprocal of `resolution_`, cached for PositionToSubscript.
  Eigen::Vector3d inverse_resolution_;
  // Cell storage in x-major linear order.
  std::vector<CellType> cells_;
  // Cached subscript of each linear index.
  std::vector<Eigen::Vector3i> subscripts_;
  // Number of allocated cells.
  int cell_number_;
  // Axes used by range tests and conversions (2 or 3).
  int dimension_;

  /**
   * @brief Convert a linear index to a cell subscript.
   * @param[in] index Linear cell index.
   * @return Subscript in x-major order.
   */
  Eigen::Vector3i ComputeSubscriptFromIndex(int index) const
  {
    Eigen::Vector3i subscript;
    subscript.z() = index / (size_.x() * size_.y());
    index -= (subscript.z() * size_.x() * size_.y());
    subscript.y() = index / size_.x();
    subscript.x() = index % size_.x();
    return subscript;
  }

  /**
   * @brief Sign of `value`: -1, 0, or 1.
   * @param[in] value Integer whose sign is queried.
   * @return Sign of `value`.
   */
  int Sign(const int& value)
  {
    return autonomy::common::SignOfNumber(value);
  }

  /**
   * @brief Remainder of `value` modulo `modulus` in [0, modulus).
   * @param[in] value Dividend.
   * @param[in] modulus Positive modulus.
   * @return Non-negative remainder.
   */
  double PositiveModulo(const double& value, const double& modulus)
  {
    return std::fmod(std::fmod(value, modulus) + modulus, modulus);
  }

  /**
   * @brief Smallest positive t such that `position + t * delta` is an integer.
   * Used by RayTraceSubscripts to step to the next cell boundary.
   * @param[in] position Current coordinate along one axis.
   * @param[in] delta Step along that axis; may be negative.
   * @return Parameter t to the next integer boundary.
   */
  double IntegerBound(double position, double delta)
  {
    // Find the smallest positive t such that position + t * delta is an integer.
    if (delta < 0)
    {
      return IntegerBound(-position, -delta);
    }
    position = PositiveModulo(position, 1);
    return (1 - position) / delta;
  }

};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_GRID_HPP_
