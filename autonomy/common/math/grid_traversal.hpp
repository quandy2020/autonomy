/*
 * Copyright 2026 Autodriver contributors duyongquan (quandy2020@126.com)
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
 * @file grid_traversal.hpp
 * @brief Traversability checks in fractional raster coordinates.
 */
#ifndef AUTONOMY_COMMON_MATH_GRID_TRAVERSAL_HPP_
#define AUTONOMY_COMMON_MATH_GRID_TRAVERSAL_HPP_

#include <cmath>
#include <utility>

namespace autonomy::common::math {

/// Check a neighboring cell and both side cells of a diagonal step.
template <typename CellFree>
bool GridStepFree(int column, int row, int next_column, int next_row,
                  const CellFree& cell_free) {
  return cell_free(next_column, next_row) &&
         (column == next_column || row == next_row ||
          (cell_free(next_column, row) && cell_free(column, next_row)));
}

/**
 * @brief Checks the cells between two fractional grid points without
 * resampling.
 * @param[in] from Start in cell units, with the origin at the lower left
 * corner.
 * @param[in] to End in the same grid frame.
 * @param[in] width Number of columns.
 * @param[in] height Number of rows.
 * @param[in] cell_free Predicate accepting in-bounds column and row indices.
 * @return False at the first blocked cell, blocked diagonal or invalid
 * endpoint.
 */
template <typename CellFree>
bool GridSegmentFree(const std::pair<double, double>& from,
                     const std::pair<double, double>& to, int width, int height,
                     const CellFree& cell_free) {
  const auto [x, y] = from;
  const auto [end_x, end_y] = to;
  const auto inside = [width, height](double u, double v) {
    return u >= 0.0 && v >= 0.0 && u < width && v < height;
  };
  if (!inside(x, y) || !inside(end_x, end_y)) {
    return false;
  }
  int column = static_cast<int>(x);
  int row = static_cast<int>(y);
  const int goal_column = static_cast<int>(end_x);
  const int goal_row = static_cast<int>(end_y);
  if (!cell_free(column, row)) {
    return false;
  }
  const int dx = end_x > x ? 1 : -1;
  const int dy = end_y > y ? 1 : -1;
  // Compare crossing parameters by cross multiplication. Once one axis
  // reaches its goal cell, only the other axis may advance.
  while (column != goal_column || row != goal_row) {
    const double tx = std::abs(column + (dx > 0) - x) * std::abs(end_y - y);
    const double ty = std::abs(row + (dy > 0) - y) * std::abs(end_x - x);
    const bool move_x =
        column != goal_column && (row == goal_row || tx <= ty + 1e-12);
    const bool move_y =
        row != goal_row && (column == goal_column || ty <= tx + 1e-12);
    const int next_column = move_x ? column + dx : column;
    const int next_row = move_y ? row + dy : row;
    if (!GridStepFree(column, row, next_column, next_row, cell_free)) {
      return false;
    }
    column = next_column;
    row = next_row;
  }
  return true;
}

}  // namespace autonomy::common::math

#endif  // AUTONOMY_COMMON_MATH_GRID_TRAVERSAL_HPP_
