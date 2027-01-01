/*
 * Copyright 2025 The Openbot Authors (duyongquan)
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
 * @file path_validation_test.cpp
 * @brief Strict path checks across sparse samples and changing costmaps.
 */
#include "autonomy/planning/common/path_validation.hpp"

#include <algorithm>
#include <initializer_list>
#include <stdexcept>

namespace {
using Path = automsgs::msgs::nav_msgs::Path;
using Reply = automsgs::srvs::IsPathValid_Response;

void Require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

void Append(Path& path, double x, double y) {
  auto* point = path.add_poses()->mutable_pose()->mutable_position();
  point->set_x(x);
  point->set_y(y);
}

void ExpectBlocked(const Reply& reply, std::initializer_list<int> expected) {
  const auto& actual = reply.invalid_pose_indices();
  Require(reply.strict_validation_performed() &&
              std::equal(actual.begin(), actual.end(), expected.begin(),
                         expected.end()),
          "Blocked indices must be ordered, unique and in original path "
          "coordinates");
}
}  // namespace

int main() {
  using autonomy::planning::common::ValidateGridPath;
  autonomy::map::costmap_2d::Costmap2D grid(9, 4, 0.5, -1.0, 2.0, 0);
  const auto free_cell = [&](int x, int y) { return grid.getCost(x, y) == 0; };
  Path path;
  for (double x : {-0.75, 0.25, 1.25, 2.25, 3.25}) Append(path, x, 2.25);
  Reply reply;
  grid.setCost(1, 0, 254);
  grid.setCost(3, 0, 254);
  grid.setCost(7, 0, 254);
  Require(!ValidateGridPath(path, 0, true, grid, free_cell, reply),
          "Free sampled poses must not hide one-cell obstacles");
  ExpectBlocked(reply, {0, 1, 2, 3, 4});
  Require(!ValidateGridPath(path, 1, false, grid, free_cell, reply),
          "An active suffix must stop at its first blocked arrival");
  ExpectBlocked(reply, {2});
  grid.setCost(7, 0, 0);
  Require(ValidateGridPath(path, 2, false, grid, free_cell, reply),
          "Cleared obstacles and completed segments must not block the suffix");
  ExpectBlocked(reply, {});

  Path diagonal;
  Append(diagonal, -0.75, 2.25);
  Append(diagonal, -0.25, 2.75);
  Require(!ValidateGridPath(diagonal, 0, true, grid, free_cell, reply),
          "A diagonal may not cut an occupied corner");
  ExpectBlocked(reply, {0, 1});
  grid.setCost(1, 0, 0);
  Require(ValidateGridPath(diagonal, 0, true, grid, free_cell, reply),
          "The next query must observe the changed grid");
  ExpectBlocked(reply, {});
  Append(diagonal, 3.5, 2.75);
  Require(!ValidateGridPath(diagonal, 0, true, grid, free_cell, reply),
          "The upper map boundary is outside the grid");
  ExpectBlocked(reply, {1, 2});
  return 0;
}
