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
 * @file region_labeling.cpp
 * @brief Occupancy grid labeling for room segmentation.
 */

#include <algorithm>
#include <cmath>
#include <deque>
#include <utility>

#include "autonomy/task/navigation/coverage/region_segmenter.hpp"
#include "autonomy/task/navigation/coverage/request_exception.hpp"

namespace autonomy::task::coverage {

std::vector<int> RegionSegmenter::LabelRooms(const proto::OccupancyMap& map,
                                             const MapOptions& options) {
  const int width = static_cast<int>(map.width());
  const int height = static_cast<int>(map.height());
  if (width <= 0 || height <= 0 || !std::isfinite(map.resolution()) ||
      map.resolution() <= 0.f || map.data_size() / width != height ||
      map.data_size() % width != 0) {
    throw RequestException("Map segmentation requires a full occupancy grid");
  }
  const std::size_t count =
      static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  std::vector<unsigned char> free_mask(count, 0);
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      const int value = map.data(y * width + x);
      if (value >= 0 && value < options.occupied_threshold) {
        free_mask[static_cast<std::size_t>(y * width + x)] = 1;
      }
    }
  }

  // Room seeds are found on a slightly eroded mask. Real maps carry one-cell
  // free slivers along walls and under door frames, and those slivers would
  // otherwise seed their own regions. The erosion is only used to find the
  // seeds: the regions themselves grow over the full free space below.
  std::vector<unsigned char> core_mask = free_mask;
  for (int pass = 0; pass < 2; ++pass) {
    std::vector<unsigned char> eroded = core_mask;
    for (int row = 0; row < height; ++row) {
      for (int column = 0; column < width; ++column) {
        const std::size_t index =
            static_cast<std::size_t>(row * width + column);
        if (core_mask[index] == 0) {
          continue;
        }
        const bool solid =
            row > 0 && row + 1 < height && column > 0 && column + 1 < width &&
            core_mask[index - 1] != 0 && core_mask[index + 1] != 0 &&
            core_mask[index - static_cast<std::size_t>(width)] != 0 &&
            core_mask[index + static_cast<std::size_t>(width)] != 0;
        if (!solid) {
          eroded[index] = 0;
        }
      }
    }
    core_mask.swap(eroded);
  }

  const double resolution = static_cast<double>(map.resolution());
  // Rooms linked by a doorway are one connected free-space component.
  // Eroding by half the minimum passage width pinches those passages shut
  // so each room seeds its own label.
  const int erosion =
      std::max(1, static_cast<int>(
                      std::ceil(0.5 * options.min_passage_width / resolution)));
  // Preserve row-major visitation order so ties at doorways stay deterministic.
  const auto visit_neighbors = [width, height](int index, bool diagonals,
                                               const auto& visit) {
    const int row = index / width;
    const int column = index % width;
    if (!diagonals) {
      if (row > 0) visit(index - width);
      if (column > 0) visit(index - 1);
      if (column + 1 < width) visit(index + 1);
      if (row + 1 < height) visit(index + width);
      return;
    }
    for (int y = std::max(0, row - 1); y <= std::min(height - 1, row + 1);
         ++y) {
      for (int x = std::max(0, column - 1);
           x <= std::min(width - 1, column + 1); ++x) {
        if (x != column || y != row) visit(y * width + x);
      }
    }
  };

  // Both masks use a capped eight-connected wall distance. Reuse the buffer
  // once the eroded core labels no longer need their distances.
  std::vector<int> wall_distance(count);
  const auto measure_walls = [&](const std::vector<unsigned char>& mask,
                                 int limit) {
    std::fill(wall_distance.begin(), wall_distance.end(), limit);
    if (limit == 0) return;
    std::deque<int> pending;
    for (std::size_t index = 0; index < count; ++index) {
      if (mask[index] == 0) {
        wall_distance[index] = 0;
        pending.push_back(static_cast<int>(index));
      }
    }
    while (!pending.empty()) {
      const int index = pending.front();
      pending.pop_front();
      const int candidate = wall_distance[index] + 1;
      if (candidate >= limit) continue;
      visit_neighbors(index, true, [&](int next) {
        if (wall_distance[next] <= candidate) return;
        wall_distance[next] = candidate;
        pending.push_back(next);
      });
    }
  };
  measure_walls(core_mask, erosion + 1);

  std::vector<int> labels(count, -1);
  std::deque<int> frontier;
  int label_count = 0;
  for (std::size_t index = 0; index < count; ++index) {
    if (core_mask[index] == 0 || wall_distance[index] <= erosion ||
        labels[index] >= 0) {
      continue;
    }
    // Spread one label across the whole eroded core of this room.
    labels[index] = label_count;
    std::vector<int> stack{static_cast<int>(index)};
    while (!stack.empty()) {
      const int current = stack.back();
      stack.pop_back();
      visit_neighbors(current, true, [&](int next) {
        if (!core_mask[next] || wall_distance[next] <= erosion ||
            labels[next] >= 0)
          return;
        labels[next] = label_count;
        stack.push_back(next);
      });
    }
    ++label_count;
  }
  // Narrow maps without a surviving core keep a single connected room.
  if (label_count == 0) {
    for (std::size_t index = 0; index < count; ++index) {
      if (free_mask[index] != 0) {
        labels[index] = 0;
      }
    }
    label_count = count > 0 ? 1 : 0;
  }

  // The planned path keeps the robot body clear of walls, so cells closer
  // than the robot radius to a wall are left out of every region. The
  // coverage generator would otherwise place a swath on the wall itself.
  // A zero clearance means the caller wants the complete free-space region;
  // the coverage planner will keep the robot away from walls with a headland
  // band.  A positive clearance keeps the old inset behaviour for callers
  // that do not generate a headland.
  const int clearance_cells =
      options.clearance <= 0.0
          ? 0
          : std::max(1, static_cast<int>(
                            std::ceil(options.clearance / resolution - 1e-9)));
  measure_walls(free_mask, clearance_cells);

  const auto grow_labels = [&](std::deque<int>& seeds) {
    while (!seeds.empty()) {
      const int index = seeds.front();
      seeds.pop_front();
      visit_neighbors(index, false, [&](int next) {
        if (!free_mask[next] || wall_distance[next] < clearance_cells ||
            labels[next] >= 0)
          return;
        labels[next] = labels[index];
        seeds.push_back(next);
      });
    }
  };

  // Grow every seed over the full free space, but only through cells that
  // keep the robot clear of the walls. The frontier starts on the whole
  // core, so each room regains its full extent; where two rooms meet in a
  // doorway the two labels split the passage in the middle.
  for (std::size_t index = 0; index < count; ++index) {
    if (labels[index] >= 0) {
      frontier.push_back(static_cast<int>(index));
    }
  }
  grow_labels(frontier);

  // The primary growth deliberately stops at the robot clearance so rooms
  // linked by a doorway do not merge.  Extend each label over the remaining
  // wall-adjacent strip, but only for the same short distance.  The coverage
  // planner uses this strip as a headland band; without it the strip is a
  // permanent grey hole in the visualisation.
  if (clearance_cells > 0) {
    std::deque<int> fill;
    for (std::size_t index = 0; index < count; ++index) {
      if (labels[index] >= 0) fill.push_back(static_cast<int>(index));
    }
    // Each FIFO layer adds one cell of clearance. Claiming cells on enqueue
    // preserves seed priority and avoids a second grid of distances.
    for (int depth = 0; depth < clearance_cells && !fill.empty(); ++depth) {
      for (std::size_t remaining = fill.size(); remaining > 0; --remaining) {
        const int index = fill.front();
        fill.pop_front();
        visit_neighbors(index, false, [&](int next) {
          if (!free_mask[next] || labels[next] >= 0) return;
          labels[next] = labels[index];
          fill.push_back(next);
        });
      }
    }
  }

  // A free component without a core is a narrow room or a corridor that is
  // still wide enough for the robot. Seed it at its widest cells and grow it
  // the same way, so it becomes its own region instead of being lost.
  auto seen = std::move(core_mask);
  std::fill(seen.begin(), seen.end(), 0);
  for (std::size_t seed = 0; seed < count; ++seed) {
    if (free_mask[seed] == 0 || labels[seed] >= 0 || seen[seed] != 0) {
      continue;
    }
    std::vector<int> component;
    std::deque<int> pending_component{static_cast<int>(seed)};
    seen[seed] = 1;
    while (!pending_component.empty()) {
      const int index = pending_component.front();
      pending_component.pop_front();
      component.push_back(index);
      visit_neighbors(index, false, [&](int next) {
        if (!free_mask[next] || labels[next] >= 0 || seen[next]) return;
        seen[next] = 1;
        pending_component.push_back(next);
      });
    }
    int best_distance = 0;
    for (const int index : component) {
      best_distance = std::max(best_distance,
                               wall_distance[static_cast<std::size_t>(index)]);
    }
    if (best_distance < clearance_cells) {
      continue;
    }
    const int new_label = label_count++;
    std::deque<int> fill;
    for (const int index : component) {
      if (wall_distance[static_cast<std::size_t>(index)] == best_distance) {
        labels[index] = new_label;
        fill.push_back(index);
      }
    }
    grow_labels(fill);
  }

  // Majority filtering removes the one-cell ragged edge the flood fill leaves
  // along walls.
  auto smoothed = std::move(wall_distance);
  for (int pass = 0; pass < 2; ++pass) {
    std::copy(labels.begin(), labels.end(), smoothed.begin());
    for (int row = 0; row < height; ++row) {
      for (int column = 0; column < width; ++column) {
        const std::size_t index =
            static_cast<std::size_t>(row * width + column);
        if (labels[index] < 0) {
          continue;
        }
        int counts[64] = {0};
        int total = 0;
        const auto vote = [&](int neighbor) {
          const int candidate = labels[neighbor];
          if (candidate < 0 || candidate >= 64) return;
          ++counts[candidate];
          ++total;
        };
        // Unlike flood expansion, smoothing counts the centre cell as a vote.
        vote(static_cast<int>(index));
        visit_neighbors(static_cast<int>(index), true, vote);
        int winner = labels[index];
        int best = 0;
        for (int candidate = 0; candidate < 64; ++candidate) {
          if (counts[candidate] > best) {
            best = counts[candidate];
            winner = candidate;
          }
        }
        if (best >= 5 && best * 10 >= total * 6) {
          smoothed[index] = winner;
        }
      }
    }
    labels.swap(smoothed);
  }

  // A cell pair touching only at a corner makes the boundary walk ambiguous
  // and produces diagonal jumps. Fill one of the two free corners of every
  // such 2x2 pattern so each region stays 4-connected.
  for (int pass = 0; pass < 3; ++pass) {
    bool fixed = false;
    for (int row = 0; row + 1 < height; ++row) {
      for (int column = 0; column + 1 < width; ++column) {
        const std::size_t a = static_cast<std::size_t>(row * width + column);
        const std::size_t b = a + 1;
        const std::size_t d = a + static_cast<std::size_t>(width);
        const std::size_t e = d + 1;
        if (labels[a] < 0 || labels[a] != labels[e] || labels[b] == labels[a] ||
            labels[d] == labels[a]) {
          continue;
        }
        if (free_mask[b] != 0) {
          labels[b] = labels[a];
          fixed = true;
        } else if (free_mask[d] != 0) {
          labels[d] = labels[a];
          fixed = true;
        }
      }
    }
    if (!fixed) {
      break;
    }
  }

  return labels;
}

}  // namespace autonomy::task::coverage
