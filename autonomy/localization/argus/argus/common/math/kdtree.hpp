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
 * @file kdtree.hpp
 * @brief 3D nearest-neighbor index with a KD-tree-style front end (PCL-free).
 */

#ifndef ARGUS_COMMON_KDTREE_HPP_
#define ARGUS_COMMON_KDTREE_HPP_

#include <Eigen/Core>
#include <algorithm>
#include <cstdint>
#include <limits>
#include <numeric>
#include <vector>

namespace argus {
namespace math {

/**
 * @brief Exact 3D nearest-neighbor lookup with a balanced spatial index.
 * Single-neighbor searches use the spatial partitions. Requests for multiple
 * neighbors keep the existing distance ordering, including its tie behavior.
 */
class KdTree {
 public:
  void SetInput(const std::vector<Eigen::Vector3d>& points) {
    points_ = points;
    ordering_.clear();
    axes_.clear();
    if (points_.size() < kSmallCloud ||
        !std::all_of(points_.begin(), points_.end(), [](const auto& point) {
          return point.allFinite();
        })) {
      return;
    }
    ordering_.resize(points_.size());
    std::iota(ordering_.begin(), ordering_.end(), 0);
    axes_.resize(points_.size());
    Partition(0, ordering_.size());
  }

  /** @brief Return nearest points' original indices and squared distances. */
  int NearestKSearch(const Eigen::Vector3d& query, int k,
                     std::vector<int>* indices,
                     std::vector<float>* squared_distances) const {
    if (indices == nullptr || squared_distances == nullptr || points_.empty() ||
        k <= 0) {
      return 0;
    }
    indices->clear();
    squared_distances->clear();
    const std::size_t count =
        std::min(static_cast<std::size_t>(k), points_.size());
    if (count != 1 || ordering_.empty() || !query.allFinite()) {
      return SearchLinear(query, count, indices, squared_distances);
    }

    Hit best{std::numeric_limits<float>::infinity(),
             std::numeric_limits<int>::max()};
    FindClosest(0, ordering_.size(), query, &best);
    indices->push_back(best.index);
    squared_distances->push_back(best.distance);
    return 1;
  }

 private:
  struct Hit {
    float distance;
    int index;
  };
  static constexpr std::size_t kSmallCloud = 24;
  static bool ByDistance(const Hit& lhs, const Hit& rhs) {
    return lhs.distance < rhs.distance;
  }

  float DistanceSquared(const Eigen::Vector3d& query, int index) const {
    return static_cast<float>((points_[index] - query).squaredNorm());
  }

  void Partition(std::size_t begin, std::size_t end) {
    if (begin == end) return;
    Eigen::Vector3d low = points_[ordering_[begin]];
    Eigen::Vector3d high = low;
    for (std::size_t i = begin + 1; i < end; ++i) {
      low = low.cwiseMin(points_[ordering_[i]]);
      high = high.cwiseMax(points_[ordering_[i]]);
    }
    Eigen::Index axis = 0;
    (high - low).maxCoeff(&axis);
    const std::size_t mid = begin + (end - begin) / 2;
    std::nth_element(ordering_.begin() + begin, ordering_.begin() + mid,
                     ordering_.begin() + end, [&](int lhs, int rhs) {
      const double a = points_[lhs][axis];
      const double b = points_[rhs][axis];
      return a < b || (a == b && lhs < rhs);
    });
    axes_[mid] = static_cast<std::uint8_t>(axis);
    Partition(begin, mid);
    Partition(mid + 1, end);
  }

  void FindClosest(std::size_t begin, std::size_t end,
                   const Eigen::Vector3d& query, Hit* best) const {
    if (begin == end) return;
    const std::size_t mid = begin + (end - begin) / 2;
    const int index = ordering_[mid];
    const float distance = DistanceSquared(query, index);
    // The old single-neighbor lookup retained the first input in a float tie.
    if (distance < best->distance ||
        (distance == best->distance && index < best->index)) {
      *best = {distance, index};
    }
    const auto axis = axes_[mid];
    const double delta = query[axis] - points_[index][axis];
    if (delta < 0.0) {
      FindClosest(begin, mid, query, best);
      if (static_cast<float>(delta * delta) <= best->distance) {
        FindClosest(mid + 1, end, query, best);
      }
    } else {
      FindClosest(mid + 1, end, query, best);
      if (static_cast<float>(delta * delta) <= best->distance) {
        FindClosest(begin, mid, query, best);
      }
    }
  }

  template <typename Iterator>
  static void Append(Iterator begin, Iterator end,
                     std::vector<int>* indices,
                     std::vector<float>* squared_distances) {
    for (; begin != end; ++begin) {
      indices->push_back(begin->index);
      squared_distances->push_back(begin->distance);
    }
  }

  int SearchLinear(const Eigen::Vector3d& query, std::size_t count,
                   std::vector<int>* indices,
                   std::vector<float>* squared_distances) const {
    std::vector<Hit> hits;
    hits.reserve(points_.size());
    for (std::size_t i = 0; i < points_.size(); ++i) {
      const int index = static_cast<int>(i);
      hits.push_back({DistanceSquared(query, index), index});
    }
    std::partial_sort(hits.begin(), hits.begin() + count, hits.end(), ByDistance);
    Append(hits.begin(), hits.begin() + count, indices, squared_distances);
    return static_cast<int>(count);
  }

  std::vector<Eigen::Vector3d> points_;
  std::vector<int> ordering_;
  std::vector<std::uint8_t> axes_;
};

}  // namespace math
}  // namespace argus

#endif  // ARGUS_COMMON_KDTREE_HPP_
