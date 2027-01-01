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
 * @file headland_generator.cpp
 * @brief Native complete-coverage headland generator implementation.
 */

#include "autonomy/task/navigation/coverage/headland_generator.hpp"

#include <algorithm>
#include <numeric>
#include <optional>
#include <vector>

#include "autonomy/common/math/aabox2d.hpp"
#include "autonomy/planning/planner/fields2cover/utils/spatial_index.hpp"
#include "autonomy/task/navigation/coverage/generator_utils.hpp"
namespace autonomy::task::coverage {
double HeadlandGenerator::Width(const proto::HeadlandMode& m) const {
  const auto mode=Unknown(m.mode())?Upper(config_.headland_type):Upper(m.mode());
  if(mode!="CONSTANT")throw CoverageException("Headland mode must be CONSTANT");
  const double width=Unknown(m.mode())?config_.headland_width:(m.has_width()?m.width():2.0);
  Positive(width,"headland width");return width;
}
F2CCells HeadlandGenerator::GenerateHeadlands(const F2CCells& cells,const proto::HeadlandMode& m) const {
  const auto result=f2c::hg::ConstHL().GenerateHeadlands(cells,Width(m));
  if(result.IsEmpty()||result.Area()<1e-6)throw RequestException("Headland removed the entire field");
  return result;
}
F2CCells HeadlandGenerator::GenerateHeadlandsBetweenCells(const F2CCells& cells,
                                                          double width) const {
  Positive(width, "route_headland_width");
  constexpr double kSharedEdgeTolerance = 1e-3;
  using autonomy::common::math::AABox2d;
  using autonomy::common::math::Vec2d;
  struct Border {
    F2CLinearRing ring;
    AABox2d bounds;
  };
  std::vector<Border> borders;
  borders.reserve(cells.size());
  for (std::size_t i = 0; i < cells.size(); ++i) {
    const auto ring = cells.GetCellBorder(i);
    const auto bounds = ring.GetEnvelope();
    borders.push_back({ring, AABox2d(Vec2d(bounds.MinX, bounds.MinY),
                                     Vec2d(bounds.MaxX, bounds.MaxY))});
  }

  // Skip tree construction for small decompositions, matching the cutoff
  // used for edge indexing in FreeSpace.
  constexpr std::size_t kMinIndexedBorders = 64;
  using Index = f2c::SpatialIndex;
  std::optional<Index> index;
  std::vector<std::size_t> candidates;
  const auto query_box = [](const AABox2d& bounds, double padding) {
    return Index::Box(
        Index::Point(bounds.min_x() - padding, bounds.min_y() - padding),
        Index::Point(bounds.max_x() + padding, bounds.max_y() + padding));
  };
  if (borders.size() >= kMinIndexedBorders) {
    std::vector<Index::Entry> entries;
    entries.reserve(borders.size());
    for (std::size_t i = 0; i < borders.size(); ++i) {
      entries.emplace_back(query_box(borders[i].bounds, 0.0), i);
    }
    index.emplace(entries);
  } else {
    candidates.resize(borders.size());
    std::iota(candidates.begin(), candidates.end(), std::size_t{0});
  }

  F2CCells result;
  std::vector<unsigned char> clipped;
  for (std::size_t i = 0; i < borders.size(); ++i) {
    F2CCells part(cells.GetGeometry(i));
    const auto& border = borders[i];
    if (index) {
      candidates.clear();
      index->AnyIntersecting(query_box(border.bounds, kSharedEdgeTolerance),
                             [&](std::size_t neighbor) {
                               candidates.push_back(neighbor);
                               return false;
                             });
      // Boolean differences must follow the original clipping order.
      std::sort(candidates.begin(), candidates.end());
    }
    // A corridor depends only on the source edge and width, even if
    // several neighboring rings match the same edge within tolerance.
    clipped.assign(border.ring.size(), 0);
    for (const auto j : candidates) {
      const auto& neighbor = borders[j];
      // The box distance is a lower bound. Nearby borders still require
      // the original endpoint and midpoint checks, in clipping order.
      if (i == j ||
          border.bounds.DistanceTo(neighbor.bounds) > kSharedEdgeTolerance) {
        continue;
      }
      const auto on_border = [&](const F2CPoint& point) {
        return neighbor.ring.ClosestPointTo(point).Distance(point) <
               kSharedEdgeTolerance;
      };
      for (std::size_t edge = 0; edge + 1 < border.ring.size(); ++edge) {
        if (clipped[edge]) continue;
        const auto start = border.ring[edge];
        if (!on_border(start)) continue;
        const auto end = border.ring[edge + 1];
        if (!on_border(end) || !on_border((start + end) * 0.5)) continue;
        part =
            part.difference(F2CCells::buffer(F2CLineString(start, end), width));
        clipped[edge] = 1;
      }
    }
    for (const auto& cell : part) {
      if (cell.Area() > 1e-3) result.AddGeometry(cell);
    }
  }
  if (result.IsEmpty()) {
    throw RequestException("Inter-cell corridors removed all swath cells");
  }
  return result;
}

std::vector<F2CCells> HeadlandGenerator::GenerateHeadlandSwaths(const F2CCells& field,double width,const proto::HeadlandMode& m,int passes) const {
  Positive(width,"operation_width");
  // An explicit ring count wins: dividing the band width by the pass spacing
  // silently turned a 0.30 m band into two 0.15 m rings.
  const int count=passes>0?passes:std::max(1,static_cast<int>(std::round(Width(m)/width)));
  if(count>1024)throw RequestException("Too many headland passes");
  return f2c::hg::ConstHL().GenerateHeadlandSwaths(field,width,count,true);
}

}  // namespace autonomy::task::coverage
