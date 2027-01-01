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
 * @file serpentine_order.cpp
 * @brief Groups and orders parallel passes without copying input geometry.
 */

#include "autonomy/task/navigation/coverage/serpentine_order.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <vector>

namespace autonomy::task::coverage {
namespace {

constexpr double kMinimumPieceLength = 0.35;
constexpr double kShortRowLength = 0.6;
constexpr double kRowTolerance = 1e-3;

/// Projection of a borrowed swath onto the common sweep axes.
struct Piece {
  double lateral;
  double along;
  double length;
  const F2CSwath* swath;
  bool reversed;

  F2CPoint Start() const {
    return reversed ? swath->EndPoint() : swath->StartPoint();
  }
  F2CPoint End() const {
    return reversed ? swath->StartPoint() : swath->EndPoint();
  }
};

/// Half-open range in the sorted piece buffer.
struct Row {
  std::size_t begin;
  std::size_t end;
  double length;
};

/** @brief Combines consecutive short rows into one centered pass per run. */
void CompactShortRows(const F2CPoint& axis, const F2CPoint& normal,
                      std::vector<Piece>& pieces, std::vector<Row>& rows,
                      std::deque<F2CSwath>& merged) {
  std::size_t output = 0;
  for (std::size_t first = 0; first < rows.size();) {
    std::size_t last = first;
    while (last < rows.size() && rows[last].length < kShortRowLength) ++last;
    if (last - first < 2) {
      rows[output++] = rows[first++];
      continue;
    }
    double lateral = 0.0;
    double from = std::numeric_limits<double>::max();
    double to = -std::numeric_limits<double>::max();
    for (std::size_t i = first; i < last; ++i) {
      lateral += pieces[rows[i].begin].lateral;
      for (std::size_t j = rows[i].begin; j < rows[i].end; ++j) {
        from = std::min(from, pieces[j].along - 0.5 * pieces[j].length);
        to = std::max(to, pieces[j].along + 0.5 * pieces[j].length);
      }
    }
    lateral /= static_cast<double>(last - first);
    const std::size_t index = rows[first].begin;
    const F2CLineString line(axis * from + normal * lateral,
                             axis * to + normal * lateral);
    merged.emplace_back(line, pieces[index].swath->GetWidth());
    pieces[index] = {lateral, 0.5 * (from + to), to - from, &merged.back(),
                     false};
    rows[output++] = {index, index + 1, to - from};
    first = last;
  }
  rows.resize(output);
}

}  // namespace

F2CSwaths OrderSerpentineRows(const F2CSwathsByCells& groups,
                              const F2CPoint& anchor) {
  const auto count = groups.SizeTotal();
  if (count == 0) return {};
  const auto& first = groups.GetSwath(0);
  const F2CPoint delta = first.EndPoint() - first.StartPoint();
  const double length = std::hypot(delta.GetX(), delta.GetY());
  if (count == 1 || length < 1e-6) {
    F2CSwaths unchanged;
    for (const auto& group : groups) unchanged.Append(group);
    return unchanged;
  }
  const F2CPoint axis(delta.GetX() / length, delta.GetY() / length);
  const F2CPoint normal(-axis.GetY(), axis.GetX());
  std::vector<Piece> pieces;
  pieces.reserve(count);
  for (const auto& group : groups) {
    for (const auto& swath : group) {
      const auto start = swath.StartPoint();
      const auto end = swath.EndPoint();
      const double span = start.Distance(end);
      if (span < kMinimumPieceLength) continue;
      const auto direction = end - start;
      const bool reversed = direction * axis < 0.0;
      const auto mid =
          reversed ? end + (start - end) * 0.5 : start + direction * 0.5;
      pieces.push_back({mid * normal, mid * axis, span, &swath, reversed});
    }
  }
  if (pieces.empty()) return {};
  // Keep tolerance out of the comparator to ensure strict weak ordering.
  std::sort(pieces.begin(), pieces.end(), [](const Piece& a, const Piece& b) {
    return a.lateral < b.lateral;
  });
  std::vector<Row> rows;
  for (std::size_t begin = 0; begin < pieces.size();) {
    std::size_t end = begin + 1;
    double total = pieces[begin].length;
    while (end < pieces.size() &&
           pieces[end].lateral - pieces[begin].lateral <= kRowTolerance) {
      total += pieces[end++].length;
    }
    std::sort(pieces.begin() + begin, pieces.begin() + end,
              [](const Piece& a, const Piece& b) { return a.along < b.along; });
    rows.push_back({begin, end, total});
    begin = end;
  }
  // Appending to a deque keeps addresses of previously merged passes stable.
  std::deque<F2CSwath> merged;
  CompactShortRows(axis, normal, pieces, rows, merged);
  const auto distance = [&](const Row& row) {
    return std::min(anchor.Distance(pieces[row.begin].Start()),
                    anchor.Distance(pieces[row.end - 1].End()));
  };
  const bool forward = distance(rows.front()) <= distance(rows.back());
  const auto& entry = forward ? rows.front() : rows.back();
  const bool reverse_first = anchor.Distance(pieces[entry.end - 1].End()) <
                             anchor.Distance(pieces[entry.begin].Start());
  F2CSwaths ordered;
  for (std::size_t i = 0; i < rows.size(); ++i) {
    const auto& row = rows[forward ? i : rows.size() - 1 - i];
    const bool reverse = reverse_first != (i % 2 == 1);
    for (std::size_t j = 0; j < row.end - row.begin; ++j) {
      const auto& piece = pieces[reverse ? row.end - 1 - j : row.begin + j];
      const auto& swath = *piece.swath;
      if (reverse != piece.reversed) {
        auto line = swath.GetPath().Clone();
        line.ReversePoints();
        ordered.Append(line, swath.GetWidth());
      } else {
        ordered.Append(swath.GetPath(), swath.GetWidth());
      }
    }
  }
  return ordered;
}

}  // namespace autonomy::task::coverage
