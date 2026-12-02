/*
 * Copyright 2026 The Openbot Authors
 */
#include "common/math/kdtree.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

namespace argus {
namespace math {
namespace {

TEST(KdTree, SingleNeighborMatchesLinearSearchOnUnevenCloud) {
  std::vector<Eigen::Vector3d> points;
  for (int i = 0; i < 450; ++i) {
    points.emplace_back((i % 37) * 0.32, (i / 37) * 0.55,
                        std::sin(i * 0.29) * 0.07);
  }
  KdTree index;
  index.SetInput(points);
  std::vector<int> found;
  std::vector<float> squared_distances;
  for (int i = 0; i <= 200; ++i) {
    const Eigen::Vector3d query(std::sin(i * 0.09) * 9.1, i * 0.06,
                                std::cos(i * 0.12));
    float best = std::numeric_limits<float>::infinity();
    int expected = -1;
    for (std::size_t j = 0; j < points.size(); ++j) {
      const float distance = static_cast<float>((points[j] - query).squaredNorm());
      if (distance < best) {
        best = distance;
        expected = static_cast<int>(j);
      }
    }
    ASSERT_EQ(index.NearestKSearch(query, 1, &found, &squared_distances), 1);
    EXPECT_EQ(found.front(), expected);
    EXPECT_FLOAT_EQ(squared_distances.front(), best);
  }
}

TEST(KdTree, SingleNeighborKeepsOriginalOrderOnEqualDistancesAndCanRebuild) {
  std::vector<Eigen::Vector3d> points{Eigen::Vector3d(-1, 0, 0),
                                      Eigen::Vector3d(1, 0, 0)};
  for (int i = 0; i < 150; ++i) {
    points.emplace_back(2.0 + i, 0.0, 0.0);
  }
  KdTree index;
  index.SetInput(points);
  std::vector<int> found;
  std::vector<float> squared_distances;
  ASSERT_EQ(index.NearestKSearch(Eigen::Vector3d::Zero(), 1, &found,
                                 &squared_distances), 1);
  EXPECT_EQ(found.front(), 0);
  EXPECT_FLOAT_EQ(squared_distances.front(), 1.0f);
  index.SetInput({Eigen::Vector3d(3, 0, 0)});
  ASSERT_EQ(index.NearestKSearch(Eigen::Vector3d::Zero(), 1, &found,
                                 &squared_distances), 1);
  EXPECT_EQ(found.front(), 0);
  EXPECT_FLOAT_EQ(squared_distances.front(), 9.0f);
}

}  // namespace
}  // namespace math
}  // namespace argus
