// Copyright 2026 The Openbot Authors
#include "automanip/motion/servo/damped_least_squares.hpp"

#include "gtest/gtest.h"

namespace automanip {
namespace servo {
namespace {

TEST(DampedLeastSquares, CoupledColumnsSatisfyRegularizedNormalEquations) {
  Eigen::MatrixXd j(2, 3);
  j << 1, 1, 0, 0, 1, 1;
  Eigen::Vector2d twist(1, -2);
  Eigen::VectorXd velocity;
  ASSERT_TRUE(SolveDampedLeastSquares(j, twist, 0.1, 1e-4, &velocity));
  EXPECT_LT((j.transpose() * (j * velocity - twist) + 0.01 * velocity).norm(),
            1e-12);
}

TEST(DampedLeastSquares, DependentNonzeroRowsHaltBeforeMotion) {
  Eigen::Matrix2d j;
  j << 1, 2, 2, 4;
  Eigen::VectorXd velocity;
  EXPECT_FALSE(SolveDampedLeastSquares(j, Eigen::Vector2d::Ones(), 0.1, 1e-4,
                                       &velocity));
  EXPECT_EQ(velocity.size(), 0);
}

TEST(DampedLeastSquares, ScalesVelocityNearSingularity) {
  Eigen::Matrix2d j = Eigen::Matrix2d::Identity();
  j(1, 1) = 0.005;
  Eigen::VectorXd velocity;
  ASSERT_TRUE(SolveDampedLeastSquares(j, Eigen::Vector2d::UnitX(), 0, 0.001,
                                      &velocity));
  EXPECT_NEAR(velocity[0], 0.5, 1e-12);
  EXPECT_FALSE(
      SolveDampedLeastSquares(j, Eigen::Vector2d::UnitX(), 0, 0.01, &velocity));
}

}  // namespace
}  // namespace servo
}  // namespace automanip
