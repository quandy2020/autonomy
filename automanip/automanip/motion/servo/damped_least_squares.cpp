// Copyright 2026 The Openbot Authors
#include "automanip/motion/servo/damped_least_squares.hpp"

#include <Eigen/SVD>
#include <algorithm>
#include <cmath>

namespace automanip {
namespace servo {

bool SolveDampedLeastSquares(const Eigen::MatrixXd& jacobian,
                             const Eigen::VectorXd& twist, double damping,
                             double threshold, Eigen::VectorXd* velocity,
                             SingularityInfo* info) {
  if (!velocity || jacobian.size() == 0 || jacobian.rows() != twist.size() ||
      !jacobian.allFinite() || !twist.allFinite() || !std::isfinite(damping) ||
      !std::isfinite(threshold) || damping < 0 || threshold < 0) {
    return false;
  }
  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(
      jacobian, Eigen::ComputeThinU | Eigen::ComputeThinV);
  if (svd.info() != Eigen::Success ||
      svd.rank() != svd.singularValues().size()) {
    return false;
  }
  const auto sigma = svd.singularValues().array();
  const double minimum = sigma.minCoeff();
  if (minimum < threshold) return false;
  const double scale =
      threshold > 0 ? std::min(1.0, minimum / (10.0 * threshold)) : 1.0;
  const auto gains = sigma / (sigma.square() + damping * damping);
  Eigen::VectorXd result = scale * svd.matrixV() * gains.matrix().asDiagonal() *
                           svd.matrixU().transpose() * twist;
  if (!result.allFinite()) return false;
  if (info) {
    const auto last = sigma.size() - 1;
    info->condition = sigma[0] / minimum;
    const double component = svd.matrixU().col(last).dot(twist);
    info->probe_direction = svd.matrixV().col(last) * (component > 0   ? 1.0
                                                       : component < 0 ? -1.0
                                                                       : 0.0);
  }
  *velocity = result;
  return true;
}

}  // namespace servo
}  // namespace automanip
