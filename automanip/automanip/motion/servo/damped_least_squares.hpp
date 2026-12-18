// Copyright 2026 The Openbot Authors
#pragma once

#include <Eigen/Core>

namespace automanip {
namespace servo {

struct SingularityInfo {
  double condition = 0;
  // Unit joint direction for the commanded component along the weakest mode.
  Eigen::VectorXd probe_direction;
};

/**
 * @brief Solve the coupled Cartesian velocity task in the Jacobian's SVD basis.
 * @param[in] jacobian Spatial velocity Jacobian.
 * @param[in] twist Desired spatial velocity in the same frame.
 * @param[in] damping Nonnegative regularization coefficient.
 * @param[in] threshold Halt below this smallest singular value.
 * @param[out] velocity Joint velocities, unchanged on failure.
 * @param[out] info Optional conditioning and probe direction from this SVD.
 * @return False for malformed inputs or a singular task.
 */
bool SolveDampedLeastSquares(const Eigen::MatrixXd& jacobian,
                             const Eigen::VectorXd& twist, double damping,
                             double threshold, Eigen::VectorXd* velocity,
                             SingularityInfo* info = nullptr);

}  // namespace servo
}  // namespace automanip
