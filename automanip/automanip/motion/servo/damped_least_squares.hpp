// Copyright 2026 The Openbot Authors
#pragma once

#include <Eigen/Core>

namespace automanip {
namespace servo {

/**
 * @brief Solve the coupled Cartesian velocity task in the Jacobian's SVD basis.
 * @param[in] jacobian Spatial velocity Jacobian.
 * @param[in] twist Desired spatial velocity in the same frame.
 * @param[in] damping Nonnegative regularization coefficient.
 * @param[in] threshold Halt below this smallest singular value.
 * @param[out] velocity Joint velocities, unchanged on failure.
 * @return False for malformed inputs or a singular task.
 */
bool SolveDampedLeastSquares(const Eigen::MatrixXd& jacobian,
                             const Eigen::VectorXd& twist, double damping,
                             double threshold, Eigen::VectorXd* velocity);

}  // namespace servo
}  // namespace automanip
