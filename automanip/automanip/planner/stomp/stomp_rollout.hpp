// Copyright 2026 The Openbot Authors
#pragma once

#include <automsgs/msgs/trajectory_msgs/joint_trajectory.pb.h>

#include <Eigen/Core>
#include <vector>

#include "automanip/pipeline/motion_plan_request.hpp"
#include "automanip/planner/stomp/stomp_params.hpp"

namespace automanip {
namespace planner {
namespace stomp {

using Path = automsgs::msgs::trajectory_msgs::JointTrajectory;

struct Rollout {
  Path path;
  Eigen::VectorXd costs;
  // Shared state penalty plus only this dimension's control effort.
  Eigen::MatrixXd joint_costs{};
};

/** @brief Factor of normalized inverse acceleration energy for Gaussian noise.
 * @return Empty matrix for fewer than three steps or a failed factorization.
 */
Eigen::MatrixXd NoiseTransform(int steps);

/** @brief Project updates using the inverse padded acceleration cost.
 * @return Column-normalized matrix or an empty matrix on failure.
 */
Eigen::MatrixXd SmoothingMatrix(int steps);

/** @brief Spread each contiguous penalty window without losing its total cost.
 * @param[in] penalties Nonnegative penalties for one violation type.
 * @return Gaussian contributions accumulated over the available timesteps.
 */
Eigen::VectorXd SpreadPenalties(const Eigen::VectorXd& penalties);

/** @brief Combine smoothed collision and constraint costs with local effort. */
Eigen::VectorXd LocalCosts(const MotionPlanRequest& request, const Path& path,
                           const StompParams& params,
                           Eigen::MatrixXd* joint_costs = nullptr);

/** @brief Compute a weighted displacement for each interior timestep and joint.
 * @param[in] reference Current trajectory, including fixed endpoints.
 * @param[in] rollouts Clamped paths with the same dimensions as reference.
 * @param[in] sensitivity Exponential cost sensitivity.
 * @return Timestep by joint matrix with zero endpoint updates.
 */
Eigen::MatrixXd WeightedUpdate(const Path& reference,
                               const std::vector<Rollout>& rollouts,
                               double sensitivity);

/** @brief Retain at most max_rollouts - num_rollouts complete paths. */
void RetainHistory(const StompParams& params, std::vector<Rollout>* rollouts);

}  // namespace stomp
}  // namespace planner
}  // namespace automanip
