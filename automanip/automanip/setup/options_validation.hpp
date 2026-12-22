/*
 * Copyright 2026 The Openbot Authors
 *
 * Product conf checks before ManipulationServer::Init.
 */

#pragma once

#include <string>
#include <vector>

#include "automanip/manipulation_options.hpp"
#include "automanip/model/simple_robot_model.hpp"

namespace automanip {
namespace setup {

/** @brief Empty string if @p options can start a server with @p model. */
std::string ValidateManipulationOptions(const ManipulationOptions& options,
                                        const model::SimpleRobotModel* model);

/** @brief Human lines for URDF/SRDF bring-up (group, named poses, frames). */
std::vector<std::string> DescribeRobotSetup(
    const ManipulationOptions& options, const model::SimpleRobotModel& model);

}  // namespace setup
}  // namespace automanip
