/*
 * Copyright 2026 The Openbot Authors (duyongquan)
 */

/**
 * @file proprio_encoder.hpp
 * @brief DreamWaQ Go2 proprioception (46-D × history).
 */

#pragma once

#include <string>
#include <vector>

#include "autonomy/control/controller/policy_controller/types.hpp"

namespace autonomy {
namespace control {
namespace controller {
namespace policy_controller {

/** @brief Encode IMU + joints + command + previous action, then prepend history. */
bool EncodeProprio(const ObservationSnapshot& snapshot,
                   const proto::ObservationInput& input,
                   const ObservationEncodeContext& context,
                   std::vector<float>* output, std::string* error);

}  // namespace policy_controller
}  // namespace controller
}  // namespace control
}  // namespace autonomy
