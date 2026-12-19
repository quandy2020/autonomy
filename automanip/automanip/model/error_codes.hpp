/*
 * Copyright 2026 The Openbot Authors
 *
 * Thin aliases over automanip.proto.ErrorCode (internal).
 */

#pragma once

#include "automanip/proto/error_codes.pb.h"

namespace automanip {

/**
 * @brief Internal manipulation result code (planning / IK / execution).
 *
 * Defined in automanip/proto/error_codes.proto.
 * Not for external RPC Status — use automsgs.msgs.status_msgs.StatusCode.
 */
using ErrorCode = ::automanip::proto::ErrorCode;

/**
 * @brief Human-readable name for a subset of @ref ErrorCode values.
 */
inline const char* ErrorCodeName(ErrorCode code) {
  switch (code) {
    case ErrorCode::SUCCESS:
      return "SUCCESS";
    case ErrorCode::PLANNING_FAILED:
      return "PLANNING_FAILED";
    case ErrorCode::INVALID_MOTION_PLAN:
      return "INVALID_MOTION_PLAN";
    case ErrorCode::MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE:
      return "MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE";
    case ErrorCode::CONTROL_FAILED:
      return "CONTROL_FAILED";
    case ErrorCode::ROBOT_STATE_STALE:
      return "ROBOT_STATE_STALE";
    case ErrorCode::GOAL_VIOLATES_PATH_CONSTRAINTS:
      return "GOAL_VIOLATES_PATH_CONSTRAINTS";
    case ErrorCode::INVALID_GOAL_CONSTRAINTS:
      return "INVALID_GOAL_CONSTRAINTS";
    case ErrorCode::INVALID_ROBOT_STATE:
      return "INVALID_ROBOT_STATE";
    case ErrorCode::TIMED_OUT:
      return "TIMEOUT";
    case ErrorCode::PREEMPTED:
      return "PREEMPTED";
    case ErrorCode::NO_INVERSE_KINEMATICS_SOLUTION:
      return "NO_INVERSE_KINEMATICS_SOLUTION";
    case ErrorCode::INVALID_LINK_NAME:
      return "INVALID_LINK_NAME";
    case ErrorCode::INVALID_OBJECT_NAME:
      return "INVALID_OBJECT_NAME";
    case ErrorCode::INVALID_PLANNING_SCENE:
      return "INVALID_PLANNING_SCENE";
    case ErrorCode::INVALID_GROUP_NAME:
      return "INVALID_GROUP_NAME";
    case ErrorCode::START_STATE_IN_COLLISION:
      return "START_STATE_IN_COLLISION";
    case ErrorCode::GOAL_IN_COLLISION:
      return "GOAL_IN_COLLISION";
    case ErrorCode::FAILURE:
    default:
      return "FAILURE";
  }
}

/** @brief Whether @p code indicates success. */
inline bool IsSuccess(ErrorCode code) {
  return code == ErrorCode::SUCCESS;
}

}  // namespace automanip
