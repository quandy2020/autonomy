/* Copyright 2026 The Openbot Authors. */
/**
 * @file keypose_record_result.hpp
 * @brief Outcome of one acquisition keypose admission attempt.
 */
#pragma once

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Result of one evidence admission attempt.
 */
enum class AcquisitionKeyposeRecordResult {
    kRecorded,
    kSpacingFiltered,
    kInvalidEvidence,
    kWrongEpoch,
    kStaleProvenance,
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
