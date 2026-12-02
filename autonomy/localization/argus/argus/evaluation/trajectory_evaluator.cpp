/*
 * Copyright 2026 The Openbot Authors
 */
#include "argus/evaluation/trajectory_evaluator.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>

#include "argus/common/transform.hpp"

namespace argus {
namespace evaluation {

TrajectoryEvalSummary EvaluateTrajectories(
    const std::vector<TimedPose>& estimate,
    const std::vector<TimedPose>& ground_truth, double max_dt_sec) {
    TrajectoryEvalSummary s;
    if (estimate.empty() || ground_truth.empty()) {
        s.error = "empty trajectory";
        return s;
    }
    if (!std::isfinite(max_dt_sec) || max_dt_sec < 0.0) {
        s.error = "invalid time association tolerance";
        return s;
    }
    const auto valid_pose = [](const TimedPose& pose) {
        return std::isfinite(pose.stamp_sec) && pose.T_w_b.IsValid();
    };
    if (!std::all_of(estimate.begin(), estimate.end(), valid_pose) ||
        !std::all_of(ground_truth.begin(), ground_truth.end(), valid_pose)) {
        s.error = "invalid timestamp or rigid pose";
        return s;
    }
    if (!std::is_sorted(ground_truth.begin(), ground_truth.end(),
                        [](const TimedPose& a, const TimedPose& b) {
                            return a.stamp_sec < b.stamp_sec;
                        })) {
        s.error = "ground truth must be sorted by timestamp";
        return s;
    }
    double sum_t2 = 0;
    double sum_t = 0;
    double sum_r2 = 0;
    double sum_r = 0;
    double max_t = 0;
    int n = 0;
    for (const TimedPose& e : estimate) {
        const auto right = std::upper_bound(
            ground_truth.begin(), ground_truth.end(), e.stamp_sec,
            [](double time, const TimedPose& pose) { return time < pose.stamp_sec; });
        auto best = right;
        if (right != ground_truth.begin()) {
            const auto left = std::prev(right);
            if (right == ground_truth.end() ||
                e.stamp_sec - left->stamp_sec <= right->stamp_sec - e.stamp_sec) {
                best = left;
            }
        }
        const double dt = std::abs(best->stamp_sec - e.stamp_sec);
        if (dt > max_dt_sec) {
            continue;
        }
        const transform::Rigid3d err =
            best->T_w_b.inverse() * e.T_w_b;
        const double te = err.translation().norm();
        const double re = transform::GetAngle(err);
        sum_t2 += te * te;
        sum_t += te;
        sum_r2 += re * re;
        sum_r += re;
        max_t = std::max(max_t, te);
        ++n;
    }
    if (n == 0) {
        s.error = "no matched pairs within max_dt";
        return s;
    }
    s.matched_pairs = n;
    s.ate_rmse_m = std::sqrt(sum_t2 / n);
    s.ate_mean_m = sum_t / n;
    s.ate_max_m = max_t;
    s.rot_rmse_rad = std::sqrt(sum_r2 / n);
    s.rot_mean_rad = sum_r / n;
    s.ok = true;
    return s;
}

}  // namespace evaluation
}  // namespace argus
