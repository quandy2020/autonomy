/*
 * Copyright 2026 The Openbot Authors
 *
 * Blended Path (linear segments + circular blends) for Kunz–Stilman.
 */

#pragma once

#include <algorithm>
#include <memory>
#include <utility>
#include <vector>

#include "automanip/pipeline/kunz_circular_path_segment.hpp"
#include "automanip/pipeline/kunz_joint_configuration.hpp"
#include "automanip/pipeline/kunz_linear_path_segment.hpp"
#include "automanip/pipeline/kunz_path_segment.hpp"

namespace automanip {
namespace trajectory {
namespace kunz {

/**
 * @brief Blended path: linear segments + circular blends at waypoints.
 */
class Path {
 public:
  static Path Create(const std::vector<JointConfiguration>& waypoints,
                     double max_deviation) {
    Path path;
    if (waypoints.size() < 2 || max_deviation <= 0.0) {
      return path;
    }
    path.waypoint_positions_.reserve(waypoints.size());
    path.waypoint_positions_.push_back(0.0);
    JointConfiguration start_config = waypoints.front();
    for (std::size_t i = 1; i + 1 < waypoints.size(); ++i) {
      const JointConfiguration& w1 = waypoints[i - 1];
      const JointConfiguration& w2 = waypoints[i];
      const JointConfiguration& w3 = waypoints[i + 1];
      auto blend = std::make_unique<CircularPathSegment>(
          LinearInterpolate(w1, w2, 0.5), w2, LinearInterpolate(w2, w3, 0.5), max_deviation);
      JointConfiguration end_config = blend->GetConfiguration(0.0);
      if (EuclideanNorm(Subtract(end_config, start_config)) > 1e-12) {
        path.AddSegment(
            std::make_unique<LinearPathSegment>(start_config, end_config));
      }
      start_config = blend->GetConfiguration(blend->GetLength());
      // A symmetric blend passes closest to its corner halfway along the arc.
      path.waypoint_positions_.push_back(path.length_ + 0.5 * blend->GetLength());
      path.AddSegment(std::move(blend));
    }
    path.AddSegment(std::make_unique<LinearPathSegment>(
        start_config, waypoints.back()));

    path.waypoint_positions_.push_back(path.length_);
    if (!path.switching_.empty()) {
      path.switching_.pop_back();
    }
    return path;
  }

  double GetLength() const { return length_; }

  /** @brief Path coordinates in traversal order, including repeated poses. */
  const std::vector<double>& WaypointPositions() const {
    return waypoint_positions_;
  }

  PathSegment* GetPathSegment(double* s) const {
    if (segments_.empty()) {
      return nullptr;
    }
    const auto next = std::upper_bound(
        segments_.begin() + 1, segments_.end(), *s,
        [](double position, const auto& segment) {
          return position < segment->position;
        });
    auto* segment = (next - 1)->get();
    *s -= segment->position;
    return segment;
  }

  JointConfiguration GetConfiguration(double s) const {
    PathSegment* seg = GetPathSegment(&s);
    return seg ? seg->GetConfiguration(s) : JointConfiguration{};
  }
  JointConfiguration GetTangent(double s) const {
    PathSegment* seg = GetPathSegment(&s);
    return seg ? seg->GetTangent(s) : JointConfiguration{};
  }
  JointConfiguration GetCurvature(double s) const {
    PathSegment* seg = GetPathSegment(&s);
    return seg ? seg->GetCurvature(s) : JointConfiguration{};
  }

  const std::vector<std::pair<double, bool>>& SwitchingPoints() const {
    return switching_;
  }

 private:
  void AddSegment(std::unique_ptr<PathSegment> segment) {
    segment->position = length_;
    for (double sp : segment->GetSwitchingPoints()) {
      switching_.emplace_back(length_ + sp, false);
    }
    length_ += segment->GetLength();
    while (!switching_.empty() && switching_.back().first >= length_) {
      switching_.pop_back();
    }
    switching_.emplace_back(length_, true);
    segments_.push_back(std::move(segment));
  }

  double length_ = 0.0;
  std::vector<double> waypoint_positions_;
  std::vector<std::unique_ptr<PathSegment>> segments_;
  std::vector<std::pair<double, bool>> switching_;
};

}  // namespace kunz
}  // namespace trajectory
}  // namespace automanip
