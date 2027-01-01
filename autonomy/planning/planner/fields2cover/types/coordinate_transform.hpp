/* Copyright 2026 Autodriver contributors. Licensed under Apache-2.0. */
#pragma once
/**
 * @file coordinate_transform.hpp
 * @brief Convert geographic and projected coordinates.
 */

#include <string>

namespace autonomy::planning::planner::fields2cover::types {

/**
 * @class autonomy::planning::planner::fields2cover::types::CoordTransform
 * @brief Reprojects coordinates between WGS84/ETRS89 lon-lat and UTM.
 */
class CoordTransform {
 public:
  CoordTransform(const std::string& from_crs, const std::string& to_crs);
  /**
   * @brief Transform one coordinate in place.
   * @param[in,out] x X or longitude.
   * @param[in,out] y Y or latitude.
   * @param[in,out] z Height, unused.
   * @return True when the transform is defined.
   */
  bool Transform(double* x, double* y, double* z) const;

 private:
  enum class Frame { kIdentity, kLonLat, kUtm };
  struct Spec {
    Frame frame{Frame::kIdentity};
    int zone{0};
    bool north{true};
  };
  Spec from_;
  Spec to_;

  static Spec Parse(const std::string& crs);
  static void LonLatToUtm(double lon, double lat, int zone, bool north,
                          double* easting, double* northing);
  static void UtmToLonLat(double easting, double northing, int zone, bool north,
                          double* lon, double* lat);
};

}  // namespace autonomy::planning::planner::fields2cover::types
