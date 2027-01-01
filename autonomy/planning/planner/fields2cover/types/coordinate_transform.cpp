/* Copyright 2026 Autodriver contributors. Licensed under Apache-2.0. */
/**
 * @file coordinate_transform.cpp
 * @brief Parse coordinate reference systems and project UTM coordinates.
 */

#include "autonomy/planning/planner/fields2cover/types/coordinate_transform.hpp"

#include <cctype>
#include <cmath>
#include <cstdlib>

#include "autonomy/common/math/math.hpp"
#include "autonomy/common/string_util.hpp"

namespace autonomy::planning::planner::fields2cover::types {

namespace {

// WGS84 ellipsoid and UTM central meridian scale.
constexpr double kSemiMajorAxis = 6378137.0;
constexpr double kFlattening = 1.0 / 298.257223563;
constexpr double kScaleFactor = 0.9996;
constexpr double kEccentricitySquared = kFlattening * (2.0 - kFlattening);
constexpr double kSecondEccentricitySquared =
    kEccentricitySquared / (1.0 - kEccentricitySquared);

constexpr double kEccentricityFourth = kEccentricitySquared * kEccentricitySquared;
constexpr double kEccentricitySixth = kEccentricityFourth * kEccentricitySquared;
constexpr double kMeridianScale = (1.0 - kEccentricitySquared / 4.0 - 3.0 * kEccentricityFourth / 64.0 - 5.0 * kEccentricitySixth / 256.0);

/// Both the CRS and the lookup key must already be uppercase.
int ParseIntAfter(const std::string& s, const std::string& key) {
  const size_t pos = s.find(key);
  if (pos == std::string::npos) {
    return 0;
  }
  size_t i = pos + key.size();
  while (i < s.size() && !std::isdigit(static_cast<unsigned char>(s[i]))) {
    ++i;
  }
  return std::atoi(s.c_str() + i);
}

}  // namespace

CoordTransform::Spec CoordTransform::Parse(const std::string& crs) {
  Spec spec;
  std::string u = crs;
  ::autonomy::common::StringToUpper(&u);
  if (u.empty() || u == "LOCAL") {
    return spec;
  }
  if (u.find("UTM") != std::string::npos) {
    spec.frame = Frame::kUtm;
    spec.zone = ParseIntAfter(u, "UTM:");
    if (spec.zone == 0) {
      spec.zone = ParseIntAfter(u, "ZONE=");
    }
    const size_t p = u.find("UTM:");
    if (p != std::string::npos) {
      size_t i = p + 4;
      while (i < u.size() && std::isdigit(static_cast<unsigned char>(u[i]))) {
        ++i;
      }
      if (i < u.size() && u[i] == 'S') {
        spec.north = false;
      }
    }
    return spec;
  }
  if (u.find("EPSG:4326") != std::string::npos ||
      u.find("EPSG:4258") != std::string::npos) {
    spec.frame = Frame::kLonLat;
    return spec;
  }
  return spec;
}

CoordTransform::CoordTransform(const std::string& from_crs,
                               const std::string& to_crs)
    : from_(Parse(from_crs)), to_(Parse(to_crs)) {}

void CoordTransform::LonLatToUtm(double lon, double lat, int zone, bool north,
                                 double* easting, double* northing) {
  const double lon0 = ::autonomy::common::DegToRad(zone * 6 - 183);
  const double phi = ::autonomy::common::DegToRad(lat);
  const double lam = ::autonomy::common::DegToRad(lon) - lon0;
  const double sin_phi = std::sin(phi);
  const double cos_phi = std::cos(phi);
  const double tan_phi = std::tan(phi);
  const double n = kSemiMajorAxis / std::sqrt(1.0 - kEccentricitySquared * sin_phi * sin_phi);
  const double t = tan_phi * tan_phi;
  const double c = kSecondEccentricitySquared * cos_phi * cos_phi;
  const double a_term = lam * cos_phi;
  const double m =
      kSemiMajorAxis *
      (kMeridianScale *
           phi -
       (3.0 * kEccentricitySquared / 8.0 + 3.0 * kEccentricityFourth / 32.0 + 45.0 * kEccentricitySixth / 1024.0) *
           std::sin(2.0 * phi) +
       (15.0 * kEccentricityFourth / 256.0 + 45.0 * kEccentricitySixth / 1024.0) *
           std::sin(4.0 * phi) -
       (35.0 * kEccentricitySixth / 3072.0) * std::sin(6.0 * phi));
  *easting =
      kScaleFactor * n *
          (a_term + (1.0 - t + c) * std::pow(a_term, 3) / 6.0 +
           (5.0 - 18.0 * t + t * t + 72.0 * c - 58.0 * kSecondEccentricitySquared) *
               std::pow(a_term, 5) / 120.0) +
      500000.0;
  *northing =
      kScaleFactor *
      (m +
       n * tan_phi *
           (a_term * a_term / 2.0 +
            (5.0 - t + 9.0 * c + 4.0 * c * c) * std::pow(a_term, 4) / 24.0 +
            (61.0 - 58.0 * t + t * t + 600.0 * c - 330.0 * kSecondEccentricitySquared) *
                std::pow(a_term, 6) / 720.0));
  if (!north) {
    *northing += 10000000.0;
  }
}

void CoordTransform::UtmToLonLat(double easting, double northing, int zone,
                                 bool north, double* lon, double* lat) {
  const double e1 = (1.0 - std::sqrt(1.0 - kEccentricitySquared)) / (1.0 + std::sqrt(1.0 - kEccentricitySquared));
  const double x = easting - 500000.0;
  double y = northing;
  if (!north) {
    y -= 10000000.0;
  }
  const double m = y / kScaleFactor;
  const double mu =
      m /
      (kSemiMajorAxis * kMeridianScale);
  const double phi1 =
      mu + (3.0 * e1 / 2.0 - 27.0 * std::pow(e1, 3) / 32.0) * std::sin(2.0 * mu) +
      (21.0 * e1 * e1 / 16.0 - 55.0 * std::pow(e1, 4) / 32.0) *
          std::sin(4.0 * mu) +
      (151.0 * std::pow(e1, 3) / 96.0) * std::sin(6.0 * mu);
  const double sin_phi = std::sin(phi1);
  const double cos_phi = std::cos(phi1);
  const double tan_phi = std::tan(phi1);
  const double n = kSemiMajorAxis / std::sqrt(1.0 - kEccentricitySquared * sin_phi * sin_phi);
  const double t = tan_phi * tan_phi;
  const double c = kSecondEccentricitySquared * cos_phi * cos_phi;
  const double r =
      kSemiMajorAxis * (1.0 - kEccentricitySquared) / std::pow(1.0 - kEccentricitySquared * sin_phi * sin_phi, 1.5);
  const double d = x / (n * kScaleFactor);
  const double latitude =
      phi1 -
      (n * tan_phi / r) *
          (d * d / 2.0 -
           (5.0 + 3.0 * t + 10.0 * c - 4.0 * c * c - 9.0 * kSecondEccentricitySquared) *
               std::pow(d, 4) / 24.0 +
           (61.0 + 90.0 * t + 298.0 * c + 45.0 * t * t - 252.0 * kSecondEccentricitySquared -
            3.0 * c * c) *
               std::pow(d, 6) / 720.0);
  *lat = ::autonomy::common::RadToDeg(latitude);
  const double lon0 = zone * 6 - 183;
  const double longitude_offset =
      (d - (1.0 + 2.0 * t + c) * std::pow(d, 3) / 6.0 +
        (5.0 - 2.0 * c + 28.0 * t - 3.0 * c * c + 8.0 * kSecondEccentricitySquared + 24.0 * t * t) *
            std::pow(d, 5) / 120.0) /
      cos_phi;
  *lon = lon0 + ::autonomy::common::RadToDeg(longitude_offset);
}

bool CoordTransform::Transform(double* x, double* y, double* /*z*/) const {
  if (from_.frame == to_.frame &&
      (from_.frame != Frame::kUtm ||
       (from_.zone == to_.zone && from_.north == to_.north))) {
    return true;
  }
  double lon = *x;
  double lat = *y;
  if (from_.frame == Frame::kUtm) {
    UtmToLonLat(*x, *y, from_.zone, from_.north, &lon, &lat);
  }
  if (to_.frame == Frame::kUtm) {
    int zone = to_.zone;
    if (zone <= 0) {
      zone = static_cast<int>(std::floor((lon + 180.0) / 6.0)) + 1;
    }
    LonLatToUtm(lon, lat, zone, to_.north, x, y);
    return true;
  }
  if (to_.frame == Frame::kLonLat) {
    *x = lon;
    *y = lat;
    return true;
  }
  return true;
}

}  // namespace autonomy::planning::planner::fields2cover::types
