/*
 * Copyright 2026 autonomy contributors
 */

#pragma once

#include <chrono>

#include "autonomy/common/time.hpp"
#include <automsgs/msgs/std_msgs/header.pb.h>
#include <automsgs/msgs/time_utils.hpp>

namespace autonomy {
namespace sensor {

inline common::Time TimeFromHeader(const automsgs::msgs::std_msgs::Header & header)
{
  // Convert in 100ns Universal Time Scale ticks rather than nanoseconds;
  // kUtsEpochOffsetFromUnixEpochInSeconds * 1e9 overflows signed int64_t.
  const int64 uts_sec =
    static_cast<int64>(header.stamp().sec()) +
    common::kUtsEpochOffsetFromUnixEpochInSeconds;
  const int64 ticks =
    uts_sec * 10000000LL +
    static_cast<int64>(header.stamp().nanosec() / 100U);
  return common::FromUniversal(ticks);
}

}  // namespace sensor
}  // namespace autonomy
