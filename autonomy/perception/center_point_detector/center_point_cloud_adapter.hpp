/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#ifndef AUTONOMY_PERCEPTION_CENTER_POINT_CLOUD_ADAPTER_HPP_
#define AUTONOMY_PERCEPTION_CENTER_POINT_CLOUD_ADAPTER_HPP_

#include <automsgs/msgs/sensor_msgs/point_cloud2.pb.h>

#include <string>
#include <vector>

namespace autonomy {
namespace perception {
namespace centerpoint {

// Converts sensor_msgs/PointCloud2 into the interleaved float buffer the
// voxelizer consumes: x, y, z, intensity.
//
// Supported layouts:
//   x / y / z  : FLOAT32 or FLOAT64
//   intensity  : FLOAT32 / FLOAT64 / UINT8 / UINT16 / INT8 / INT16 /
//                UINT32 / INT32 (missing field -> 0)
bool DecodePointCloud2(const automsgs::msgs::sensor_msgs::PointCloud2& cloud,
                       std::vector<float>* points, int* num_points,
                       std::string* error);

}  // namespace centerpoint
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_CENTER_POINT_CLOUD_ADAPTER_HPP_
