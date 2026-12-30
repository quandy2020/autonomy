/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#pragma once

/**
 * @file automsgs_util.hpp
 * @brief Lightweight inline helpers for canonical automsgs Protobuf types
 *        (timestamps, 2D yaw/quaternion conversion, image encoding channels).
 */

#include <cmath>
#include <cstdint>
#include <string>

#include "automsgs/msgs/geometry_msgs/point.pb.h"
#include "automsgs/msgs/geometry_msgs/pose2d.pb.h"
#include "automsgs/msgs/geometry_msgs/quaternion.pb.h"
#include "automsgs/msgs/geometry_msgs/twist.pb.h"
#include "automsgs/msgs/std_msgs/header.pb.h"

namespace autoloop {
namespace common {

inline int64_t HeaderStampNs(const automsgs::msgs::std_msgs::Header& h) {
    return static_cast<int64_t>(h.stamp().sec()) * 1'000'000'000LL +
           static_cast<int64_t>(h.stamp().nanosec());
}

inline void SetHeaderStampNs(automsgs::msgs::std_msgs::Header* h,
                             int64_t ns, const std::string& frame_id = "") {
    if (h == nullptr) return;
    const int64_t sec = ns / 1'000'000'000LL;
    int64_t rem = ns % 1'000'000'000LL;
    if (rem < 0) {
        rem += 1'000'000'000LL;
    }
    h->mutable_stamp()->set_sec(static_cast<int32_t>(sec));
    h->mutable_stamp()->set_nanosec(static_cast<uint32_t>(rem));
    if (!frame_id.empty()) {
        h->set_frame_id(frame_id);
    }
}

inline double YawFromQuaternion(
    const automsgs::msgs::geometry_msgs::Quaternion& q) {
    return std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                      1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
}

inline void SetYawQuaternion(automsgs::msgs::geometry_msgs::Quaternion* q,
                             double yaw) {
    if (q == nullptr) return;
    q->set_x(0.0);
    q->set_y(0.0);
    q->set_z(std::sin(0.5 * yaw));
    q->set_w(std::cos(0.5 * yaw));
}

inline uint32_t ImageEncodingChannels(const std::string& encoding) {
    if (encoding == "mono8" || encoding == "8UC1") return 1U;
    if (encoding == "rgb8" || encoding == "bgr8" || encoding == "8UC3" ||
        encoding.empty()) {
        return 3U;
    }
    if (encoding == "rgba8" || encoding == "bgra8" || encoding == "8UC4") {
        return 4U;
    }
    return 0U;
}

inline automsgs::msgs::geometry_msgs::Point MakePoint(double x, double y,
                                                      double z = 0.0) {
    automsgs::msgs::geometry_msgs::Point p;
    p.set_x(x);
    p.set_y(y);
    p.set_z(z);
    return p;
}

inline automsgs::msgs::geometry_msgs::Pose2D MakePose2D(double x, double y,
                                                        double theta) {
    automsgs::msgs::geometry_msgs::Pose2D p;
    p.set_x(x);
    p.set_y(y);
    p.set_theta(theta);
    return p;
}

inline automsgs::msgs::geometry_msgs::Twist MakeTwist(double vx, double wz) {
    automsgs::msgs::geometry_msgs::Twist t;
    t.mutable_linear()->set_x(vx);
    t.mutable_angular()->set_z(wz);
    return t;
}

}  // namespace common
}  // namespace autoloop
