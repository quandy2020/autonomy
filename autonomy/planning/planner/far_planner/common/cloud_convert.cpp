/*
 * Copyright 2026 The Openbot Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file cloud_convert.cpp
 * @brief Convert Point3D / PCL clouds to and from automsgs Point and PointCloud2 (implementation).
 */

#include "autonomy/planning/planner/far_planner/common/cloud_convert.hpp"

#include <bit>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

using automsgs::msgs::sensor_msgs::PointField;

constexpr std::uint32_t kFloat32Size = 4;
constexpr std::uint32_t kXyziStep = 16;

// Find the FLOAT32 field named `name` and write its byte offset on success.
bool FindFloat32Offset(const automsgs::msgs::sensor_msgs::PointCloud2& message,
                       const char* name, std::uint32_t* offset) {
    for (const auto& field : message.fields()) {
        if (field.name() == name && field.datatype() == PointField::FLOAT32 &&
            field.count() >= 1) {
            *offset = field.offset();
            return true;
        }
    }
    return false;
}

// Read one FLOAT32 using the message endianness; swap is decided outside the loop.
float ReadFloat32(const char* source, bool swap_endian) {
    std::uint32_t bits = 0;
    std::memcpy(&bits, source, kFloat32Size);
    if (swap_endian) {
        bits = ((bits & 0x000000FFu) << 24) | ((bits & 0x0000FF00u) << 8) |
               ((bits & 0x00FF0000u) >> 8) | ((bits & 0xFF000000u) >> 24);
    }
    float value = 0.f;
    std::memcpy(&value, &bits, kFloat32Size);
    return value;
}

void AddXyziField(automsgs::msgs::sensor_msgs::PointCloud2* message,
                  const char* name, std::uint32_t offset) {
    auto* field = message->add_fields();
    field->set_name(name);
    field->set_offset(offset);
    field->set_datatype(PointField::FLOAT32);
    field->set_count(1);
}

}  // namespace

bool CloudConvert::CloudFromMessage(const automsgs::msgs::sensor_msgs::PointCloud2& message,
                                const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                                bool* has_intensity) {
    if (!cloud) return false;
    cloud->clear();
    if (has_intensity) *has_intensity = false;

    const std::uint32_t point_step = message.point_step();
    std::uint32_t x_offset = 0, y_offset = 0, z_offset = 0, intensity_offset = 0;
    if (point_step < kFloat32Size ||
        !FindFloat32Offset(message, "x", &x_offset) ||
        !FindFloat32Offset(message, "y", &y_offset) ||
        !FindFloat32Offset(message, "z", &z_offset) ||
        x_offset + kFloat32Size > point_step ||
        y_offset + kFloat32Size > point_step ||
        z_offset + kFloat32Size > point_step) {
        return false;
    }
    const bool intensity_present = FindFloat32Offset(message, "intensity", &intensity_offset) &&
                                   intensity_offset + kFloat32Size <= point_step;
    if (has_intensity) *has_intensity = intensity_present;

    const std::uint32_t width = message.width();
    const std::uint32_t height = message.height();
    if (width == 0 || height == 0) {
        cloud->width = 0;
        cloud->height = 1;
        cloud->is_dense = true;
        return true;
    }

    // Rows may have trailing padding; address by row_step, or packed layout if unset.
    const std::uint32_t row_step =
        message.row_step() != 0 ? message.row_step() : width * point_step;
    if (row_step < width * point_step ||
        message.data().size() < static_cast<std::size_t>(row_step) * height) {
        return false;
    }

    const bool swap_endian =
        message.is_bigendian() != (std::endian::native == std::endian::big);
    const char* data = message.data().data();
    const std::size_t count = static_cast<std::size_t>(width) * height;
    cloud->points.resize(count);

    std::size_t output_index = 0;
    for (std::uint32_t row = 0; row < height; ++row) {
        const char* row_pointer = data + static_cast<std::size_t>(row) * row_step;
        for (std::uint32_t column = 0; column < width; ++column) {
            const char* base = row_pointer + static_cast<std::size_t>(column) * point_step;
            pcl::PointXYZI& point = cloud->points[output_index];
            point.x = ReadFloat32(base + x_offset, swap_endian);
            point.y = ReadFloat32(base + y_offset, swap_endian);
            point.z = ReadFloat32(base + z_offset, swap_endian);
            point.intensity =
                intensity_present ? ReadFloat32(base + intensity_offset, swap_endian) : 0.f;
            if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z)) {
                ++output_index;
            }
        }
    }

    cloud->points.resize(output_index);
    cloud->width = static_cast<std::uint32_t>(output_index);
    cloud->height = 1;
    cloud->is_dense = true;
    return true;
}

void CloudConvert::CloudToMessage(const pcl::PointCloud<pcl::PointXYZI>& cloud,
                              automsgs::msgs::sensor_msgs::PointCloud2* message,
                              const std::string& frame_id) {
    if (!message) return;
    message->Clear();
    message->mutable_header()->set_frame_id(frame_id);
    message->set_height(1);
    message->set_width(static_cast<std::uint32_t>(cloud.points.size()));
    message->set_is_bigendian(false);
    message->set_is_dense(cloud.is_dense);
    message->set_point_step(kXyziStep);
    message->set_row_step(kXyziStep * message->width());
    AddXyziField(message, "x", 0);
    AddXyziField(message, "y", 4);
    AddXyziField(message, "z", 8);
    AddXyziField(message, "intensity", 12);

    // PCL PointXYZI has alignment padding; write packed XYZI field by field.
    std::string* payload = message->mutable_data();
    payload->resize(message->row_step());
    char* destination = payload->data();
    for (const auto& point : cloud.points) {
        std::memcpy(destination + 0, &point.x, kFloat32Size);
        std::memcpy(destination + 4, &point.y, kFloat32Size);
        std::memcpy(destination + 8, &point.z, kFloat32Size);
        std::memcpy(destination + 12, &point.intensity, kFloat32Size);
        destination += kXyziStep;
    }
}

double CloudConvert::NowSeconds() {
    using Clock = std::chrono::system_clock;
    return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
