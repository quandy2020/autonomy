/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include "autonomy/perception/center_point_detector/center_point_cloud_adapter.hpp"

#include <cstdint>
#include <cstring>

namespace autonomy {
namespace perception {
namespace centerpoint {
namespace {

// sensor_msgs/PointField::DataType values.
constexpr int32_t kInt8 = 1;
constexpr int32_t kUint8 = 2;
constexpr int32_t kInt16 = 3;
constexpr int32_t kUint16 = 4;
constexpr int32_t kInt32 = 5;
constexpr int32_t kUint32 = 6;
constexpr int32_t kFloat32 = 7;
constexpr int32_t kFloat64 = 8;

struct FieldInfo {
    bool present = false;
    uint32_t offset = 0;
    int32_t datatype = 0;
};

FieldInfo FindField(const automsgs::msgs::sensor_msgs::PointCloud2& cloud,
                    const char* name) {
    FieldInfo info;
    for (const auto& field : cloud.fields()) {
        if (field.name() == name) {
            info.present = true;
            info.offset = field.offset();
            info.datatype = static_cast<int32_t>(field.datatype());
            break;
        }
    }
    return info;
}

bool ReadFloat(const uint8_t* base, const FieldInfo& field, float* out) {
    switch (field.datatype) {
        case kFloat32: {
            float value = 0.0f;
            std::memcpy(&value, base, sizeof(value));
            *out = value;
            return true;
        }
        case kFloat64: {
            double value = 0.0;
            std::memcpy(&value, base, sizeof(value));
            *out = static_cast<float>(value);
            return true;
        }
        default:
            return false;
    }
}

bool ReadScalar(const uint8_t* base, const FieldInfo& field, float* out) {
    if (!field.present) {
        *out = 0.0f;
        return true;
    }
    switch (field.datatype) {
        case kInt8: {
            int8_t value = 0;
            std::memcpy(&value, base, sizeof(value));
            *out = static_cast<float>(value);
            return true;
        }
        case kUint8: {
            uint8_t value = 0;
            std::memcpy(&value, base, sizeof(value));
            *out = static_cast<float>(value);
            return true;
        }
        case kInt16: {
            int16_t value = 0;
            std::memcpy(&value, base, sizeof(value));
            *out = static_cast<float>(value);
            return true;
        }
        case kUint16: {
            uint16_t value = 0;
            std::memcpy(&value, base, sizeof(value));
            *out = static_cast<float>(value);
            return true;
        }
        case kInt32: {
            int32_t value = 0;
            std::memcpy(&value, base, sizeof(value));
            *out = static_cast<float>(value);
            return true;
        }
        case kUint32: {
            uint32_t value = 0;
            std::memcpy(&value, base, sizeof(value));
            *out = static_cast<float>(value);
            return true;
        }
        default:
            return ReadFloat(base, field, out);
    }
}

}  // namespace

bool DecodePointCloud2(const automsgs::msgs::sensor_msgs::PointCloud2& cloud,
                       std::vector<float>* points, int* num_points,
                       std::string* error) {
    const FieldInfo x = FindField(cloud, "x");
    const FieldInfo y = FindField(cloud, "y");
    const FieldInfo z = FindField(cloud, "z");
    if (!x.present || !y.present || !z.present) {
        *error = "point cloud must contain x/y/z fields";
        return false;
    }
    if ((x.datatype != kFloat32 && x.datatype != kFloat64) ||
        (y.datatype != kFloat32 && y.datatype != kFloat64) ||
        (z.datatype != kFloat32 && z.datatype != kFloat64)) {
        *error = "x/y/z must be FLOAT32 or FLOAT64";
        return false;
    }
    const FieldInfo intensity = FindField(cloud, "intensity");
    if (intensity.present && intensity.datatype == 0) {
        *error = "intensity field has unknown datatype";
        return false;
    }
    const std::size_t count =
        static_cast<std::size_t>(cloud.width()) * cloud.height();
    if (count == 0 || cloud.point_step() == 0) {
        *error = "empty point cloud";
        return false;
    }
    if (cloud.data().size() < count * cloud.point_step()) {
        *error = "point cloud data is truncated";
        return false;
    }
    const std::size_t step = cloud.point_step();
    const auto* base = reinterpret_cast<const uint8_t*>(cloud.data().data());
    points->resize(count * 4);
    for (std::size_t i = 0; i < count; ++i) {
        const uint8_t* p = base + i * step;
        float* dst = points->data() + i * 4;
        if (!ReadFloat(p + x.offset, x, &dst[0]) ||
            !ReadFloat(p + y.offset, y, &dst[1]) ||
            !ReadFloat(p + z.offset, z, &dst[2]) ||
            !ReadScalar(p + intensity.offset, intensity, &dst[3])) {
            *error = "unsupported point field layout";
            return false;
        }
    }
    *num_points = static_cast<int>(count);
    return true;
}

}  // namespace centerpoint
}  // namespace perception
}  // namespace autonomy
