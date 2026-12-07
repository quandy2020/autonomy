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
 * @file scan_handler.cpp
 * @brief FAR ScanHandler voxelization of 3D lidar / RGB-D PointCloud2.
 */

#include "autonomy/planning/planner/far_planner/scan_handler.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <set>
#include <stdexcept>
#include <unordered_set>
#include <utility>

#include <automsgs/msgs/sensor_msgs/point_cloud2.pb.h>
#include <Eigen/Geometry>

#include "autolink/node/node.hpp"
#include "autolink/node/reader.hpp"
#include "autonomy/common/logging.hpp"
#include "autonomy/common/observation/native_sensor_messages.hpp"
#include "autonomy/transform/buffer.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

using Cloud = automsgs::msgs::sensor_msgs::PointCloud2;

constexpr double kAngResX = 0.5 * 3.14159265358979323846 / 180.0;
constexpr double kAngResY = 2.0 * 3.14159265358979323846 / 180.0;

int OddSize(double range, double voxel) {
    int size = static_cast<int>(std::ceil(range * 2.0 / voxel));
    if (size < 3) {
        size = 3;
    }
    if (size % 2 == 0) {
        ++size;
    }
    return size;
}

constexpr auto kMaximumCloudAge = std::chrono::seconds(1);

const perception::CloudField* FindField(const perception::PointCloudBytes& cloud,
                                        const char* name) {
    const perception::CloudField* found = nullptr;
    for (const auto& field : cloud.fields) {
        if (field.name == name) {
            if (found) {
                return nullptr;
            }
            found = &field;
        }
    }
    return found;
}

double LoadScalar(const char* bytes, perception::FieldScalar type, bool big_endian) {
    const std::size_t width = (type == perception::FieldScalar::kFloat64) ? 8 : 4;
    std::uint64_t bits = 0;
    for (std::size_t i = 0; i < width; ++i) {
        const std::size_t src = big_endian ? i : (width - 1 - i);
        bits = (bits << 8) | static_cast<unsigned char>(bytes[src]);
    }
    if (type == perception::FieldScalar::kFloat64) {
        double value = 0.0;
        std::memcpy(&value, &bits, sizeof(value));
        return value;
    }
    const auto word = static_cast<std::uint32_t>(bits);
    float value = 0.0F;
    std::memcpy(&value, &word, sizeof(value));
    return static_cast<double>(value);
}

bool CoordinateField(const perception::CloudField* field) {
    return field && field->count == 1 &&
           (field->scalar == perception::FieldScalar::kFloat32 ||
            field->scalar == perception::FieldScalar::kFloat64);
}

}  // namespace

ScanHandler::ScanHandler(ScanHandlerOptions options) : options_(std::move(options)) {
    if (!std::isfinite(options_.terrain_range) || options_.terrain_range <= 0.0 ||
        !std::isfinite(options_.voxel_size) || options_.voxel_size <= 0.0 ||
        !std::isfinite(options_.ceil_height) || options_.ceil_height <= 0.0 ||
        options_.inflate < 0) {
        throw std::invalid_argument("invalid FAR scan handler options");
    }
    rows_ = OddSize(options_.terrain_range, options_.voxel_size);
    cols_ = rows_;
    levels_ = OddSize(options_.ceil_height, options_.voxel_size);
    voxels_.assign(static_cast<std::size_t>(rows_) * cols_ * levels_, kEmpty);
    planar_.assign(static_cast<std::size_t>(rows_) * cols_, 0);
    occupied_xy_.reserve(1024);
    center_i_ = cols_ / 2;
    center_j_ = rows_ / 2;
    center_k_ = levels_ / 2;
}

ScanHandler::~ScanHandler() { Stop(); }

bool ScanHandler::Start(autolink::Node* node) {
    Stop();
    std::set<std::string> channels;
    for (const std::string& channel :
         {options_.terrain_channel, options_.scan_channel, options_.rgbd_channel}) {
        if (!channel.empty()) {
            channels.insert(channel);
        }
    }
    if (channels.empty()) {
        return true;
    }
    if (node == nullptr) {
        AWARN << "ScanHandler: no Autolink node; use FeedCloud to inject";
        return true;
    }
    for (const std::string& channel : channels) {
        auto reader = node->CreateReader<Cloud>(
            channel, [this, channel](const std::shared_ptr<Cloud>& msg) {
                HandleCloud(channel, msg);
            });
        if (!reader) {
            AERROR << "ScanHandler: CreateReader failed for " << channel;
            Stop();
            return false;
        }
        readers_.push_back(std::move(reader));
        AINFO << "ScanHandler subscribed " << channel;
    }
    return true;
}

void ScanHandler::Stop() { readers_.clear(); }

void ScanHandler::SetRobotPose(double x, double y, double z, double
                               /*
                                * yaw
                                */) {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool moved = x != robot_x_ || y != robot_y_ || z != robot_z_;
    robot_x_ = x;
    robot_y_ = y;
    robot_z_ = z;
    origin_x_ = x - options_.voxel_size * cols_ / 2.0;
    origin_y_ = y - options_.voxel_size * rows_ / 2.0;
    origin_z_ = z - options_.voxel_size * levels_ / 2.0;
    const auto now = std::chrono::steady_clock::now();
    bool expired = false;
    for (auto it = last_clouds_.begin(); it != last_clouds_.end();) {
        if (it->second.received_at && now - *it->second.received_at >= kMaximumCloudAge) {
            it = last_clouds_.erase(it);
            expired = true;
        } else {
            ++it;
        }
    }
    if (expired || (moved && !last_clouds_.empty())) Rematerialize();
}

void ScanHandler::SetMapFrame(const std::string& frame, std::uint64_t epoch) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (map_frame_ == frame && map_epoch_ == epoch) return;
    if (map_epoch_ != 0) last_clouds_.clear();
    last_stamps_.clear();
    map_frame_ = frame;
    map_epoch_ = epoch;
    ++alignment_generation_;
    Rematerialize();
}

void ScanHandler::Clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    last_clouds_.clear();
    last_stamps_.clear();
    ++alignment_generation_;
    last_scan_.clear();
    occupied_xy_.clear();
    occupied_count_ = 0;
    std::memset(voxels_.data(), 0, voxels_.size());
    std::memset(planar_.data(), 0, planar_.size());
}

void ScanHandler::FeedCloud(const std::string& channel, const std::shared_ptr<Cloud>& cloud) {
    HandleCloud(channel, cloud);
}

void ScanHandler::HandleCloud(const std::string& channel, const std::shared_ptr<Cloud>& cloud) {
    if (!cloud || !cloud->has_header() || !cloud->header().has_stamp()) return;
    const auto& stamp = cloud->header().stamp();
    if (stamp.sec() < 0 || stamp.nanosec() >= 1000000000U) return;
    const auto acquisition_time = static_cast<std::uint64_t>(stamp.sec()) * 1000000000ULL +
                                  stamp.nanosec();
    const auto received_at = std::chrono::steady_clock::now();
    Point3d robot;
    std::string frame;
    std::uint64_t generation;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto last = last_stamps_.find(channel);
        if (map_frame_.empty() ||
            (last != last_stamps_.end() && acquisition_time <= last->second)) return;
        robot = {robot_x_, robot_y_, robot_z_};
        frame = map_frame_;
        generation = alignment_generation_;
    }
    auto points = ExtractWorldPoints(*cloud, frame, robot);
    if (!points) return;
    std::lock_guard<std::mutex> lock(mutex_);
    const auto last = last_stamps_.find(channel);
    if (generation != alignment_generation_ ||
        (last != last_stamps_.end() && acquisition_time <= last->second)) return;
    last_stamps_[channel] = acquisition_time;
    last_clouds_[channel] = {std::move(*points), received_at};
    ++sample_revision_;
    Rematerialize();
}

std::optional<std::vector<Point3d>> ScanHandler::ExtractWorldPoints(
    const Cloud& cloud, const std::string& map_frame, Point3d robot) const {
    std::vector<Point3d> points;
    const auto bytes = perception::NativePointCloud(cloud);
    if (!bytes || bytes->point_step == 0) {
        return std::nullopt;
    }
    const perception::CloudField* fx = FindField(*bytes, "x");
    const perception::CloudField* fy = FindField(*bytes, "y");
    const perception::CloudField* fz = FindField(*bytes, "z");
    if (!CoordinateField(fx) || !CoordinateField(fy) || !CoordinateField(fz)) {
        return std::nullopt;
    }
    const auto field_fits = [&](const perception::CloudField& field) {
        const std::uint32_t size = field.scalar == perception::FieldScalar::kFloat64 ? 8 : 4;
        return field.offset <= bytes->point_step && size <= bytes->point_step - field.offset;
    };
    const std::uint64_t row_bytes = static_cast<std::uint64_t>(bytes->width) * bytes->point_step;
    const std::uint64_t payload = static_cast<std::uint64_t>(bytes->height) * bytes->row_step;
    if (!field_fits(*fx) || !field_fits(*fy) || !field_fits(*fz) ||
        row_bytes > bytes->row_step || payload > bytes->data.size()) return std::nullopt;
    const double x = robot.x;
    const double y = robot.y;
    const double z = robot.z;
    const auto& source_frame = cloud.header().frame_id();
    if (source_frame.empty()) return std::nullopt;
    Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
    Eigen::Vector3d translation = Eigen::Vector3d::Zero();
    if (source_frame != map_frame) {
        const auto& stamp = cloud.header().stamp();
        const auto stamp_ns = static_cast<std::uint64_t>(stamp.sec()) * 1000000000ULL +
                              stamp.nanosec();

        /*
         * TF interprets zero as latest.
         */
        if (stamp_ns == 0) return std::nullopt;
        try {
            /*
             * BufferCore uses the exact sample time. Buffer's convenience API
             * may fall back to the latest transform on future extrapolation.
             */
            const auto& buffer = static_cast<const autonomy::transform::tf2::BufferCore&>(
                *transform::Buffer::Instance());
            const auto tf = buffer.lookupTransform(map_frame, source_frame, stamp_ns);
            const auto& q = tf.transform.rotation;
            const auto& t = tf.transform.translation;
            rotation = Eigen::Quaterniond(q.w, q.x, q.y, q.z);
            translation = Eigen::Vector3d(t.x, t.y, t.z);
            if (!rotation.coeffs().allFinite() || rotation.squaredNorm() < 1e-12 ||
                !translation.allFinite()) return std::nullopt;
            rotation.normalize();
        } catch (const autonomy::transform::tf2::TransformException&) {
            return std::nullopt;
        }
    }
    const std::size_t count =
        static_cast<std::size_t>(bytes->width) * bytes->height;
    const double max_range =
        std::hypot(options_.terrain_range, options_.ceil_height) + 1.0;
    const double origin_x = x - options_.voxel_size * cols_ / 2.0;
    const double origin_y = y - options_.voxel_size * rows_ / 2.0;
    const double origin_z = z - options_.voxel_size * levels_ / 2.0;
    const double inv_voxel = 1.0 / options_.voxel_size;
    std::unordered_set<std::size_t> seen;
    seen.reserve(std::min(count, static_cast<std::size_t>(4096)));
    points.reserve(std::min(count, static_cast<std::size_t>(4096)));
    for (std::size_t i = 0; i < count; ++i) {
        const std::size_t base = (i / bytes->width) * bytes->row_step +
                                 (i % bytes->width) * bytes->point_step;
        const char* record = bytes->data.data() + base;
        Point3d point{
            LoadScalar(record + fx->offset, fx->scalar, bytes->big_endian),
            LoadScalar(record + fy->offset, fy->scalar, bytes->big_endian),
            LoadScalar(record + fz->offset, fz->scalar, bytes->big_endian)};
        if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
            !std::isfinite(point.z)) {
            continue;
        }
        if (source_frame != map_frame) {
            const Eigen::Vector3d world =
                rotation * Eigen::Vector3d(point.x, point.y, point.z) + translation;
            point = {world.x(), world.y(), world.z()};
        }
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
            continue;
        }
        const double dx = point.x - x;
        const double dy = point.y - y;
        const double dz = point.z - z;
        if (dx * dx + dy * dy + dz * dz > max_range * max_range) {
            continue;
        }
        const int ix =
            static_cast<int>(std::floor((point.x - origin_x) * inv_voxel));
        const int iy =
            static_cast<int>(std::floor((point.y - origin_y) * inv_voxel));
        const int iz =
            static_cast<int>(std::floor((point.z - origin_z) * inv_voxel));
        if (ix < 0 || iy < 0 || iz < 0 || ix >= cols_ || iy >= rows_ ||
            iz >= levels_) {
            continue;
        }
        const std::size_t key = FlatIndex(ix, iy, iz);
        if (!seen.insert(key).second) {
            continue;
        }
        points.push_back(point);
    }
    return points;
}

void ScanHandler::FeedPoints(const std::vector<Point3d>& points, bool as_scan) {
    std::lock_guard<std::mutex> lock(mutex_);
    last_clouds_[as_scan ? "__scan__" : "__obs__"] = {points, std::nullopt};
    ++sample_revision_;
    Rematerialize();
}

bool ScanHandler::IsScanChannel(const std::string& channel) const {
    return channel == "__scan__" ||
           (!options_.scan_channel.empty() && channel == options_.scan_channel);
}

void ScanHandler::Rematerialize() {
    std::memset(voxels_.data(), 0, voxels_.size());
    std::memset(planar_.data(), 0, planar_.size());
    occupied_xy_.clear();
    occupied_count_ = 0;
    last_scan_.clear();
    for (const auto& entry : last_clouds_) {
        if (IsScanChannel(entry.first)) {
            last_scan_ = entry.second.points;
            for (const auto& point : last_scan_) {
                MarkScan(point);
                /*
                 * FAR SetScanCloud calls SetRayCloud immediately after each
                 * scan point. Keeping that order lets a nearer point's ray
                 * mark a farther point's still-unmarked voxel as RAY; the
                 * later SCAN bit makes DynamicObstacles observable.
                 */
                MarkRay(point);
            }
            continue;
        }
        for (const auto& point : entry.second.points) {
            MarkObs(point);
        }
    }
}

void ScanHandler::RecordPlanar(int ix, int iy) {
    const std::uint32_t xy =
        static_cast<std::uint32_t>(iy) * static_cast<std::uint32_t>(cols_) +
        static_cast<std::uint32_t>(ix);
    if (planar_[xy] != 0) {
        return;
    }
    planar_[xy] = 1;
    occupied_xy_.push_back(xy);
}

void ScanHandler::MarkScan(const Point3d& point) {
    int ix = 0;
    int iy = 0;
    int iz = 0;
    if (!WorldToIndex(point, &ix, &iy, &iz)) {
        return;
    }
    const double range =
        std::hypot(point.x - robot_x_, point.y - robot_y_);
    const int lateral = static_cast<int>(std::ceil((range * kAngResX) /
                                                   options_.voxel_size / 2.0)) +
                        options_.inflate;
    const int vertical =
        static_cast<int>(std::ceil((range * kAngResY) / options_.voxel_size / 2.0));
    for (int dz = -vertical; dz <= vertical; ++dz) {
        for (int dy = -lateral; dy <= lateral; ++dy) {
            for (int dx = -lateral; dx <= lateral; ++dx) {
                const int x = ix + dx;
                const int y = iy + dy;
                const int z = iz + dz;
                if (x < 0 || y < 0 || z < 0 || x >= cols_ || y >= rows_ || z >= levels_) {
                    continue;
                }
                unsigned char& cell = voxels_[FlatIndex(x, y, z)];
                if ((cell & (kScan | kObs)) == 0) {
                    ++occupied_count_;
                    RecordPlanar(x, y);
                }
                cell = static_cast<unsigned char>(cell | kScan);
            }
        }
    }
}

void ScanHandler::MarkObs(const Point3d& point) {
    int ix = 0;
    int iy = 0;
    int iz = 0;
    if (!WorldToIndex(point, &ix, &iy, &iz)) {
        return;
    }
    unsigned char& cell = voxels_[FlatIndex(ix, iy, iz)];
    if ((cell & (kScan | kObs)) == 0) {
        ++occupied_count_;
        RecordPlanar(ix, iy);
    }
    cell = static_cast<unsigned char>(cell | kObs);
}

void ScanHandler::MarkRay(const Point3d& point) {
    int ix = 0;
    int iy = 0;
    int iz = 0;
    if (!WorldToIndex(point, &ix, &iy, &iz)) {
        return;
    }
    const int dx = ix - center_i_;
    const int dy = iy - center_j_;
    const int dz = iz - center_k_;
    const int steps = std::max({std::abs(dx), std::abs(dy), std::abs(dz)});
    if (steps < 1) {
        return;
    }
    for (int i = 1; i < steps; ++i) {
        const int x = center_i_ + dx * i / steps;
        const int y = center_j_ + dy * i / steps;
        const int z = center_k_ + dz * i / steps;
        if (x < 0 || y < 0 || z < 0 || x >= cols_ || y >= rows_ || z >= levels_) {
            break;
        }
        unsigned char& cell = voxels_[FlatIndex(x, y, z)];
        if ((cell & kScan) != 0) {
            break;
        }
        cell = static_cast<unsigned char>(cell | kRay);
    }
}

bool ScanHandler::WorldToIndex(const Point3d& point, int* ix, int* iy, int* iz) const {
    *ix = static_cast<int>(std::floor((point.x - origin_x_) / options_.voxel_size));
    *iy = static_cast<int>(std::floor((point.y - origin_y_) / options_.voxel_size));
    *iz = static_cast<int>(std::floor((point.z - origin_z_) / options_.voxel_size));
    return *ix >= 0 && *iy >= 0 && *iz >= 0 && *ix < cols_ && *iy < rows_ &&
           *iz < levels_;
}

std::size_t ScanHandler::FlatIndex(int ix, int iy, int iz) const {
    return static_cast<std::size_t>(iz) * rows_ * cols_ +
           static_cast<std::size_t>(iy) * cols_ + static_cast<std::size_t>(ix);
}

Point3d ScanHandler::IndexToWorld(int ix, int iy, int iz) const {
    return {origin_x_ + (ix + 0.5) * options_.voxel_size,
            origin_y_ + (iy + 0.5) * options_.voxel_size,
            origin_z_ + (iz + 0.5) * options_.voxel_size};
}

ScanHandler::PlanarSnapshot ScanHandler::PlanarOccupied() const {
    std::lock_guard<std::mutex> lock(mutex_);
    PlanarSnapshot snapshot;
    snapshot.sample_revision = sample_revision_;
    snapshot.occupied.reserve(occupied_xy_.size());
    for (const std::uint32_t xy : occupied_xy_) {
        const int x = static_cast<int>(xy % static_cast<std::uint32_t>(cols_));
        const int y = static_cast<int>(xy / static_cast<std::uint32_t>(cols_));
        const Point3d world = IndexToWorld(x, y, center_k_);
        snapshot.occupied.push_back({world.x, world.y, 0.0});
    }
    return snapshot;
}

std::vector<Point3d> ScanHandler::DynamicObstacles() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<Point3d> dynamic;
    for (const auto& point : last_scan_) {
        int ix = 0;
        int iy = 0;
        int iz = 0;
        if (!WorldToIndex(point, &ix, &iy, &iz)) {
            continue;
        }
        if ((voxels_[FlatIndex(ix, iy, iz)] & kRay) != 0) {
            dynamic.push_back(point);
        }
    }
    return dynamic;
}

bool ScanHandler::HasEvidence() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return occupied_count_ > 0;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
