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
 * @file scan_handler.hpp
 * @brief FAR ScanHandler: voxelize 3D lidar / RGB-D PointCloud2 into SCAN/OBS/RAY.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_SCAN_HANDLER_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_SCAN_HANDLER_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "autolink/common/macros.hpp"
#include "autonomy/planning/planner/far_planner/far_planner_constants.hpp"
#include "autonomy/planning/planner/far_planner/visibility_graph.hpp"

namespace automsgs {
namespace msgs {
namespace sensor_msgs {
class PointCloud2;
}  // namespace sensor_msgs
}  // namespace msgs
}  // namespace automsgs

namespace autolink {
class Node;
template <typename MessageT>
class Reader;
}  // namespace autolink

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @brief One world-frame (or robot-local) Cartesian sample.
 */
struct Point3d {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

/**
 * @brief FAR ScanHandlerParams expressed as native options.
 */
struct ScanHandlerOptions {
    // Horizontal half-width, metres.
    double terrain_range = kDefaultWideDistance;

    // Isotropic voxel edge, metres.
    double voxel_size = 0.15;

    // Vertical half-span around the robot, metres.
    double ceil_height = 2.0;

    // Extra SCAN voxels around a hit (FAR kObsInflate).
    int inflate = 1;

    // Surround obs PointCloud2 (3D lidar).
    std::string terrain_channel;

    // Current-scan PointCloud2; empty uses terrain.
    std::string scan_channel;

    // RGB-D PointCloud2, treated as local terrain.
    std::string rgbd_channel;
};

/**
 * @class autonomy::planning::planner::far_planner::ScanHandler
 * @brief Voxel occupancy of the current scan versus surrounding terrain.
 *
 * autodriver Lidar3d / PointCloudModule publish automsgs PointCloud2. This
 * class is the FAR ScanHandler equivalent: SCAN hits, surround OBS, and
 * RAY-traced dynamic obstacles. PoseFeeder-style Autolink readers are
 * optional; tests inject clouds through FeedCloud().
 */
class ScanHandler {
public:
    /**
     * @brief SharedPtr / ConstSharedPtr aliases and Class::make_shared().
     */
    AUTOLINK_SHARED_PTR_DEFINITIONS(ScanHandler)

    /**
     * @brief Disable copy construction and copy assignment.
     */
    DISALLOW_COPY_AND_ASSIGN(ScanHandler)

    /**
     * @brief Validate voxel geometry; readers are created by Start().
     */
    explicit ScanHandler(ScanHandlerOptions options = {});

    /**
     * @brief Tear down Autolink readers.
     */
    ~ScanHandler();

    /**
     * @brief Subscribe to the configured native PointCloud2 channels.
     * @param[in] node Autolink node used to create readers. Null selects manual ingestion.
     * @return True when all readers are ready or no readers are requested. False if a configured reader cannot be created.
     */
    bool Start(autolink::Node* node);

    /**
     * @brief Drop Autolink readers; retained voxels stay until Clear().
     */
    void Stop();

    /**
     * @return True while at least one Autolink reader is active.
     */
    bool IsRunning() const { return !readers_.empty(); }

    /**
     * @brief Recenter the scan lattice and expire stale live cloud samples.
     * @param[in] x Robot map X, in metres.
     * @param[in] y Robot map Y, in metres.
     * @param[in] z Robot map Z, in metres.
     * @param[in] yaw Compatibility argument. Cloud orientation is resolved from timestamped TF.
     */
    void SetRobotPose(double x, double y, double z, double yaw = 0.0);

    /**
     * @brief Zero every voxel (FAR ReInitGrids).
     */
    void Clear();

    /**
     * @brief Test / manual inject: same path as the PointCloud2 callback.
     * @param[in] channel Channel used to classify terrain vs scan vs RGB-D.
     * @param[in] cloud Shared PointCloud2; ignored when null.
     */
    void FeedCloud(const std::string& channel,
                   const std::shared_ptr<automsgs::msgs::sensor_msgs::PointCloud2>&
                       cloud);

    /**
     * @brief Ingest already-decoded Cartesian points.
     * @param[in] points World-frame samples.
     * @param[in] as_scan True marks SCAN+RAY; false marks surround OBS.
     */
    void FeedPoints(const std::vector<Point3d>& points, bool as_scan);

    /**
     * @brief Project SCAN/OBS voxels onto the XY plane for contour overlay.
     */
    struct PlanarSnapshot {
        std::vector<Pose2d> occupied;

        // Advances only when an input sample is accepted.
        std::uint64_t sample_revision = 0;
    };
    /**
     * @brief Capture planar occupancy and the accepted scan sample revision together.
     * @return An owned snapshot of occupied XY positions in the map frame.
     */
    PlanarSnapshot PlanarOccupied() const;

    /**
     * @brief Collect current scan points whose voxels are also marked by ray traversal.
     * @return Owned list of the detected samples in the map frame.
     */
    std::vector<Point3d> DynamicObstacles() const;

    /**
     * @brief Select the target frame and clear live samples when alignment changes.
     * @param[in] frame Frame used for subsequent cloud transformation.
     * @param[in] epoch Accepted map alignment epoch.
     */
    void SetMapFrame(const std::string& frame, std::uint64_t epoch);

    /**
     * @return True when at least one SCAN or OBS voxel is occupied.
     */
    bool HasEvidence() const;

    /**
     * @return Configured options.
     */
    const ScanHandlerOptions& options() const { return options_; }

private:
    enum VoxelBit : unsigned char {
        kEmpty = 0,
        kScan = 1,
        kObs = 2,
        kRay = 4,
    };

    using Cloud = automsgs::msgs::sensor_msgs::PointCloud2;

    /**
     * @brief Accept a fresh native cloud and refresh the local occupancy cache.
     * @param[in] channel Input channel used for timestamp ordering and scan classification.
     * @param[in] cloud Source cloud. Null, invalid or out-of-order clouds are ignored.
     */
    void HandleCloud(const std::string& channel, const std::shared_ptr<Cloud>& cloud);
    /**
     * @brief Validate the XYZ layout and transform one cloud into the map frame.
     * @param[in] cloud Timestamped source PointCloud2.
     * @param[in] map_frame Target frame for timestamped TF.
     * @param[in] robot Robot position used to clip and voxelize the local samples.
     * @return Decoded points, or std::nullopt for invalid layout or unavailable required TF.
     */
    std::optional<std::vector<Point3d>> ExtractWorldPoints(
        const Cloud& cloud, const std::string& map_frame, Point3d robot) const;
    /**
     * @brief Determine whether the channel feeds the current-scan layer.
     * @param[in] channel Configured input or internal injection label.
     * @return True when the channel is the configured scan input or the scan injection label.
     */
    bool IsScanChannel(const std::string& channel) const;
    void Rematerialize();
    void RecordPlanar(int ix, int iy);
    void MarkScan(const Point3d& point);
    void MarkObs(const Point3d& point);
    void MarkRay(const Point3d& point);
    /**
     * @brief Convert a world point into local voxel indices.
     * @param[in] point Point in the active map frame.
     * @param[out] ix X index, even when outside the lattice.
     * @param[out] iy Y index, even when outside the lattice.
     * @param[out] iz Z index, even when outside the lattice.
     * @return True when the resulting indices lie inside the lattice.
     */
    bool WorldToIndex(const Point3d& point, int* ix, int* iy, int* iz) const;
    /**
     * @brief Encode a local voxel coordinate as a flat array offset.
     * @param[in] ix Valid X index.
     * @param[in] iy Valid Y index.
     * @param[in] iz Valid Z index.
     * @return Zero-based offset into the voxel lattice.
     */
    std::size_t FlatIndex(int ix, int iy, int iz) const;
    /**
     * @brief Map a local voxel index to its center in world coordinates.
     * @param[in] ix Valid X index.
     * @param[in] iy Valid Y index.
     * @param[in] iz Valid Z index.
     * @return Voxel center in the active map frame.
     */
    Point3d IndexToWorld(int ix, int iy, int iz) const;

    // Configuration for cloud subscriptions and local voxelization.
    ScanHandlerOptions options_;

    // Serializes scan cache, alignment, robot pose, and voxel access.
    mutable std::mutex mutex_;

    // World X coordinate of the voxel lattice origin, in metres.
    double origin_x_ = 0.0;

    // World Y coordinate of the voxel lattice origin, in metres.
    double origin_y_ = 0.0;

    // World Z coordinate of the voxel lattice origin, in metres.
    double origin_z_ = 0.0;

    // Robot X coordinate in the map frame, in metres.
    double robot_x_ = 0.0;

    // Robot Y coordinate in the map frame, in metres.
    double robot_y_ = 0.0;

    // Robot Z coordinate in the map frame, in metres.
    double robot_z_ = 0.0;

    // Voxel lattice extent along the Y axis.
    int rows_ = 0;

    // Voxel lattice extent along the X axis.
    int cols_ = 0;

    // Voxel lattice extent along the Z axis.
    int levels_ = 0;

    // X index of the central voxel.
    int center_i_ = 0;

    // Y index of the central voxel.
    int center_j_ = 0;

    // Z index of the central voxel.
    int center_k_ = 0;

    // Per-voxel scan, obstacle, and ray flags.
    std::vector<unsigned char> voxels_;

    // XY occupancy flags used to deduplicate projected voxels.
    std::vector<unsigned char> planar_;

    // Flat XY indices of occupied cells.
    std::vector<std::uint32_t> occupied_xy_;

    // Number of occupied 3D voxels.
    std::size_t occupied_count_ = 0;

    // Current scan samples used to identify dynamic obstacles.
    std::vector<Point3d> last_scan_;

    struct CloudSample {
        std::vector<Point3d> points;
        std::optional<std::chrono::steady_clock::time_point> received_at;
    };

    // Latest accepted point sample for each input channel.
    std::unordered_map<std::string, CloudSample> last_clouds_;

    // Latest accepted acquisition timestamp for each input channel.
    std::unordered_map<std::string, std::uint64_t> last_stamps_;

    // Target frame used to transform incoming clouds.
    std::string map_frame_;

    // Current map alignment epoch.
    std::uint64_t map_epoch_ = 0;

    // Guard against accepting clouds decoded before an alignment change.
    std::uint64_t alignment_generation_ = 0;

    // Monotonic revision of accepted cloud or injected point samples.
    std::uint64_t sample_revision_ = 0;

    // Autolink subscriptions owned by the scan handler.
    std::vector<std::shared_ptr<autolink::Reader<Cloud>>> readers_;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

/*
 * AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_SCAN_HANDLER_HPP_
 */
#endif
