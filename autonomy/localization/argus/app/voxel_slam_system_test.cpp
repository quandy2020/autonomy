#include "voxel_slam_system.hpp"
#include "sensor/sensor_sync.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <thread>
#include <utility>
#include <vector>

namespace argus {
namespace app {
namespace {

sensor::PointCloudXYZI MakeRoomScan() {
  sensor::PointCloudXYZI cloud;
  int point_index = 0;
  constexpr int kSteps = 21;
  constexpr int kSurfaceCount = 9;
  constexpr float kHalfExtent = 4.0f;
  constexpr float kWall = 5.0f;
  auto add = [&](float x, float y, float z) {
    sensor::PointType point;
    point.x = x;
    point.y = y;
    point.z = z;
    point.intensity = 1.0f;
    point.curvature = 100.0f * static_cast<float>(point_index++) /
                      static_cast<float>(kSurfaceCount * kSteps * kSteps - 1);
    cloud.push_back(point);
  };
  for (int i = 0; i < kSteps; ++i) {
    const float a = -kHalfExtent + 2.0f * kHalfExtent * i / (kSteps - 1);
    for (int j = 0; j < kSteps; ++j) {
      const float b = -kHalfExtent + 2.0f * kHalfExtent * j / (kSteps - 1);
      add(-kWall, a, b);
      add(kWall, a, b);
      add(a, -kWall, b);
      add(a, kWall, b);
      add(a, b, -kWall);
      add(a, b, kWall);
      // Add non-axis-aligned structure so all rotational degrees of freedom
      // are observable to the motion-initialization degeneracy check.
      add(a, b, 0.35f * a + 0.20f * b);
      add(a, 0.30f * a + 0.25f * b, b);
      add(0.20f * a + 0.35f * b, a, b);
    }
  }
  return cloud;
}

SlamSystemConfig MakeVoxelTestConfig(const std::filesystem::path& directory) {
  SlamSystemConfig config = DefaultSlamSystemConfig();
  config.pipeline = "voxel_slam";
  config.components.clear();
  config.voxel_win_size = 3;
  config.voxel_thread_num = 1;
  config.voxel_down_size = 0.18;
  config.voxel_size = 1.0;
  // The synthetic cloud is an instantaneous scan; curvature is not a
  // per-point firing timestamp as it is for a real spinning LiDAR packet.
  config.voxel_points_have_timestamps = false;
  config.voxel_enable_loop = false;
  config.voxel_enable_gba = false;
  config.voxel_enable_local_ba = true;
  config.voxel_enable_triangle = false;
  config.voxel_save_path = directory.string();
  config.voxel_bagname = "synthetic_room";
  return config;
}

TEST(SensorSync, RetainsPendingScanForFreshOutput) {
  vxslam::frontend::SensorSync sync;
  auto cloud = std::make_shared<sensor::PointCloudXYZI>();
  sensor::PointType point;
  point.x = 1; point.y = 2; point.z = 3; point.curvature = 0;
  cloud->push_back(point); point.curvature = 100; cloud->push_back(point);
  sync.PushLidar(cloud, 10.0);
  auto imu = sensor::ImuData{}; imu.time = 10.01; sync.PushImu(imu);
  vxslam::frontend::LidarMeasureGroup waiting;
  EXPECT_FALSE(sync.HasReadyScan());
  EXPECT_FALSE(sync.Sync(waiting));
  imu.time = 10.11; sync.PushImu(imu);
  EXPECT_TRUE(sync.HasReadyScan());
  EXPECT_TRUE(sync.HasReadyScan());
  vxslam::frontend::LidarMeasureGroup ready;
  ASSERT_TRUE(sync.Sync(ready));
  EXPECT_FALSE(sync.HasReadyScan());
  ASSERT_TRUE(ready.lidar);
  EXPECT_EQ(ready.lidar->size(), 2u);
  EXPECT_NEAR(ready.lidar_frame_end_time, 10.1, 1e-9);
  vxslam::frontend::LidarMeasureGroup duplicate;
  EXPECT_FALSE(sync.Sync(duplicate));
}

TEST(SensorSync, WaitsForLatestFiringAcrossUnorderedPoints) {
  vxslam::frontend::SensorSync sync;
  auto cloud = std::make_shared<sensor::PointCloudXYZI>();
  for (float time : {0.0f, 100.0f, 20.0f}) {
    sensor::PointType point; point.x = 1; point.curvature = time;
    cloud->push_back(point);
  }
  sync.PushLidar(cloud, 10.0);
  sensor::ImuData imu; imu.time = 10.05; sync.PushImu(imu);
  vxslam::frontend::LidarMeasureGroup waiting;
  EXPECT_FALSE(sync.Sync(waiting));
  imu.time = 10.11; sync.PushImu(imu);
  vxslam::frontend::LidarMeasureGroup ready;
  ASSERT_TRUE(sync.Sync(ready));
  EXPECT_NEAR(ready.lidar_frame_end_time, 10.1, 1e-9);
}

TEST(SensorSync, DeskewedCloudUsesItsHeaderTime) {
  vxslam::frontend::SensorSync sync;
  sync.SetLidarPointTimingEnabled(false);
  auto cloud = std::make_shared<sensor::PointCloudXYZI>();
  sensor::PointType point;
  point.curvature = 75;  // Inferred firing time must be ignored.
  cloud->push_back(point);
  sync.PushLidar(cloud, 10.0);
  sensor::ImuData imu;
  imu.time = 9.99;
  sync.PushImu(imu);
  vxslam::frontend::LidarMeasureGroup ready;
  EXPECT_FALSE(sync.Sync(ready));
  imu.time = 10.01;
  sync.PushImu(imu);
  ASSERT_TRUE(sync.Sync(ready));
  EXPECT_DOUBLE_EQ(ready.lidar_frame_beg_time, 10.0);
  EXPECT_DOUBLE_EQ(ready.lidar_frame_end_time, 10.0);
  ASSERT_EQ(ready.measures.size(), 1u);
  ASSERT_EQ(ready.measures.front().imu.size(), 1u);
  EXPECT_DOUBLE_EQ(ready.measures.front().imu.front().time, 9.99);
}

TEST(SensorSync, ScanEndLookaheadRemainsQueuedForNextScan) {
  vxslam::frontend::SensorSync sync;
  sync.SetLidarPointTimingEnabled(false);
  auto cloud = std::make_shared<sensor::PointCloudXYZI>();
  cloud->push_back(sensor::PointType{});
  sync.PushLidar(cloud, 10.0);
  sync.PushLidar(cloud, 10.02);
  for (double time : {9.99, 10.01, 10.02}) {
    sensor::ImuData sample;
    sample.time = time;
    sync.PushImu(sample);
  }
  vxslam::frontend::LidarMeasureGroup first;
  ASSERT_TRUE(sync.Sync(first));
  ASSERT_EQ(first.measures.size(), 1u);
  ASSERT_EQ(first.measures.front().imu.size(), 1u);
  EXPECT_DOUBLE_EQ(first.measures.front().imu.back().time, 9.99);
  ASSERT_TRUE(first.measures.front().imu_after_end);
  EXPECT_DOUBLE_EQ(first.measures.front().imu_after_end->time, 10.01);

  vxslam::frontend::LidarMeasureGroup next;
  ASSERT_TRUE(sync.Sync(next));
  ASSERT_EQ(next.measures.size(), 1u);
  ASSERT_EQ(next.measures.front().imu.size(), 2u);
  EXPECT_DOUBLE_EQ(next.measures.front().imu.front().time, 10.01);
  EXPECT_DOUBLE_EQ(next.measures.front().imu.back().time, 10.02);
  EXPECT_FALSE(next.measures.front().imu_after_end);
}

TEST(SensorSync, LidarOnlyDoesNotWaitForImu) {
  vxslam::frontend::SensorSync sync;
  sync.SetSlamMode(vxslam::frontend::kOnlyLo);
  auto cloud = std::make_shared<sensor::PointCloudXYZI>();
  sensor::PointType point;
  point.curvature = 0;
  cloud->push_back(point);
  sync.PushLidar(cloud, 10.0);
  vxslam::frontend::LidarMeasureGroup ready;
  ASSERT_TRUE(sync.Sync(ready));
  ASSERT_TRUE(ready.lidar);
  EXPECT_EQ(ready.lidar->size(), 1u);
  EXPECT_NEAR(ready.lidar_frame_end_time, 10.1, 1e-9);
  vxslam::frontend::LidarMeasureGroup duplicate;
  EXPECT_FALSE(sync.Sync(duplicate));
}

TEST(SensorSync, EmptyScanDoesNotBlockSparseValidScan) {
  vxslam::frontend::SensorSync sync;
  sync.PushLidar(std::make_shared<sensor::PointCloudXYZI>(), 9.0);
  auto cloud = std::make_shared<sensor::PointCloudXYZI>();
  sensor::PointType point;
  point.curvature = 0;
  cloud->push_back(point);
  sync.PushLidar(cloud, 10.0);
  sensor::ImuData imu;
  imu.time = 10.11;
  sync.PushImu(imu);
  vxslam::frontend::LidarMeasureGroup ready;
  ASSERT_TRUE(sync.Sync(ready));
  EXPECT_NEAR(ready.lidar_frame_beg_time, 10.0, 1e-9);
  EXPECT_EQ(ready.lidar->size(), 1u);
}

TEST(SensorSync, ConcurrentProducersPreserveOrderedSingleConsumption) {
  vxslam::frontend::SensorSync sync;
  constexpr int kScans = 200;
  std::atomic<bool> lidar_done{false};
  std::atomic<bool> imu_done{false};
  auto cloud = std::make_shared<sensor::PointCloudXYZI>();
  sensor::PointType point;
  point.curvature = 0;
  cloud->push_back(point);
  point.curvature = 5;
  cloud->push_back(point);
  std::thread lidar([&] {
    for (int i = 0; i < kScans; ++i) {
      sync.PushLidar(cloud, 100.0 + 0.01 * i);
    }
    lidar_done = true;
  });
  std::thread imu([&] {
    for (int i = 0; i <= 20 * kScans; ++i) {
      sensor::ImuData sample;
      sample.time = 100.0 + 0.0005 * i;
      sync.PushImu(sample);
    }
    imu_done = true;
  });
  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::seconds(5);
  int consumed = 0;
  bool ordered = true;
  while (std::chrono::steady_clock::now() < deadline) {
    vxslam::frontend::LidarMeasureGroup package;
    if (sync.Sync(package)) {
      ordered = ordered && package.lidar == cloud &&
          std::abs(package.lidar_frame_beg_time -
                   (100.0 + 0.01 * consumed)) < 1e-9;
      ++consumed;
    } else if (lidar_done && imu_done) {
      break;
    } else {
      std::this_thread::yield();
    }
  }
  lidar.join();
  imu.join();
  EXPECT_EQ(consumed, kScans);
  EXPECT_TRUE(ordered);
  vxslam::frontend::LidarMeasureGroup duplicate;
  EXPECT_FALSE(sync.Sync(duplicate));
}

TEST(VoxelSlamSystem, InitializesAndProcessesSyntheticRoom) {
  const std::filesystem::path directory =
      std::filesystem::temp_directory_path() / "argus_voxel_system_e2e";
  std::filesystem::remove_all(directory);
  std::filesystem::create_directories(directory);

  VoxelSlamSystem system(MakeVoxelTestConfig(directory));
  ASSERT_TRUE(system.Start());
  EXPECT_FALSE(system.initialized());
  const sensor::PointCloudXYZI cloud = MakeRoomScan();
  ASSERT_GT(cloud.size(), 1000u);

  constexpr double kImuStep = 0.005;
  constexpr double kYawRate = 0.2;
  double imu_time = 0.0;
  for (int scan_index = 0; scan_index < 10; ++scan_index) {
    const double scan_time = 0.2 * scan_index;
    while (imu_time <= scan_time + kImuStep) {
      sensor::ImuData imu;
      imu.time = imu_time;
      imu.linear_acceleration = Eigen::Vector3d(0.0, 0.0, 9.81);
      imu.angular_velocity.z() = kYawRate;
      system.AddImu(imu);
      imu_time += kImuStep;
    }
    // Simulate constant-velocity sensor motion through the static room.  A
    // sequence of identical poses is intentionally rejected by Voxel-SLAM's
    // motion initializer as geometrically degenerate.
    sensor::PointCloudXYZI moving_cloud = cloud;
    const double yaw = kYawRate * scan_time;
    const Eigen::Matrix3d world_from_sensor =
        Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Vector3d sensor_position(0.15 * scan_index,
                                          0.03 * scan_index, 0.0);
    for (sensor::PointType& point : moving_cloud.points) {
      const Eigen::Vector3d world_point(point.x, point.y, point.z);
      const Eigen::Vector3d sensor_point =
          world_from_sensor.transpose() * (world_point - sensor_position);
      point.x = static_cast<float>(sensor_point.x());
      point.y = static_cast<float>(sensor_point.y());
      point.z = static_cast<float>(sensor_point.z());
    }
    ASSERT_TRUE(system.AddScan(moving_cloud, scan_time));
  }

  ASSERT_TRUE(system.initialized());
  ASSERT_FALSE(system.trajectory().empty());
  EXPECT_TRUE(system.trajectory().back().p.allFinite());
  EXPECT_NEAR(system.trajectory().back().g.norm(), 9.81, 0.2);

  const auto make_tagged_scan = [&](double time, float intensity) {
    auto scan = cloud;
    const Eigen::Matrix3d rotation =
        Eigen::AngleAxisd(kYawRate * time, Eigen::Vector3d::UnitZ())
            .toRotationMatrix();
    for (sensor::PointType& point : scan.points) {
      const Eigen::Vector3d world(point.x, point.y, point.z);
      const Eigen::Vector3d local = rotation.transpose() *
          (world - Eigen::Vector3d(0.75, 0.15, 0) * time);
      point.x = static_cast<float>(local.x());
      point.y = static_cast<float>(local.y());
      point.z = static_cast<float>(local.z());
      point.intensity = intensity;
    }
    return scan;
  };
  const auto push_imu_until = [&](double time) {
    while (imu_time <= time + kImuStep) {
      sensor::ImuData imu;
      imu.time = imu_time;
      imu.linear_acceleration = Eigen::Vector3d(0, 0, 9.81);
      imu.angular_velocity.z() = kYawRate;
      system.AddImu(imu);
      imu_time += kImuStep;
    }
  };

  std::vector<std::pair<double, float>> observations;
  system.SetPoseObserver([&] {
    const double time = system.trajectory().back().t;
    const auto* scan = system.DeskewedScanAt(time);
    ASSERT_NE(scan, nullptr);
    ASSERT_FALSE(scan->empty());
    const float tag = scan->points.front().intensity;
    for (const auto& point : scan->points) EXPECT_FLOAT_EQ(point.intensity, tag);
    observations.emplace_back(time, tag);
  });

  const double before_pending = system.trajectory().back().t;
  constexpr double kFirstPending = 2.0;
  constexpr double kSecondPending = 2.2;
  constexpr double kThirdPending = 2.4;
  ASSERT_TRUE(system.AddScan(make_tagged_scan(kFirstPending, 21), kFirstPending));
  ASSERT_TRUE(system.AddScan(make_tagged_scan(kSecondPending, 89), kSecondPending));
  EXPECT_DOUBLE_EQ(system.trajectory().back().t, before_pending);
  EXPECT_TRUE(observations.empty());
  EXPECT_EQ(system.DeskewedScanAt(kFirstPending), nullptr);

  push_imu_until(2.3);
  // A single callback drains the two ready scans. Both pose observers must
  // see the individual state and scan, in order, even though this scan waits.
  ASSERT_TRUE(system.AddScan(make_tagged_scan(kThirdPending, 40), kThirdPending));
  ASSERT_EQ(observations.size(), 2u);
  EXPECT_EQ(observations[0], std::make_pair(kFirstPending, 21.0f));
  EXPECT_EQ(observations[1], std::make_pair(kSecondPending, 89.0f));
  EXPECT_DOUBLE_EQ(system.trajectory().back().t, kSecondPending);
  EXPECT_EQ(system.DeskewedScanAt(kThirdPending), nullptr);

  push_imu_until(2.5);
  ASSERT_EQ(observations.size(), 2u);
  std::string error;
  ASSERT_TRUE(system.Stop(&error)) << error;
  // Shutdown flushes the newest sweep even without another LiDAR callback.
  ASSERT_EQ(observations.size(), 3u);
  EXPECT_EQ(observations.back(), std::make_pair(kThirdPending, 40.0f));
  EXPECT_DOUBLE_EQ(system.trajectory().back().t, kThirdPending);
  EXPECT_TRUE(system.WriteTrajectory((directory / "trajectory.tum").string()));
#if defined(__linux__)
  if (std::filesystem::exists("/dev/full")) {
    // A short trajectory fits in the stream buffer. The write failure may
    // only surface when the output file is closed.
    EXPECT_FALSE(system.WriteTrajectory("/dev/full"));
  }
#endif
  std::filesystem::remove_all(directory);
}

}  // namespace
}  // namespace app
}  // namespace argus
