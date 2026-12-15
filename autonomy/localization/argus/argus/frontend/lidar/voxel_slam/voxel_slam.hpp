/*
 * Copyright 2026 The Openbot Authors
 */
#ifndef ARGUS_VXSLAM_ODOMETRY_HPP_
#define ARGUS_VXSLAM_ODOMETRY_HPP_

#include <atomic>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "backend/global_mapping/previous_map.hpp"
#include "backend/loop_closure/lidar/triangle_descriptor/triangle_detector.hpp"
#include "common/thread_pool.hpp"
#include "frontend/lidar/imu/imu_ekf.hpp"
#include "frontend/lidar/imu/imu_preintegration.hpp"
#include "frontend/lidar/imu/imu_state.hpp"
#include "frontend/lidar/initialization/initialization.hpp"
#include "frontend/lidar/local_mapping/li_ba_optimizer.hpp"
#include "frontend/lidar/local_mapping/lidar_factor.hpp"
#include "frontend/lidar/odometry/kdtree_odom.hpp"
#include "frontend/lidar/odometry/lidar_vendor.hpp"
#include "frontend/lidar/odometry/point_var.hpp"
#include "frontend/lidar/odometry/scan_pose.hpp"
#include "frontend/lidar/voxel_slam/odometry_interface.hpp"
#include "frontend/lidar/voxel_slam/voxel_slam_config.hpp"
#include "map/voxel/sliding_octree.hpp"
#include "map/voxel/voxel_key_hash.hpp"
#include "optimization/voxel/pose_graph.hpp"
#include "sensor/sensor_sync.hpp"

namespace argus {
namespace vxslam {

/** @brief Voxel-SLAM pipeline: init → EKF odom → LI-BA → loop → GBA. */
class Odometry : public ::argus::odometry::OdometryInterface {
 public:
  ARGUS_SHARED_PTR_DEFINITIONS(Odometry);

  Odometry();
  explicit Odometry(const OdometryConfig& config);
  ~Odometry() override;

  void SetConfig(const OdometryConfig& config);
  void Initialize();

  void AddLidar(const sensor::PointCloudXYZI::Ptr& cloud,
                double header_time) override;
  // Read the input synchronously. The sensor queue owns the filtered scan.
  void AddLidar(const sensor::PointCloudXYZI& cloud, double header_time);
  void AddImu(const sensor::ImuData& imu) override;
  bool Process(::argus::odometry::OdometryOutput* out) override;
  const frontend::StatesGroup& state() const override;

  void RequestFinishGba();
  /** @brief True once after degrade archives the current session (elevator reset). */
  bool ConsumeSessionReset() { return session_reset_.exchange(false); }
  /** @brief True once after the finish-triggered top-down GBA completes. */
  bool ConsumeGbaCompleted() { return gba_completed_.exchange(false); }
  /** @brief True once after online ISAM2 snaps the current session (video ~2:00). */
  bool ConsumeLoopUpdate() { return loop_update_.exchange(false); }
  /** @brief Drain GBA and save the session; false if optimization or saving fails. */
  bool Finalize(std::string* error = nullptr);
  /** @brief Snapshot map keyframes in the world frame. */
  sensor::PointCloudXYZI GlobalMapSnapshot() const;
  /** @brief Snapshot the optimized poses retained for loop keyframes. */
  std::vector<ImuState> KeyframePoseSnapshot() const;

  /**
   * @brief Live sliding window, every 3rd point. `/map_cmap` uses
   *        @ref CurrentMapSnapshot so Autoviz can show a growing session
   *        without Decay stacking.
   */
  sensor::PointCloudXYZI LocalMapSnapshot() const;
  /** @brief Current-session keyframes + sliding window (Voxel-SLAM `/map_cmap`). */
  sensor::PointCloudXYZI CurrentMapSnapshot() const;
  std::vector<ImuState> PathSnapshot() const;
  sensor::PointCloudXYZI PreviousMapSnapshot() const;
  sensor::PointCloudXYZI PreviousPathCloudSnapshot() const;

  /** @brief Rebuild local map after loop pose correction. */
  void ApplyLoopUpdate();

  /** @brief True only after successful motion initialization, until reset. */
  bool tracking_ready() const { return system_ready_ && !motion_init_flag_; }
  bool HasReadyScan() const { return sync_.HasReadyScan(); }

  ImuState x_curr() const { return x_curr_; }
  int degrade_count() const { return degrade_cnt_; }
  int session_id() const { return cur_session_id_; }
  int previous_session_count() const {
    return static_cast<int>(prev_sessions_.size());
  }

 private:
  OdometryConfig config_;
  frontend::SensorSync sync_;
  ImuEkf imu_ekf_;
  KdTreeOdom kd_odom_;
  ImuState x_curr_;
  ImuState extrin_;
  frontend::StatesGroup state_mirror_;

  std::unordered_map<VoxelKey, SlidingOctree*> feat_map_;
  std::unordered_map<VoxelKey, SlidingOctree*> feat_map_slide_;
  // Sequential map updates and the first recut worker share this free list.
  // Copying it would allow two voxels to acquire the same FrameWindow.
  std::vector<std::vector<FrameWindow*>> sws_;
  std::vector<ImuState> x_buf_;
  std::deque<ImuPreintegration*> imu_pres_;
  // Integrates from the last accepted window state across skipped scans.
  std::unique_ptr<ImuPreintegration> pending_imu_preintegration_;
  std::vector<PointVarListPtr> pvec_buf_;
  std::unique_ptr<common::ThreadPool> local_mapping_thread_pool_;
  // Retained until the next sliding-window marginalization. Octree nodes keep
  // indices into this exact optimized factor collection.
  std::unique_ptr<LidarFactor> optimized_local_factors_;

  MotionInitInput init_buf_;
  double tracking_leaf_size_ = 0.5;
  int motion_init_flag_ = 1;
  int win_count_ = 0;
  std::vector<int> mp_;
  int degrade_cnt_ = 0;
  /** Voxel-SLAM `imupre_scale_gravity`: first successful IMU init only. */
  double imu_pre_scale_gravity_ = 1.0;
  bool imu_pre_scale_initialized_ = false;
  int keyframe_id_ = 0;
  double jour_ = 0.0;
  bool initialized_ = false;
  bool system_ready_ = false;

  std::unique_ptr<loop_closure::triangle::TriangleDetector> triangle_;
  /** @brief Gauss–Newton fallback when GTSAM ISAM2 is unavailable. */
  backend::PoseGraph pose_graph_;

  std::vector<ScanPosePtr> scan_poses_;
  std::vector<Keyframe*> keyframes_;
  int history_kfsize_ = 0;
  std::vector<PreviousMapSession> prev_sessions_;
  PgoEdges lp_edges_;
  PgoEdges gba_edges1_;
  PgoEdges gba_edges2_;

  /** @brief Bottom-up HBA local window + submap buffer. */
  std::deque<int> gba_local_ids_;
  std::vector<Keyframe*> gba_submaps_;
  int cur_session_id_ = 0;
  double session_jour_ = 0.0;

  /** @brief Per-session counters (Voxel-SLAM relc_counts / jours). */
  std::vector<int> relc_counts_;
  std::vector<double> jours_;
  ImuState x_key_;
  bool x_key_init_ = false;
  /** @brief 1=rotate gravity on next loop apply; 2=force Gravity LI-BA. */
  int g_update_ = 0;
  Eigen::Matrix<double, 6, 1> last_scan_v6_ =
      Eigen::Matrix<double, 6, 1>::Constant(1e-4);

  std::thread gba_thread_;
  std::thread loop_thread_;
  mutable std::mutex map_mutex_;
  std::mutex loop_mutex_;
  std::condition_variable gba_cv_;
  std::condition_variable loop_cv_;
  // Guarded by map_mutex_ together with the keyframe queue.
  bool gba_finish_requested_ = false;
  bool gba_stop_requested_ = false;
  std::atomic<bool> session_reset_{false};
  std::atomic<bool> gba_completed_{false};
  std::atomic<bool> loop_update_{false};
  std::atomic<bool> loop_stop_{false};
  /** @brief 1 = odometry must apply pending loop dx (Voxel-SLAM `loop_detect`). */
  std::atomic<int> loop_detect_{0};
  /** @brief 1 = loop worker archives the current session (`reset_flag`). */
  std::atomic<int> reset_flag_{0};
  std::deque<ScanPosePtr> buf_lba2loop_;
  /** @brief Pending LBA scans flushed into the old session on `reset_flag`. */
  std::deque<ScanPosePtr> buf_lba2loop_tem_;
  ImuState pending_loop_dx_;
  // The GBA worker writes this result; Finalize reads it after joining.
  bool global_optimization_succeeded_ = true;
  /** False after a failed online PGO so the first session merge is retried. */
  bool online_pgo_ok_ = true;
  /** True after a successful cross-session PGO; path/map may merge sessions. */
  bool sessions_pgo_aligned_ = false;

  void ApplyConfigGlobals();
  void ShutdownWorkers();
  void ShutdownGba();
  void ClearImuPreintegrations();
  bool SaveSession(std::string* error);
  /** Voxel-SLAM `system_reset`: LIO window only; loop thread archives. */
  void ResetLocalTracking();
  /**
   * Voxel-SLAM degrade: LIO `system_reset` + swap `buf_lba2loop` into tem +
   * `reset_flag` for the loop worker.
   */
  void SystemReset(const std::deque<sensor::ImuData>& imus);
  void ResetLocalTrackingLocked();
  /**
   * Voxel-SLAM `system_reset` IMU: `IMU_init` on the current scan, keep
   * `init_flag`, reuse first-session gravity scale.
   */
  void ResetImuWithScan(const std::deque<sensor::ImuData>& imus);
  /** Voxel-SLAM `multi_margi` after LocalBA + loop enqueue. */
  void MarginalizeOldestFrame();
  /** Voxel-SLAM `thd_loop_closure` `reset_flag` session split. */
  void ArchiveSessionOnLoopThread();
  bool LioStateEstimation(PointVarListPtr pvec);
  void LocalBaIfReady();
  void EnqueueLoopScan();
  void LoopWorker();
  void ProcessLoopScan(const ScanPosePtr& bl, std::deque<ScanPosePtr>* bl_local,
                       int* buf_base, ImuState* loop_x_key,
                       bool* loop_x_key_init);
  void SubmitLoopKeyframe(const sensor::PointCloudXYZI& body_cloud,
                          const ImuState& xc, int local_id);
  void ApplyPendingLoopUpdate();
  /** @return true if online ISAM2 should run (Voxel-SLAM isOpt). */
  bool TrySessionLoops(
      const sensor::PointCloudXYZI& plane_src,
      const std::vector<loop_closure::triangle::TriangleDescriptor>& stds,
      int query_id, const ImuState& xc, double smp_jour);
  void RunOnlineLoopIsam2();
  void EnsureSessionCounters();
  void GbaWorker();
  bool RunTopDownPgo(bool inject_loops = true);
  void SyncStateMirror();
  bool TryMotionInit(::argus::odometry::OdometryOutput* out,
                     const std::deque<sensor::ImuData>& unscaled_imus);
  void LoadPreviousMaps();
};

}  // namespace vxslam
}  // namespace argus

#endif
