/*
 * Copyright 2026 The Openbot Authors
 */
#include "frontend/lidar/voxel_slam/voxel_slam.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <thread>

#include "backend/global_mapping/gtsam_pgo.hpp"
#include "backend/loop_closure/lidar/loop_update.hpp"
#include "common/math/so3.hpp"
#include "frontend/lidar/odometry/downsample.hpp"
#include "frontend/lidar/odometry/normal_icp.hpp"
#include "frontend/lidar/odometry/point_cov.hpp"
#include "glog/logging.h"
#include "map/voxel/hierarchical_bundle_adjustment.hpp"
#include "map/voxel/keyframe_load.hpp"
#include "map/voxel/map_ops.hpp"
#include "map/voxel/serialization/voxel_map_serializer.hpp"
#include "optimization/voxel/pose_graph.hpp"

namespace argus {
namespace vxslam {
namespace {

// Translational IMU residuals contain R_i^T g and the accelerometer
// bias in the same frame. Information in the mean body Jacobian can be
// absorbed by a constant bias. Test the centered Jacobians on the tangent
// plane of the fixed gravity magnitude before solving for its direction.
void ReleaseWindowPools(std::vector<std::vector<FrameWindow*>>& pools) {
  for (auto& pool : pools) {
    for (FrameWindow* window : pool) {
      delete window;
    }
    pool.clear();
  }
}

}  // namespace

Odometry::Odometry() : Odometry(OdometryConfig{}) {}

Odometry::Odometry(const OdometryConfig& config) : config_(config) {}

Odometry::~Odometry() {
  ShutdownWorkers();
  ClearImuPreintegrations();
  for (auto& kv : feat_map_) {
    delete kv.second;
  }
  feat_map_.clear();
  ReleaseWindowPools(sws_);
  for (Keyframe* kf : keyframes_) {
    delete kf;
  }
  keyframes_.clear();
  for (PreviousMapSession& s : prev_sessions_) {
    for (Keyframe* kf : s.keyframes) {
      delete kf;
    }
    s.keyframes.clear();
  }
  prev_sessions_.clear();
  for (Keyframe* smp : gba_submaps_) {
    delete smp;
  }
  gba_submaps_.clear();
  if (!mp_.empty() && mp == mp_.data()) {
    mp = nullptr;
  }
}

void Odometry::ShutdownWorkers() {
  for (int n = 0; n < 2000; ++n) {
    if (loop_detect_.exchange(0) == 1) {
      ApplyPendingLoopUpdate();
    }
    bool empty = false;
    {
      std::lock_guard<std::mutex> lock(loop_mutex_);
      empty = buf_lba2loop_.empty() && buf_lba2loop_tem_.empty() &&
              reset_flag_.load() == 0;
    }
    if (empty) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  loop_stop_.store(true);
  loop_cv_.notify_all();
  if (loop_thread_.joinable()) {
    loop_thread_.join();
  }
  if (loop_detect_.exchange(0) == 1) {
    ApplyPendingLoopUpdate();
  }
  ShutdownGba();
}

void Odometry::ShutdownGba() {
  if (!gba_thread_.joinable()) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(map_mutex_);
    gba_finish_requested_ = true;
    gba_stop_requested_ = true;
  }
  gba_cv_.notify_one();
  gba_thread_.join();
}

void Odometry::ClearImuPreintegrations() {
  pending_imu_preintegration_.reset();
  for (ImuPreintegration* preintegration : imu_pres_) {
    delete preintegration;
  }
  imu_pres_.clear();
}

bool Odometry::Finalize(std::string* error) {
  ShutdownWorkers();
  if (!global_optimization_succeeded_) {
    if (error != nullptr) *error = "top-down pose graph optimization failed";
    return false;
  }
  return SaveSession(error);
}

sensor::PointCloudXYZI Odometry::GlobalMapSnapshot() const {
  sensor::PointCloudXYZI map;
  std::lock_guard<std::mutex> lock(map_mutex_);
  const auto append_session = [&map](const std::vector<Keyframe*>& keyframes) {
    for (const Keyframe* keyframe : keyframes) {
      if (keyframe == nullptr || !keyframe->plptr) {
        continue;
      }
      const Eigen::Matrix3d& rotation = keyframe->x0.R;
      const Eigen::Vector3d& translation = keyframe->x0.p;
      for (const PointType& point : keyframe->plptr->points) {
        const Eigen::Vector3d world =
            rotation * Eigen::Vector3d(point.x, point.y, point.z) + translation;
        PointType output = point;
        output.x = static_cast<float>(world.x());
        output.y = static_cast<float>(world.y());
        output.z = static_cast<float>(world.z());
        map.push_back(output);
      }
    }
  };
  for (const PreviousMapSession& session : prev_sessions_) {
    append_session(session.keyframes);
  }
  append_session(keyframes_);
  return map;
}

std::vector<ImuState> Odometry::KeyframePoseSnapshot() const {
  std::vector<ImuState> poses;
  std::lock_guard<std::mutex> lock(map_mutex_);
  poses.reserve(scan_poses_.size());
  for (const ScanPosePtr& scan : scan_poses_) {
    if (scan) {
      poses.push_back(scan->x);
    }
  }
  return poses;
}

namespace {

void AppendPose(sensor::PointCloudXYZI* cloud, const Eigen::Vector3d& p,
                float intensity) {
  if (cloud == nullptr || !p.allFinite()) {
    return;
  }
  sensor::PointType point;
  point.x = static_cast<float>(p.x());
  point.y = static_cast<float>(p.y());
  point.z = static_cast<float>(p.z());
  point.intensity = intensity;
  cloud->push_back(point);
}

void AppendSessionPath(sensor::PointCloudXYZI* cloud,
                       const std::vector<ScanPosePtr>& poses, float intensity) {
  for (const ScanPosePtr& scan : poses) {
    if (scan) {
      AppendPose(cloud, scan->x.p, intensity);
    }
  }
}

void AppendKeyframeMap(sensor::PointCloudXYZI* cloud,
                       const std::vector<Keyframe*>& keyframes,
                       float intensity, int jump) {
  if (cloud == nullptr) {
    return;
  }
  const int stride = std::max(1, jump);
  for (const Keyframe* keyframe : keyframes) {
    if (keyframe == nullptr || !keyframe->plptr) {
      continue;
    }
    const Eigen::Matrix3d& rotation = keyframe->x0.R;
    const Eigen::Vector3d& translation = keyframe->x0.p;
    const auto& points = keyframe->plptr->points;
    for (std::size_t j = 0; j < points.size(); j += static_cast<std::size_t>(stride)) {
      const sensor::PointType& point = points[j];
      const Eigen::Vector3d world =
          rotation * Eigen::Vector3d(point.x, point.y, point.z) + translation;
      sensor::PointType output = point;
      output.x = static_cast<float>(world.x());
      output.y = static_cast<float>(world.y());
      output.z = static_cast<float>(world.z());
      output.intensity = intensity;
      cloud->push_back(output);
    }
  }
}

sensor::PointCloudXYZI BuildWindowSnapshot(
    const std::vector<PointVarListPtr>& pvec_buf,
    const std::vector<ImuState>& x_buf, int win_count, float intensity) {
  sensor::PointCloudXYZI map;
  constexpr int kStride = 3;
  const int n = std::min(win_count, static_cast<int>(pvec_buf.size()));
  for (int i = 0; i < n; ++i) {
    const PointVarListPtr& points = pvec_buf[static_cast<size_t>(i)];
    if (!points) {
      continue;
    }
    const ImuState& state = x_buf[static_cast<size_t>(i)];
    for (std::size_t j = 0; j < points->size(); j += kStride) {
      const Eigen::Vector3d world = state.R * (*points)[j].pnt + state.p;
      AppendPose(&map, world, intensity);
    }
  }
  return map;
}

}  // namespace

sensor::PointCloudXYZI Odometry::LocalMapSnapshot() const {
  std::lock_guard<std::mutex> lock(map_mutex_);
  return BuildWindowSnapshot(pvec_buf_, x_buf_, win_count_,
                             static_cast<float>(cur_session_id_));
}

sensor::PointCloudXYZI Odometry::CurrentMapSnapshot() const {
  std::lock_guard<std::mutex> lock(map_mutex_);
  sensor::PointCloudXYZI map = BuildWindowSnapshot(
      pvec_buf_, x_buf_, win_count_, static_cast<float>(cur_session_id_));
  AppendKeyframeMap(&map, keyframes_, static_cast<float>(cur_session_id_), 1);
  return map;
}

std::vector<ImuState> Odometry::PathSnapshot() const {
  std::vector<ImuState> poses;
  {
    std::lock_guard<std::mutex> lock(map_mutex_);
    if (sessions_pgo_aligned_) {
      std::size_t n = scan_poses_.size() + 1;
      for (const PreviousMapSession& session : prev_sessions_) {
        n += session.scan_poses.size();
      }
      poses.reserve(n);
      for (const PreviousMapSession& session : prev_sessions_) {
        for (const ScanPosePtr& scan : session.scan_poses) {
          if (scan) {
            poses.push_back(scan->x);
          }
        }
      }
    } else {
      poses.reserve(scan_poses_.size() + 1);
    }
    for (const ScanPosePtr& scan : scan_poses_) {
      if (scan) {
        poses.push_back(scan->x);
      }
    }
  }
  if (win_count_ > 0 && win_count_ <= static_cast<int>(x_buf_.size())) {
    poses.push_back(x_buf_[static_cast<size_t>(win_count_ - 1)]);
  } else if (x_curr_.p.allFinite()) {
    poses.push_back(x_curr_);
  }
  return poses;
}

sensor::PointCloudXYZI Odometry::PreviousMapSnapshot() const {
  sensor::PointCloudXYZI map;
  std::lock_guard<std::mutex> lock(map_mutex_);
  std::size_t psize = 0;
  for (const PreviousMapSession& session : prev_sessions_) {
    for (const Keyframe* keyframe : session.keyframes) {
      if (keyframe != nullptr && keyframe->plptr) {
        psize += keyframe->plptr->size();
      }
    }
  }
  map.points.reserve(psize);
  for (std::size_t i = 0; i < prev_sessions_.size(); ++i) {
    AppendKeyframeMap(&map, prev_sessions_[i].keyframes,
                      static_cast<float>(i), 1);
  }
  return map;
}

sensor::PointCloudXYZI Odometry::PreviousPathCloudSnapshot() const {
  sensor::PointCloudXYZI path;
  std::lock_guard<std::mutex> lock(map_mutex_);
  for (std::size_t i = 0; i < prev_sessions_.size(); ++i) {
    AppendSessionPath(&path, prev_sessions_[i].scan_poses,
                      static_cast<float>(i));
  }
  return path;
}

void Odometry::SetConfig(const OdometryConfig& config) { config_ = config; }

void Odometry::ApplyConfigGlobals() {
  voxel_size = config_.voxel_size;
  min_eigen_value = config_.min_eigen_value;
  max_layer = config_.max_layer;
  imu_coef = config_.imu_coef;
  min_ba_point = config_.minimum_bundle_adjustment_points;
  plane_eigenvalue_thresholds = config_.plane_eigenvalue_thresholds;
  while (static_cast<int>(plane_eigenvalue_thresholds.size()) <
         config_.max_layer + 1) {
    plane_eigenvalue_thresholds.push_back(1.0);
  }
  for (double& v : plane_eigenvalue_thresholds) {
    if (v > 1e-9) {
      v = 1.0 / v;
    }
  }
  min_point = Eigen::Vector4d(5, 5, 5, 5);
}

void Odometry::Initialize() {
  if (config_.win_size <= 0 || config_.worker_thread_count <= 0 ||
      config_.minimum_bundle_adjustment_points <= 0 ||
      config_.bias_gyro_random_walk < 0.0 ||
      config_.bias_accel_random_walk < 0.0 || config_.gba_voxel_size <= 0.0 ||
      config_.gba_minimum_eigenvalue <= 0.0 ||
      config_.gba_maximum_iteration_count <= 0) {
    initialized_ = false;
    LOG(ERROR) << "Invalid Voxel-SLAM configuration";
    return;
  }
  ApplyConfigGlobals();
  local_mapping_thread_pool_ = std::make_unique<common::ThreadPool>(
      static_cast<std::size_t>(config_.worker_thread_count));
  extrin_.R = config_.extrinsic_R;
  extrin_.p = config_.extrinsic_t;
  imu_ekf_.lid_rot_to_imu = config_.extrinsic_R;
  imu_ekf_.lid_offset_to_imu = config_.extrinsic_t;
  imu_ekf_.cov_gyr = config_.cov_gyr;
  imu_ekf_.cov_acc = config_.cov_acc;
  imu_ekf_.cov_bias_gyr =
      Eigen::Vector3d::Constant(config_.bias_gyro_random_walk);
  imu_ekf_.cov_bias_acc =
      Eigen::Vector3d::Constant(config_.bias_accel_random_walk);
  // Voxel-SLAM: LocalBA yaml overwrites only `noiseMeas` / `noiseWalk` used
  // by IMU preintegration. The EKF keeps Odometry/cov_*.
  g_noise_meas.setZero();
  g_noise_meas.block<3, 3>(0, 0).diagonal() = config_.local_ba_cov_gyr;
  g_noise_meas.block<3, 3>(3, 3).diagonal() = config_.local_ba_cov_acc;
  g_noise_walk.setZero();
  g_noise_walk.block<3, 3>(0, 0).diagonal().setConstant(
      config_.local_ba_bias_gyro_random_walk);
  g_noise_walk.block<3, 3>(3, 3).diagonal().setConstant(
      config_.local_ba_bias_accel_random_walk);
  imu_ekf_.point_notime = config_.point_notime ? 1 : 0;
  sync_.SetLidarPointTimingEnabled(!config_.point_notime);
  imu_ekf_.livox_imu_scale = config_.livox_imu_scale;
  // Honor initialization/min_imu_samples here as well; the EKF keeps its
  // internal floor of 30 samples, so smaller values cannot shorten the
  // established startup window.
  imu_ekf_.min_init_num =
      std::max(imu_ekf_.min_init_num, config_.min_imu_samples);

  mp_.resize(static_cast<size_t>(config_.win_size));
  for (int i = 0; i < config_.win_size; ++i) {
    mp_[i] = i;
  }
  mp = mp_.data();

  x_buf_.assign(static_cast<size_t>(config_.win_size), ImuState());
  pvec_buf_.assign(static_cast<size_t>(config_.win_size), nullptr);
  ReleaseWindowPools(sws_);
  sws_.assign(static_cast<size_t>(std::max(1, config_.worker_thread_count)),
              {});
  win_count_ = 0;
  motion_init_flag_ = 1;
  tracking_leaf_size_ = config_.down_size;
  init_buf_ = MotionInitInput{};
  init_buf_.extrin = extrin_;
  init_buf_.dept_err = config_.dept_err;
  init_buf_.beam_err = config_.beam_err;
  init_buf_.point_notime = config_.point_notime;
  init_buf_.gravity_magnitude = config_.gravity_magnitude;
  init_buf_.scale_gravity = imu_pre_scale_gravity_;
  x_curr_.SetZero();
  imu_pre_scale_gravity_ = 1.0;
  imu_pre_scale_initialized_ = false;

  if (config_.enable_triangle) {
    triangle_ = std::make_unique<loop_closure::triangle::TriangleDetector>(
        config_.triangle);
  }
  global_optimization_succeeded_ = true;
  loop_stop_.store(false);
  reset_flag_.store(0);
  loop_detect_.store(0);
  {
    std::lock_guard<std::mutex> lock(loop_mutex_);
    buf_lba2loop_.clear();
    buf_lba2loop_tem_.clear();
  }
  loop_thread_ = std::thread([this] { LoopWorker(); });
  if (config_.enable_gba) {
    gba_thread_ = std::thread([this] { GbaWorker(); });
  }
  LoadPreviousMaps();
  EnsureSessionCounters();
  initialized_ = true;
  LOG(INFO) << "Odometry initialized (win=" << config_.win_size
            << " voxel=" << config_.voxel_size << ")";
}

void Odometry::LoadPreviousMaps() {
  if (config_.previous_map.empty() || config_.save_path.empty()) {
    return;
  }
  PreviousMapOptions opt;
  opt.save_path = config_.save_path;
  opt.previous_map = config_.previous_map;
  opt.win_size = config_.win_size;
  opt.voxel_size = config_.voxel_size;
  opt.triangle = config_.triangle;
  if (!PreviousMapRead(opt, &prev_sessions_, &lp_edges_)) {
    LOG(WARNING) << "PreviousMapRead returned empty";
    return;
  }
  history_kfsize_ = 0;
  for (const PreviousMapSession& s : prev_sessions_) {
    history_kfsize_ += static_cast<int>(s.keyframes.size());
  }
  cur_session_id_ = static_cast<int>(prev_sessions_.size());
  EnsureSessionCounters();
  LOG(INFO) << "Loaded " << prev_sessions_.size()
            << " previous sessions, history_kf=" << history_kfsize_
            << " cur_session=" << cur_session_id_;
}

void Odometry::EnsureSessionCounters() {
  const int n = cur_session_id_ + 1;
  if (static_cast<int>(jours_.size()) < n) {
    jours_.resize(static_cast<size_t>(n), 0.0);
  }
  if (static_cast<int>(relc_counts_.size()) < n) {
    const int fill = config_.prev_halt;
    relc_counts_.resize(static_cast<size_t>(n), fill);
  }
}

void Odometry::AddLidar(const sensor::PointCloudXYZI::Ptr& cloud,
                        double header_time) {
  if (cloud) AddLidar(*cloud, header_time);
}

void Odometry::AddLidar(const sensor::PointCloudXYZI& cloud,
                        double header_time) {
  auto filtered = std::make_shared<sensor::PointCloudXYZI>();
  ProcessLidarVendor(cloud, filtered.get(), config_.lidar);
  sync_.PushLidar(filtered, header_time);
}

void Odometry::AddImu(const sensor::ImuData& imu) { sync_.PushImu(imu); }

bool Odometry::LioStateEstimation(PointVarListPtr pvec) {
  if (!pvec || pvec->empty()) {
    return false;
  }
  const ImuState x_prop = x_curr_;
  constexpr int kMaxIter = 4;
  Eigen::Matrix<double, kStateDim, kStateDim> G =
      Eigen::Matrix<double, kStateDim, kStateDim>::Zero();
  Eigen::Matrix<double, kStateDim, kStateDim> H_T_H =
      Eigen::Matrix<double, kStateDim, kStateDim>::Zero();
  const Eigen::Matrix<double, kStateDim, kStateDim> I_STATE =
      Eigen::Matrix<double, kStateDim, kStateDim>::Identity();
  int rematch_num = 0;
  int match_num = 0;
  Eigen::Matrix3d nnt = Eigen::Matrix3d::Zero();
  const Eigen::Matrix<double, kStateDim, kStateDim> cov_inv =
      x_curr_.cov.inverse();
  const int psize = static_cast<int>(pvec->size());
  std::vector<SlidingOctree*> octos(static_cast<size_t>(psize), nullptr);

  for (int iterCount = 0; iterCount < kMaxIter; ++iterCount) {
    Eigen::Matrix<double, 6, 6> HTH = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> HTz = Eigen::Matrix<double, 6, 1>::Zero();
    match_num = 0;
    nnt.setZero();

    for (int i = 0; i < psize; ++i) {
      PointVar& pv = (*pvec)[static_cast<size_t>(i)];
      const Eigen::Matrix3d phat = math::SkewSymmetric(pv.pnt);
      Eigen::Matrix3d var_world = CalcWorldVar(x_curr_, pv);
      Eigen::Vector3d wld = x_curr_.R * pv.pnt + x_curr_.p;
      double sigma_d = 0;
      Plane* pla = nullptr;
      int flag = 0;
      if (octos[static_cast<size_t>(i)] != nullptr &&
          octos[static_cast<size_t>(i)]->inside(wld)) {
        double max_prob = 0;
        flag = octos[static_cast<size_t>(i)]->Match(
            wld, pla, max_prob, var_world, sigma_d,
            octos[static_cast<size_t>(i)]);
      } else {
        flag = Match(feat_map_, wld, pla, var_world, sigma_d,
                     octos[static_cast<size_t>(i)]);
      }
      if (flag && pla != nullptr) {
        const double R_inv = 1.0 / (0.0005 + sigma_d);
        const double resi = pla->normal.dot(wld - pla->center);
        Eigen::Matrix<double, 6, 1> jac;
        jac.head(3) = phat * x_curr_.R.transpose() * pla->normal;
        jac.tail(3) = pla->normal;
        HTH += R_inv * jac * jac.transpose();
        HTz -= R_inv * jac * resi;
        nnt += pla->normal * pla->normal.transpose();
        ++match_num;
      }
    }

    H_T_H.block<6, 6>(0, 0) = HTH;
    const Eigen::Matrix<double, kStateDim, kStateDim> K_1 =
        (H_T_H + cov_inv).inverse();
    G.block<kStateDim, 6>(0, 0) = K_1.block<kStateDim, 6>(0, 0) * HTH;
    const Eigen::Matrix<double, kStateDim, 1> vec = x_prop - x_curr_;
    Eigen::Matrix<double, kStateDim, 1> solution =
        K_1.block<kStateDim, 6>(0, 0) * HTz + vec -
        G.block<kStateDim, 6>(0, 0) * vec.block<6, 1>(0, 0);
    x_curr_ += solution;
    const Eigen::Vector3d rot_add = solution.block<3, 1>(0, 0);
    const Eigen::Vector3d tra_add = solution.block<3, 1>(3, 0);

    bool flg_converged =
        (rot_add.norm() * 57.3 < 0.01) && (tra_add.norm() * 100 < 0.015);
    if (flg_converged || ((rematch_num == 0) && (iterCount == kMaxIter - 2))) {
      ++rematch_num;
    }
    if (rematch_num >= 2 || iterCount == kMaxIter - 1) {
      x_curr_.cov = (I_STATE - G) * x_curr_.cov;
      break;
    }
    (void)match_num;
  }

  // Voxel-SLAM: nnt = Σ n nᵀ, reject when the weakest plane direction
  // cannot observe translation (evalue[0] < 14).
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> saes(nnt);
  return saes.info() == Eigen::Success && saes.eigenvalues()[0] >= 14.0;
}

void Odometry::LocalBaIfReady() {
  if (!config_.enable_local_ba || win_count_ < config_.win_size) {
    return;
  }
  auto local_factors = std::make_unique<LidarFactor>(config_.win_size);
  {
    std::lock_guard<std::mutex> lock(map_mutex_);
    RecutSlidingVoxelMap(&feat_map_slide_, win_count_, &x_buf_,
                         local_factors.get(), &sws_,
                         local_mapping_thread_pool_.get(),
                         config_.worker_thread_count);
  }
  if (local_factors->plvec_voxels.empty()) {
    return;
  }
  Eigen::MatrixXd hess;
  if (g_update_ == 2) {
    GravityLiBaOptimizer opt;
    std::vector<double> resis;
    opt.DampingIter(x_buf_, *local_factors, imu_pres_, resis, &hess, 5);
    if (resis.empty()) {
      LiBaOptimizer fallback;
      fallback.DampingIter(x_buf_, *local_factors, imu_pres_, &hess);
    }
    g_update_ = 0;
    if (win_count_ > 0) {
      x_curr_.g = x_buf_[static_cast<size_t>(win_count_ - 1)].g;
    }
    LOG(INFO) << "g_update Gravity LI-BA g.norm=" << x_buf_[0].g.norm();
  } else {
    LiBaOptimizer opt;
    opt.DampingIter(x_buf_, *local_factors, imu_pres_, &hess);
  }
  {
    std::lock_guard<std::mutex> lock(map_mutex_);
    for (auto& entry : feat_map_slide_) {
      if (entry.second != nullptr)
        entry.second->CommitOptimizedModel(*local_factors);
    }
  }
  optimized_local_factors_ = std::move(local_factors);
  if (win_count_ > 0) {
    x_curr_.R = x_buf_[static_cast<size_t>(win_count_ - 1)].R;
    x_curr_.p = x_buf_[static_cast<size_t>(win_count_ - 1)].p;
  }
  // ScanPose odom edge noise from Hessian (Voxel-SLAM bl->v6).
  if (hess.rows() >= DIM + 6 && hess.cols() >= DIM + 6) {
    last_scan_v6_ = hess.block<6, 6>(0, DIM).diagonal();
    for (int i = 0; i < 6; ++i) {
      last_scan_v6_[i] = 1.0 / std::max(1e-12, std::fabs(last_scan_v6_[i]));
    }
  }
}

bool Odometry::TrySessionLoops(
    const sensor::PointCloudXYZI& plane_src,
    const std::vector<loop_closure::triangle::TriangleDescriptor>& stds,
    int query_id, const ImuState& xc, double smp_jour) {
  if (stds.empty() || plane_src.empty()) {
    return false;
  }
  std::lock_guard<std::mutex> lock(map_mutex_);
  EnsureSessionCounters();
  Eigen::Matrix<double, 6, 1> v6_init;
  v6_init << 1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4;

  // Connected sessions before any new edge this frame (Voxel-SLAM ids).
  std::vector<int> connected;
  lp_edges_.Connect(cur_session_id_, &connected);
  if (connected.empty()) {
    connected.push_back(cur_session_id_);
  }

  bool is_opt = false;

  auto try_det = [&](int session_id,
                     loop_closure::triangle::TriangleDetector* det,
                     double jud) {
    if (det == nullptr) {
      return;
    }
    auto res = det->SearchLoop(stds, plane_src, query_id);
    if (!res.ok() || res.score <= jud) {
      return;
    }
    const sensor::PointCloudXYZI* plane_tar =
        det->PlaneCloud(res.match_db_index);
    if (plane_tar == nullptr || plane_tar->empty()) {
      return;
    }
    auto tf = res.transform;
    if (!NormalIcp(plane_src, *plane_tar, &tf, config_.icp_eigval)) {
      return;
    }

    ImuState xx;
    bool found_pose = false;
    const auto load_scan = [&](const std::vector<ScanPosePtr>& scans) {
      if (res.match_frame_id >= 0 &&
          res.match_frame_id < static_cast<int>(scans.size()) &&
          scans[static_cast<size_t>(res.match_frame_id)]) {
        xx = scans[static_cast<size_t>(res.match_frame_id)]->x;
        found_pose = true;
      }
    };
    if (session_id == cur_session_id_) {
      load_scan(scan_poses_);
    } else if (session_id >= 0 &&
               session_id < static_cast<int>(prev_sessions_.size())) {
      load_scan(prev_sessions_[static_cast<size_t>(session_id)].scan_poses);
    }
    if (!found_pose) {
      for (const Keyframe* k : keyframes_) {
        if (k != nullptr && k->id == res.match_frame_id) {
          xx = k->x0;
          found_pose = true;
          break;
        }
      }
    }
    if (!found_pose) {
      return;
    }
    const double drift_p = (xx.R * tf.first + xx.p - xc.p).norm();

    bool is_push = false;
    if (session_id == cur_session_id_) {
      double match_jour = 0.0;
      for (const Keyframe* k : keyframes_) {
        if (k != nullptr && k->id == res.match_frame_id) {
          match_jour = k->jour;
          break;
        }
      }
      const double span = std::max(1e-3, smp_jour - match_jour);
      LOG_EVERY_N(INFO, 20) << "Loop same-session id=" << res.match_frame_id
                            << " score=" << res.score << " drift=" << drift_p
                            << " span=" << span;
      if (drift_p / span < config_.ratio_drift) {
        is_push = true;
        if (relc_counts_[static_cast<size_t>(session_id)] > config_.curr_halt &&
            drift_p > 0.10) {
          is_opt = true;
          for (int& cnt : relc_counts_) {
            cnt = 0;
          }
        }
      }
    } else {
      const bool already = std::find(connected.begin(), connected.end(),
                                     session_id) != connected.end();
      const double jour_id = (session_id < static_cast<int>(jours_.size()))
                                 ? jours_[static_cast<size_t>(session_id)]
                                 : 1e-6;
      LOG_EVERY_N(INFO, 20) << "Loop cross-session s=" << session_id
                            << " match=" << res.match_frame_id
                            << " score=" << res.score << " drift=" << drift_p
                            << " jour=" << jour_id;
      if (!already) {
        // First edge to this previous session → always ISAM2.
        is_opt = true;
        relc_counts_[static_cast<size_t>(session_id)] = 0;
        g_update_ = 1;
        is_push = true;
        jours_[static_cast<size_t>(session_id)] = 0.0;
        connected.push_back(session_id);
      } else if (!online_pgo_ok_) {
        is_opt = true;
      } else if (drift_p / std::max(jour_id, 1e-9) < 0.05) {
        jours_[static_cast<size_t>(session_id)] = 1e-6;
        is_push = true;
        if (relc_counts_[static_cast<size_t>(session_id)] > config_.prev_halt &&
            drift_p > 0.25) {
          is_opt = true;
          for (int& cnt : relc_counts_) {
            cnt = 0;
          }
        }
      }
    }

    if (!is_push) {
      return;
    }
    lp_edges_.Push(session_id, cur_session_id_, res.match_frame_id, query_id,
                   tf.second, tf.first, v6_init);
    if (config_.enable_loop) {
      backend::LoopFactor f;
      f.from_id = res.match_frame_id;
      f.to_id = query_id;
      f.T_i_j = transform::Rigid3d(tf.first, Eigen::Quaterniond(tf.second));
      f.information = 1.0 / std::max(v6_init.mean(), 1e-9);
      pose_graph_.AddLoopFactor(f);
    }
  };

  for (size_t i = 0; i < prev_sessions_.size(); ++i) {
    try_det(static_cast<int>(i), prev_sessions_[i].triangle.get(),
            prev_sessions_[i].jud);
  }
  try_det(cur_session_id_, triangle_.get(), config_.jud_default);

  for (int& it : relc_counts_) {
    ++it;
  }
  return is_opt;
}

void Odometry::RunOnlineLoopIsam2() {
  std::lock_guard<std::mutex> lock(map_mutex_);
  if (scan_poses_.empty()) {
    return;
  }
  const ImuState x1 = scan_poses_.back()->x;
  std::vector<ImuState> cur_before;
  cur_before.reserve(scan_poses_.size());
  for (const ScanPosePtr& scan : scan_poses_) {
    cur_before.push_back(scan ? scan->x : ImuState());
  }
  std::vector<ImuState> kf_before;
  kf_before.reserve(keyframes_.size());
  for (const Keyframe* keyframe : keyframes_) {
    kf_before.push_back(keyframe ? keyframe->x0 : ImuState());
  }

  std::vector<std::vector<ScanPosePtr>*> multimap_scans;
  std::vector<std::vector<Keyframe*>*> multimap_kfs;
  for (PreviousMapSession& s : prev_sessions_) {
    multimap_scans.push_back(&s.scan_poses);
    multimap_kfs.push_back(&s.keyframes);
  }
  multimap_scans.push_back(&scan_poses_);
  multimap_kfs.push_back(&keyframes_);

  // Online isOpt: lp edges only (no GBA), same as build_graph(..., 1).
  online_pgo_ok_ = OptimizeIsam2(&multimap_scans, &multimap_kfs, lp_edges_,
                                 gba_edges1_, gba_edges2_, cur_session_id_,
                                 /*inject_gba=*/false);
  if (!online_pgo_ok_) {
    LOG(WARNING) << "Online PGO failed; will retry on the next loop match";
    return;
  }

  const ImuState x3 = scan_poses_.back()->x;
  pending_loop_dx_.SetZero();
  pending_loop_dx_.p = x3.p - x3.R * x1.R.transpose() * x1.p;
  pending_loop_dx_.R = x3.R * x1.R.transpose();
  x_key_ = x3;
  x_key_init_ = true;
  // Gauss-Newton often only moves the loop node. Rigidly apply dx to every
  // current-session scan and keyframe from the pre-PGO pose (id lookup can
  // miss, leaving /map_cmap at the elevator origin).
  if (!prev_sessions_.empty() && pending_loop_dx_.p.norm() > 1.0) {
    const ImuState& dx = pending_loop_dx_;
    for (std::size_t i = 0; i < scan_poses_.size() && i < cur_before.size();
         ++i) {
      if (!scan_poses_[i]) {
        continue;
      }
      ImuState& x = scan_poses_[i]->x;
      x.R = dx.R * cur_before[i].R;
      x.p = dx.R * cur_before[i].p + dx.p;
      x.v = dx.R * cur_before[i].v;
    }
    for (std::size_t i = 0; i < keyframes_.size() && i < kf_before.size();
         ++i) {
      if (keyframes_[i] == nullptr) {
        continue;
      }
      ImuState& x0 = keyframes_[i]->x0;
      x0.R = dx.R * kf_before[i].R;
      x0.p = dx.R * kf_before[i].p + dx.p;
      x0.v = dx.R * kf_before[i].v;
    }
  }

  history_kfsize_ = 0;
  constexpr int kInitNum = 5;
  const int subsize = static_cast<int>(keyframes_.size());
  for (int i = subsize - kInitNum; i < subsize; ++i) {
    if (i >= 0 && keyframes_[static_cast<size_t>(i)] != nullptr) {
      keyframes_[static_cast<size_t>(i)]->exist = 0;
    }
  }
  if (subsize > kInitNum) {
    for (int i = 0; i < subsize - kInitNum; ++i) {
      if (keyframes_[static_cast<size_t>(i)] != nullptr) {
        keyframes_[static_cast<size_t>(i)]->exist = 1;
      }
    }
    history_kfsize_ = subsize - kInitNum;
  }
  if (!prev_sessions_.empty()) {
    sessions_pgo_aligned_ = true;
  }
  LOG(INFO) << "Online ISAM2 dx.p.norm=" << pending_loop_dx_.p.norm()
            << " history_kf=" << history_kfsize_;
  loop_detect_.store(1);
}

void Odometry::EnqueueLoopScan() {
  if (win_count_ <= 0 || pvec_buf_.empty() || x_buf_.empty()) {
    return;
  }
  auto pose = std::make_shared<ScanPose>(x_buf_[0], pvec_buf_[0]);
  pose->v6 = last_scan_v6_;
  {
    std::lock_guard<std::mutex> lock(loop_mutex_);
    buf_lba2loop_.push_back(std::move(pose));
  }
  loop_cv_.notify_one();
}

void Odometry::LoopWorker() {
  std::deque<ScanPosePtr> bl_local;
  int buf_base = 0;
  ImuState loop_x_key;
  bool loop_x_key_init = false;
  while (!loop_stop_.load()) {
    if (loop_detect_.load() == 1) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      continue;
    }
    ScanPosePtr bl;
    {
      std::unique_lock<std::mutex> lock(loop_mutex_);
      loop_cv_.wait_for(lock, std::chrono::milliseconds(10), [this] {
        return loop_stop_.load() || reset_flag_.load() != 0 ||
               !buf_lba2loop_.empty();
      });
      if (loop_stop_.load()) {
        break;
      }
      if (reset_flag_.exchange(0) != 0) {
        lock.unlock();
        ArchiveSessionOnLoopThread();
        bl_local.clear();
        buf_base = 0;
        loop_x_key_init = false;
        continue;
      }
      if (buf_lba2loop_.empty()) {
        continue;
      }
      bl = buf_lba2loop_.front();
      buf_lba2loop_.pop_front();
    }
    if (bl) {
      ProcessLoopScan(bl, &bl_local, &buf_base, &loop_x_key, &loop_x_key_init);
    }
  }
}

void Odometry::ProcessLoopScan(const ScanPosePtr& bl,
                               std::deque<ScanPosePtr>* bl_local, int* buf_base,
                               ImuState* loop_x_key, bool* loop_x_key_init) {
  if (bl == nullptr || bl_local == nullptr || buf_base == nullptr ||
      loop_x_key == nullptr || loop_x_key_init == nullptr) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(map_mutex_);
    if (!scan_poses_.empty() && scan_poses_.back()) {
      const ImuState& from = scan_poses_.back()->x;
      bl->odom_R = from.R.transpose() * bl->x.R;
      bl->odom_p = from.R.transpose() * (bl->x.p - from.p);
      bl->has_odom = true;
    }
    scan_poses_.push_back(bl);
  }
  bl_local->push_back(bl);
  const ImuState xc = bl->x;
  ++(*buf_base);
  if (static_cast<int>(bl_local->size()) < config_.win_size) {
    return;
  }
  if (*loop_x_key_init) {
    const Eigen::Matrix3d delta_R = loop_x_key->R.transpose() * xc.R;
    const double ang = argus::math::Log(delta_R).norm() * 57.3;
    const double len = (xc.p - loop_x_key->p).norm();
    if (ang < 5.0 && len < 0.1 && *buf_base > config_.win_size) {
      bl_local->front()->pvec = nullptr;
      bl_local->pop_front();
      return;
    }
  }
  EnsureSessionCounters();
  const double len =
      *loop_x_key_init ? (xc.p - loop_x_key->p).norm() : 0.0;
  for (double& jour : jours_) {
    jour += len;
  }
  *loop_x_key = xc;
  *loop_x_key_init = true;
  session_jour_ = jours_[static_cast<size_t>(cur_session_id_)];

  sensor::PointCloudXYZI body_cloud;
  for (const ScanPosePtr& pose : *bl_local) {
    if (!pose || !pose->pvec) {
      continue;
    }
    const Eigen::Vector3d delta_p = xc.R.transpose() * (pose->x.p - xc.p);
    const Eigen::Matrix3d delta_R = xc.R.transpose() * pose->x.R;
    for (const PointVar& src : *pose->pvec) {
      const Eigen::Vector3d pnt = delta_R * src.pnt + delta_p;
      sensor::PointType point;
      point.x = static_cast<float>(pnt.x());
      point.y = static_cast<float>(pnt.y());
      point.z = static_cast<float>(pnt.z());
      body_cloud.push_back(point);
    }
    pose->pvec = nullptr;
  }
  bl_local->clear();
  SubmitLoopKeyframe(body_cloud, xc, *buf_base - 1);
}

void Odometry::SubmitLoopKeyframe(const sensor::PointCloudXYZI& body_cloud,
                                  const ImuState& xc, int local_id) {
  EnsureSessionCounters();
  ++keyframe_id_;
  auto* smp = new Keyframe(xc);
  smp->id = local_id;
  smp->mp = cur_session_id_;
  smp->exist = 1;
  smp->jour = static_cast<float>(session_jour_);
  smp->plptr->is_dense = body_cloud.is_dense;
  DownsampleVoxel(body_cloud, config_.voxel_size / 10.0, smp->plptr.get());

  {
    std::lock_guard<std::mutex> lock(map_mutex_);
    keyframes_.push_back(smp);
    if (config_.enable_gba) {
      gba_local_ids_.push_back(static_cast<int>(keyframes_.size()) - 1);
    }
  }
  if (config_.enable_gba) {
    gba_cv_.notify_one();
  }

  if (!triangle_ || !config_.enable_loop) {
    return;
  }
  std::vector<loop_closure::triangle::TriangleDescriptor> stds;
  sensor::PointCloudXYZI plane_src;
  triangle_->GenerateDescriptors(body_cloud, local_id, &stds, &plane_src);
  const bool is_opt =
      TrySessionLoops(plane_src, stds, local_id, xc, session_jour_);
  triangle_->AddDescriptors(stds, plane_src);
  if (is_opt) {
    RunOnlineLoopIsam2();
  }
}

void Odometry::ApplyPendingLoopUpdate() {
  std::vector<ScanPosePtr> pending_scans;
  {
    std::lock_guard<std::mutex> loop_lock(loop_mutex_);
    pending_scans.assign(buf_lba2loop_.begin(), buf_lba2loop_.end());
  }
  std::lock_guard<std::mutex> lock(map_mutex_);
  const ImuState dx = pending_loop_dx_;
  for (int i = 0; i < win_count_; ++i) {
    ImuState& x = x_buf_[static_cast<size_t>(i)];
    x.v = dx.R * x.v;
    x.p = dx.R * x.p + dx.p;
    x.R = dx.R * x.R;
    if (g_update_ == 1) {
      x.g = dx.R * x.g;
    }
  }
  if (win_count_ > 0) {
    x_curr_.R = x_buf_[static_cast<size_t>(win_count_ - 1)].R;
    x_curr_.p = x_buf_[static_cast<size_t>(win_count_ - 1)].p;
    x_curr_.g = x_buf_[static_cast<size_t>(win_count_ - 1)].g;
  }
  x_curr_.v = dx.R * x_curr_.v;
  for (int i = 0; i < config_.win_size; ++i) {
    mp_[i] = i;
  }
  for (const ScanPosePtr& pose : pending_scans) {
    if (pose) {
      pose->Update(dx);
    }
  }
  LoopUpdateMap(&feat_map_, x_buf_, pvec_buf_, win_count_, config_.win_size,
                &sws_.front());
  feat_map_slide_.clear();
  for (const auto& kv : feat_map_) {
    feat_map_slide_.emplace(kv.first, kv.second);
  }
  for (const ScanPosePtr& pose : pending_scans) {
    if (!pose || !pose->pvec) {
      continue;
    }
    PointVarList pvec_tem = *pose->pvec;
    for (PointVar& pv : pvec_tem) {
      pv.pnt = pose->x.R * pv.pnt + pose->x.p;
    }
    CutVoxel(feat_map_, pvec_tem, config_.win_size, 0.0);
  }
  constexpr int kInitNum = 5;
  const int subsize = static_cast<int>(keyframes_.size());
  for (int i = subsize - kInitNum; i < subsize; ++i) {
    if (i < 0) {
      continue;
    }
    Keyframe* sp = keyframes_[static_cast<size_t>(i)];
    if (sp == nullptr || sp->plptr == nullptr) {
      continue;
    }
    PointVarList pvec;
    pvec.reserve(sp->plptr->size());
    PointVar pv;
    pv.var.setZero();
    for (const PointType& ap : sp->plptr->points) {
      pv.pnt << ap.x, ap.y, ap.z;
      pv.pnt = sp->x0.R * pv.pnt + sp->x0.p;
      pv.var(0, 0) = ap.normal_x;
      pv.var(1, 1) = ap.normal_y;
      pv.var(2, 2) = ap.normal_z;
      pvec.push_back(pv);
    }
    CutVoxel(feat_map_, pvec, config_.win_size, jour_);
  }
  jour_ = 0.0;
  if (g_update_ == 1) {
    g_update_ = 2;
  }
  loop_update_.store(true);
}

void Odometry::ResetLocalTrackingLocked() {
  x_key_init_ = false;
  ClearImuPreintegrations();
  for (auto& kv : feat_map_) {
    kv.second->clear_slwd(sws_.front());
    delete kv.second;
  }
  feat_map_.clear();
  feat_map_slide_.clear();
  optimized_local_factors_.reset();
  win_count_ = 0;
  x_buf_.assign(static_cast<size_t>(config_.win_size), ImuState());
  pvec_buf_.assign(static_cast<size_t>(config_.win_size), nullptr);
  for (int i = 0; i < config_.win_size; ++i) mp_[i] = i;
  degrade_cnt_ = 0;
  motion_init_flag_ = 1;
  tracking_leaf_size_ = config_.down_size;
  init_buf_ = MotionInitInput{};
  init_buf_.extrin = extrin_;
  init_buf_.dept_err = config_.dept_err;
  init_buf_.beam_err = config_.beam_err;
  init_buf_.point_notime = config_.point_notime;
  init_buf_.gravity_magnitude = config_.gravity_magnitude;
  init_buf_.scale_gravity = imu_pre_scale_gravity_;
  system_ready_ = false;
  kd_odom_.Clear();
  // First session (and the elevator split) uses Voxel-SLAM (0,0,30).
  // Later degrade resets must not teleport back there: that looks like a
  // 30 m pose fly-up and mixes the new cmap into the previous map.
  const Eigen::Vector3d last_p = x_curr_.p;
  const Eigen::Matrix3d last_R = x_curr_.R;
  const bool keep_pose = !prev_sessions_.empty() && last_p.allFinite() &&
                         last_R.allFinite() && last_p.norm() > 1.0;
  x_curr_.SetZero();
  if (keep_pose) {
    x_curr_.p = last_p;
    x_curr_.R = last_R;
  } else {
    x_curr_.p = Eigen::Vector3d(0, 0, 30);
  }
  x_curr_.g = Eigen::Vector3d(0, 0, -kGravity);
}

void Odometry::ResetLocalTracking() {
  std::lock_guard<std::mutex> lock(map_mutex_);
  ResetLocalTrackingLocked();
}

void Odometry::ResetImuWithScan(const std::deque<sensor::ImuData>& imus) {
  imu_ekf_.mean_acc.setZero();
  imu_ekf_.mean_gyr.setZero();
  imu_ekf_.init_num = 0;
  imu_ekf_.imu_poses.clear();
  if (!imus.empty()) {
    imu_ekf_.ImuInit(imus);
  }
  const double scale = imu_pre_scale_initialized_ ? imu_pre_scale_gravity_
                                                  : imu_ekf_.scale_gravity;
  x_curr_.g = -imu_ekf_.mean_acc * scale;
  LOG(INFO) << "system_reset IMU mean_acc_norm=" << imu_ekf_.mean_acc.norm()
            << " scale=" << scale << " init_flag=" << imu_ekf_.init_flag;
}

void Odometry::SystemReset(const std::deque<sensor::ImuData>& imus) {
  LOG(WARNING) << "Odometry system_reset (degrade) cnt=" << degrade_cnt_
               << " bound=" << config_.degrade_bound;
  degrade_cnt_ = 0;
  {
    std::lock_guard<std::mutex> lock(loop_mutex_);
    buf_lba2loop_tem_.swap(buf_lba2loop_);
    reset_flag_.store(1);
  }
  loop_cv_.notify_one();
  {
    std::lock_guard<std::mutex> lock(map_mutex_);
    ResetLocalTrackingLocked();
    history_kfsize_ = 0;
    jour_ = 0.0;
  }
  ResetImuWithScan(imus);
}

void Odometry::MarginalizeOldestFrame() {
  if (win_count_ < config_.win_size) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(map_mutex_);
    if (!optimized_local_factors_) {
      optimized_local_factors_ = std::make_unique<LidarFactor>(config_.win_size);
    }
    MarginalizeSlidingVoxelMap(&feat_map_, jour_, win_count_, &x_buf_,
                               optimized_local_factors_.get(), &sws_.front(),
                               local_mapping_thread_pool_.get(),
                               config_.worker_thread_count);
    for (auto it = feat_map_slide_.begin(); it != feat_map_slide_.end();) {
      if (feat_map_.find(it->first) == feat_map_.end()) {
        it = feat_map_slide_.erase(it);
      } else {
        ++it;
      }
    }
  }
  if (!imu_pres_.empty()) {
    delete imu_pres_.front();
    imu_pres_.pop_front();
  }
  const int recycled_slot = mp_[0];
  for (int i = 0; i < config_.win_size - 1; ++i) {
    x_buf_[static_cast<size_t>(i)] = x_buf_[static_cast<size_t>(i + 1)];
    pvec_buf_[static_cast<size_t>(i)] = pvec_buf_[static_cast<size_t>(i + 1)];
    mp_[i] = mp_[i + 1];
  }
  mp_[config_.win_size - 1] = recycled_slot;
  win_count_ = config_.win_size - 1;
}

void Odometry::ArchiveSessionOnLoopThread() {
  std::deque<ScanPosePtr> tem;
  {
    std::lock_guard<std::mutex> lock(loop_mutex_);
    tem.swap(buf_lba2loop_tem_);
  }
  std::lock_guard<std::mutex> lock(map_mutex_);
  for (ScanPosePtr& bl : tem) {
    if (bl) {
      bl->pvec.reset();
      scan_poses_.push_back(std::move(bl));
    }
  }
  PreviousMapSession archived;
  archived.name = config_.bagname;
  archived.jud = config_.jud_default;
  archived.scan_poses = std::move(scan_poses_);
  archived.keyframes = std::move(keyframes_);
  archived.triangle = std::move(triangle_);
  if (archived.triangle) {
    archived.triangle->DisableNearSkip();
  }
  const int archived_kf = static_cast<int>(archived.keyframes.size());
  const int archived_scans = static_cast<int>(archived.scan_poses.size());
  prev_sessions_.push_back(std::move(archived));
  scan_poses_.clear();
  keyframes_.clear();
  gba_local_ids_.clear();
  pose_graph_.Clear();
  config_.bagname += std::to_string(prev_sessions_.size());
  cur_session_id_ = static_cast<int>(prev_sessions_.size());
  if (config_.enable_triangle) {
    triangle_ = std::make_unique<loop_closure::triangle::TriangleDetector>(
        config_.triangle);
  }
  history_kfsize_ = 0;
  sessions_pgo_aligned_ = false;
  EnsureSessionCounters();
  session_jour_ = 0.0;
  jours_[static_cast<size_t>(cur_session_id_)] = 0.0;
  session_reset_.store(true);
  LOG(INFO) << "Session archived id=" << (cur_session_id_ - 1)
            << " scans=" << archived_scans << " kf=" << archived_kf
            << " prev=" << prev_sessions_.size()
            << " history_kf=" << history_kfsize_;
}

bool Odometry::RunTopDownPgo(bool inject_loops) {
  bool optimized = false;
  {
    // Hold the map lock while graph nodes are flattened and optimized. The
    // frontend may append a keyframe concurrently with the GBA worker.
    std::lock_guard<std::mutex> lock(map_mutex_);
    if (keyframes_.empty() && scan_poses_.empty()) {
      return true;
    }

    std::vector<std::vector<ScanPosePtr>*> multimap_scans;
    std::vector<std::vector<Keyframe*>*> multimap_kfs;
    for (PreviousMapSession& session : prev_sessions_) {
      multimap_scans.push_back(&session.scan_poses);
      multimap_kfs.push_back(&session.keyframes);
    }
    multimap_scans.push_back(&scan_poses_);
    multimap_kfs.push_back(&keyframes_);
    ImuState previous_current;
    const bool has_previous_current =
        !scan_poses_.empty() && scan_poses_.back();
    if (has_previous_current) {
      previous_current = scan_poses_.back()->x;
    }

    const PgoEdges no_loops;
    if (TopDownIsam2(&multimap_scans, &multimap_kfs,
                     inject_loops ? lp_edges_ : no_loops, gba_edges1_,
                     gba_edges2_, cur_session_id_)) {
      if (has_previous_current && !scan_poses_.empty() && scan_poses_.back()) {
        const ImuState& corrected = scan_poses_.back()->x;
        const Eigen::Matrix3d delta_rotation =
            corrected.R * previous_current.R.transpose();
        const Eigen::Vector3d delta_translation =
            corrected.p - delta_rotation * previous_current.p;
        for (int i = 0; i < win_count_; ++i) {
          ImuState& state = x_buf_[static_cast<size_t>(i)];
          state.R = delta_rotation * state.R;
          state.p = delta_rotation * state.p + delta_translation;
          state.v = delta_rotation * state.v;
        }
        x_curr_.R = delta_rotation * x_curr_.R;
        x_curr_.p = delta_rotation * x_curr_.p + delta_translation;
        x_curr_.v = delta_rotation * x_curr_.v;
        x_key_ = scan_poses_.back()->x;
      }
      optimized = true;
      if (!prev_sessions_.empty()) {
        sessions_pgo_aligned_ = true;
      }
    } else {
      // The solver fallback uses flattened ids across all sessions,
      // matching GTSAM's stepsizes mapping.
      pose_graph_.Clear();
      std::vector<int> ids(multimap_scans.size());
      std::vector<int> stepsizes(multimap_scans.size() + 1, 0);
      for (size_t i = 0; i < ids.size(); ++i) {
        ids[i] = static_cast<int>(i);
        stepsizes[i + 1] =
            stepsizes[i] + static_cast<int>(multimap_scans[i]->size());
      }
      for (size_t session = 0; session < multimap_scans.size(); ++session) {
        const auto& scans = *multimap_scans[session];
        for (size_t i = 0; i < scans.size(); ++i) {
          if (!scans[i]) {
            continue;
          }
          const int node = stepsizes[session] + static_cast<int>(i);
          pose_graph_.AddNode(
              node, transform::Rigid3d(scans[i]->x.p,
                                       Eigen::Quaterniond(scans[i]->x.R)));
          if (i == 0 || !scans[i - 1]) {
            continue;
          }
          const ImuState& from = scans[i - 1]->x;
          const ImuState& to = scans[i]->x;
          const Eigen::Matrix3d relative_rotation = from.R.transpose() * to.R;
          const Eigen::Vector3d relative_translation =
              from.R.transpose() * (to.p - from.p);
          const double variance =
              std::max(1e-9, scans[i - 1]->v6.cwiseAbs().mean());
          pose_graph_.AddOdometryEdge(
              node - 1, node,
              transform::Rigid3d(relative_translation,
                                 Eigen::Quaterniond(relative_rotation)),
              1.0 / variance);
        }
      }
      HierarchicalBundleAdjustment::TopDownApplyEdges(
          &pose_graph_, gba_edges1_, gba_edges2_, ids, stepsizes);
      // Resolve loop edges with the same session bounds as the BA edges.
      // Adding an offset to an unchecked ID can select a different session.
      if (inject_loops) {
        HierarchicalBundleAdjustment::TopDownApplyEdges(
            &pose_graph_, lp_edges_, PgoEdges{}, ids, stepsizes);
      }
      const auto result = pose_graph_.Optimize(10);
      LOG(INFO) << "TopDown PoseGraph fallback ok=" << result.ok
                << " root_mean_cost=" << result.root_mean_cost;
      if (result.ok) {
        for (size_t session = 0; session < multimap_scans.size(); ++session) {
          auto& scans = *multimap_scans[session];
          auto& keyframes = *multimap_kfs[session];
          for (size_t i = 0; i < scans.size(); ++i) {
            const int node = stepsizes[session] + static_cast<int>(i);
            if (!scans[i] || !pose_graph_.HasNode(node)) {
              continue;
            }
            const transform::Rigid3d pose = pose_graph_.Pose(node);
            scans[i]->SetState(pose.rotation().toRotationMatrix(),
                               pose.translation());
          }
          SyncKeyframePosesFromScans(scans, keyframes);
        }
        if (has_previous_current && !scan_poses_.empty() &&
            scan_poses_.back()) {
          const ImuState& corrected = scan_poses_.back()->x;
          const Eigen::Matrix3d delta_rotation =
              corrected.R * previous_current.R.transpose();
          const Eigen::Vector3d delta_translation =
              corrected.p - delta_rotation * previous_current.p;
          for (int i = 0; i < win_count_; ++i) {
            ImuState& state = x_buf_[static_cast<size_t>(i)];
            state.R = delta_rotation * state.R;
            state.p = delta_rotation * state.p + delta_translation;
            state.v = delta_rotation * state.v;
          }
          x_curr_.R = delta_rotation * x_curr_.R;
          x_curr_.p = delta_rotation * x_curr_.p + delta_translation;
          x_curr_.v = delta_rotation * x_curr_.v;
          x_key_ = scan_poses_.back()->x;
        }
        optimized = true;
      }
    }
  }
  if (optimized) {
    ApplyLoopUpdate();
    SyncStateMirror();
  }
  return optimized;
}

void Odometry::GbaWorker() {
  const auto local_window_size =
      static_cast<std::size_t>(std::max(2, config_.gba_local_win));
  const auto local_window_stride = static_cast<std::size_t>(
      std::clamp(config_.gba_merge_size, 1, std::max(2, config_.gba_local_win)));
  GlobalBundleAdjustmentConfiguration global_bundle_adjustment_configuration;
  global_bundle_adjustment_configuration.voxel_size = config_.gba_voxel_size;
  global_bundle_adjustment_configuration.minimum_eigenvalue =
      config_.gba_minimum_eigenvalue;
  global_bundle_adjustment_configuration.eigenvalue_thresholds =
      config_.gba_eigenvalue_thresholds.empty()
          ? config_.plane_eigenvalue_thresholds
          : config_.gba_eigenvalue_thresholds;
  global_bundle_adjustment_configuration.maximum_octree_layer =
      config_.max_layer;
  global_bundle_adjustment_configuration.maximum_iteration_count =
      config_.gba_maximum_iteration_count;
  global_bundle_adjustment_configuration.worker_thread_count =
      config_.worker_thread_count;
  HierarchicalBundleAdjustment hierarchical_optimizer(
      global_bundle_adjustment_configuration);

  int last_batched_id = -1;
  std::size_t largest_local_window = 0;
  for (;;) {
    std::vector<ImuState> xs;
    std::vector<Keyframe*> smp_local;
    bool run_top_down = false;
    {
      std::unique_lock<std::mutex> lock(map_mutex_);
      gba_cv_.wait(lock, [&] {
        return gba_stop_requested_ || gba_finish_requested_ ||
               gba_local_ids_.size() >= local_window_size;
      });
      const bool full = gba_local_ids_.size() >= local_window_size;
      const bool has_new_tail = !gba_local_ids_.empty() &&
                                gba_local_ids_.back() > last_batched_id;
      if (full || (gba_finish_requested_ && has_new_tail)) {
        const std::size_t count =
            std::min(local_window_size, gba_local_ids_.size());
        // Consume a fixed number of frames independent of producer speed.
        // Preserve overlap between full windows, then process one tail window
        // only if it contains observations that were not already batched.
        for (std::size_t i = 0; i < count; ++i) {
          const int index = gba_local_ids_[i];
          Keyframe* keyframe = keyframes_[static_cast<std::size_t>(index)];
          xs.push_back(keyframe->x0);
          smp_local.push_back(keyframe);
        }
        last_batched_id = gba_local_ids_[count - 1];
        const std::size_t advance = full ? local_window_stride : count;
        for (std::size_t i = 0; i < advance; ++i) {
          gba_local_ids_.pop_front();
        }
      } else if (gba_finish_requested_) {
        if (gba_stop_requested_) {
          // Any remainder is overlap already covered by the last window.
          gba_local_ids_.clear();
        }
        gba_finish_requested_ = false;
        run_top_down = true;
      } else if (gba_stop_requested_) {
        return;
      }
    }

    if (!smp_local.empty()) {
      largest_local_window = std::max(largest_local_window, smp_local.size());
      const std::vector<int> maps = {smp_local.front()->mp};
      hierarchical_optimizer.AddEdgesFromHierarchicalBundleAdjustment(
          &xs, smp_local, &gba_edges1_, maps,
          /*maximum_iteration_count=*/1,
          std::min(2,
                   global_bundle_adjustment_configuration.worker_thread_count));
      // Keep independently refined poses in the submap and graph factors.
      // Online keyframe poses change together only when PGO applies a correction.
      auto* gba_smp = new Keyframe(xs.front());
      gba_smp->id = smp_local.front()->id;
      gba_smp->mp = smp_local.front()->mp;
      const auto merged_cloud =
          HierarchicalBundleAdjustment::MergeKeyframeClouds(xs, smp_local);
      gba_smp->plptr->is_dense = merged_cloud.is_dense;
      DownsampleVoxel(merged_cloud, config_.voxel_size / 8.0,
                      gba_smp->plptr.get());
      gba_submaps_.push_back(gba_smp);
    }

    if (!run_top_down) {
      continue;
    }

    // Top-down passes: after the first PGO the current-session submaps are
    // refreshed from the corrected scan poses, so later passes re-linearize
    // the level-2 factors at the optimized geometry instead of repeating the
    // same edges. Sub-map ids are the scan_poses_ index captured at creation.
    // Long sessions gain from extra global re-linearisation, short ones lose
    // more than they gain (Blenheim 02: 3.02 cm at two passes, 8.4 at three),
    // so the count follows the session length.
    const int gba_passes = 1;
    for (int gba_pass = 0; gba_pass < gba_passes; ++gba_pass) {
      if (gba_pass > 0) {
        std::lock_guard<std::mutex> lock(map_mutex_);
        std::size_t refreshed = 0;
        double max_shift = 0.0;
        for (Keyframe* submap : gba_submaps_) {
          if (submap == nullptr || submap->mp != cur_session_id_) continue;
          const int id = submap->id;
          if (id < 0 || id >= static_cast<int>(scan_poses_.size()) ||
              !scan_poses_[static_cast<std::size_t>(id)]) {
            continue;
          }
          const ImuState& corrected = scan_poses_[static_cast<std::size_t>(id)]->x;
          max_shift = std::max(max_shift, (corrected.p - submap->x0.p).norm());
          submap->x0 = corrected;
          ++refreshed;
        }
        LOG(INFO) << "GBA pass2 refresh submaps=" << refreshed
                  << " max_shift=" << max_shift;
      }

      std::vector<ImuState> sub_xs;
      std::vector<Keyframe*> sub_smps;
      PgoEdges level2_edges;
      {
        std::lock_guard<std::mutex> lock(map_mutex_);
        for (Keyframe* submap : gba_submaps_) {
          if (submap != nullptr) {
            sub_smps.push_back(submap);
            sub_xs.push_back(submap->x0);
          }
        }
      }
      if (sub_smps.size() >= 2) {
        std::vector<int> cnct = {cur_session_id_};
        for (size_t i = 0; i < prev_sessions_.size(); ++i) {
          cnct.push_back(static_cast<int>(i));
        }
        hierarchical_optimizer.AddEdgesFromHierarchicalBundleAdjustment(
            &sub_xs, sub_smps, &level2_edges, cnct,
            global_bundle_adjustment_configuration.maximum_iteration_count,
            global_bundle_adjustment_configuration.worker_thread_count);
        std::lock_guard<std::mutex> lock(map_mutex_);
        for (size_t i = 0; i < sub_smps.size() && i < sub_xs.size(); ++i) {
          sub_smps[i]->x0 = sub_xs[i];
        }
      }

      {
        std::lock_guard<std::mutex> lock(map_mutex_);
        gba_edges2_ = std::move(level2_edges);
      }

      global_optimization_succeeded_ = RunTopDownPgo(false);
      if (!global_optimization_succeeded_) break;
      LOG(INFO) << "GBA pass" << (gba_pass + 1) << " done edges2="
                << gba_edges2_.edges.size();
    }
    if (!global_optimization_succeeded_) {
      LOG(ERROR) << "GBA failed: no top-down solver produced a valid pose graph";
      continue;
    }
    LOG(INFO) << "GBA finish: edges1=" << gba_edges1_.edges.size()
              << " edges2=" << gba_edges2_.edges.size()
              << " submaps=" << gba_submaps_.size()
              << " largest_local_window=" << largest_local_window
              << " last_batched_id=" << last_batched_id;
    gba_completed_.store(true);
  }
}

void Odometry::RequestFinishGba() {
  {
    std::lock_guard<std::mutex> lock(map_mutex_);
    gba_finish_requested_ = true;
  }
  gba_cv_.notify_one();
}

void Odometry::ApplyLoopUpdate() {
  std::lock_guard<std::mutex> lock(map_mutex_);
  LoopUpdateMap(&feat_map_, x_buf_, pvec_buf_, win_count_, config_.win_size,
                &sws_.front());
  jour_ = 0.0;
}

void Odometry::SyncStateMirror() {
  state_mirror_.rot_end = x_curr_.R;
  state_mirror_.pos_end = x_curr_.p;
  state_mirror_.vel_end = x_curr_.v;
  state_mirror_.bias_g = x_curr_.bg;
  state_mirror_.bias_a = x_curr_.ba;
  state_mirror_.gravity = x_curr_.g;
}

const frontend::StatesGroup& Odometry::state() const { return state_mirror_; }

bool Odometry::TryMotionInit(::argus::odometry::OdometryOutput* out,
                             const std::deque<sensor::ImuData>& unscaled_imus) {
  if (static_cast<int>(init_buf_.clouds.size()) < config_.win_size) {
    out->status = ::argus::odometry::ProcessStatus::kPropagateOnly;
    out->soft_skip = true;
    SyncStateMirror();
    return true;
  }
  auto initialization_factors = std::make_unique<LidarFactor>(config_.win_size);
  Eigen::MatrixXd hess;
  std::unordered_map<VoxelKey, SlidingOctree*> slide;
  const int ok = MotionInit(&init_buf_, &hess, initialization_factors.get(),
                            &x_buf_, &feat_map_, &slide, &pvec_buf_,
                            config_.win_size, &sws_, &x_curr_, &imu_pres_);
  if (ok) {
    // Preserve the initialized poses, but keep more live scan returns when
    // the bootstrap geometry provided only a sparse set of independent planes.
    Eigen::Matrix3d normals = Eigen::Matrix3d::Zero();
    for (const auto& frame : initialization_factors->eig_vectors) {
      normals.noalias() += frame.col(0) * frame.col(0).transpose();
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> support(
        normals, Eigen::EigenvaluesOnly);
    if (support.info() == Eigen::Success && support.eigenvalues()[0] < 15.0 &&
        config_.down_size > 0.1) {
      tracking_leaf_size_ = std::max(0.1, 0.4 * config_.down_size);
      LOG(INFO) << "MotionInit selected tracking leaf=" << tracking_leaf_size_
                << " configured=" << config_.down_size
                << " normal_min=" << support.eigenvalues()[0];
    }
    optimized_local_factors_ = std::move(initialization_factors);
    motion_init_flag_ = 0;
    system_ready_ = true;
    win_count_ = config_.win_size;
    LOG(INFO) << "MotionInit success";
    {
      LiBaOptimizer opt;
      opt.DampingIter(x_buf_, *optimized_local_factors_, imu_pres_, &hess);
    }
    if (win_count_ > 0) {
      x_curr_.R = x_buf_[static_cast<size_t>(win_count_ - 1)].R;
      x_curr_.p = x_buf_[static_cast<size_t>(win_count_ - 1)].p;
    }
    if (hess.rows() >= DIM + 6 && hess.cols() >= DIM + 6) {
      last_scan_v6_ = hess.block<6, 6>(0, DIM).diagonal();
      for (int i = 0; i < 6; ++i) {
        last_scan_v6_[i] = 1.0 / std::max(1e-12, std::fabs(last_scan_v6_[i]));
      }
    }
    EnqueueLoopScan();
    MarginalizeOldestFrame();
  } else {
    ResetLocalTracking();
    ResetImuWithScan(unscaled_imus);
    LOG(WARNING) << "MotionInit failed";
  }
  out->status = ::argus::odometry::ProcessStatus::kPropagateOnly;
  out->soft_skip = true;
  SyncStateMirror();
  return true;
}

bool Odometry::Process(::argus::odometry::OdometryOutput* out) {
  if (!initialized_ || out == nullptr) {
    return false;
  }
  if (loop_detect_.exchange(0) == 1) {
    ApplyPendingLoopUpdate();
    loop_cv_.notify_one();
  }
  if (sync_.ConsumeLoopback()) {
    imu_ekf_.init_flag = false;
    imu_ekf_.init_num = 0;
    imu_ekf_.last_pcl_end_time = 0.0;
    imu_ekf_.imu_poses.clear();
    imu_ekf_.mean_acc.setZero();
    imu_ekf_.mean_gyr.setZero();
    imu_pre_scale_initialized_ = false;
    imu_pre_scale_gravity_ = 1.0;
  }
  sync_.SetSlamMode(frontend::kOnlyLio);
  frontend::LidarMeasureGroup meas;
  if (!sync_.Sync(meas)) {
    out->status = ::argus::odometry::ProcessStatus::kNoPackage;
    return false;
  }
  if (!meas.lidar || meas.lidar->empty()) {
    out->status = ::argus::odometry::ProcessStatus::kEmptyLidar;
    out->soft_skip = true;
    return true;
  }

  sensor::PointCloudXYZI pl = *meas.lidar;
  // Argus stores per-point relative time in milliseconds, while the original
  // Voxel-SLAM deskew and motion-initialization equations consume seconds.
  // SensorSync deliberately keeps the shared representation unchanged, so
  // normalize the private working copy at the Voxel-SLAM boundary.
  for (sensor::PointType& point : pl.points) {
    point.curvature *= 1e-3f;
  }
  std::sort(pl.points.begin(), pl.points.end(),
            [](const sensor::PointType& a, const sensor::PointType& b) {
              return a.curvature < b.curvature;
            });
  while (!pl.points.empty() && pl.points.back().curvature > 0.11f) {
    pl.points.pop_back();
  }
  pl.width = static_cast<std::uint32_t>(pl.points.size());
  pl.height = pl.empty() ? 0 : 1;
  if (pl.empty()) {
    sensor::PointType pad;
    pad.curvature = 0.0f;
    pl.push_back(pad);
    pad.curvature = 0.09f;
    pl.push_back(pad);
  }

  std::deque<sensor::ImuData> imus;
  for (const auto& mg : meas.measures) {
    imus.insert(imus.end(), mg.imu.begin(), mg.imu.end());
  }
  imu_ekf_.pcl_beg_time = meas.lidar_frame_beg_time;
  imu_ekf_.pcl_end_time = meas.lidar_frame_end_time > 0
                              ? meas.lidar_frame_end_time
                              : meas.lidar_frame_beg_time;
  // Initialization recomputes deskew for each candidate pose. Retain the raw
  // time-stamped scan instead of deskewing an already deskewed scan again.
  sensor::PointCloudXYZI initialization_scan;
  if (motion_init_flag_) {
    initialization_scan = pl;
    // Initialization re-deskews raw observations, so retain a real observed
    // point/time per voxel instead of averaging asynchronously acquired data.
    sensor::PointCloudXYZI initialization_mid = initialization_scan;
    DownsampleClose(&initialization_scan, config_.down_size);
    if (initialization_scan.size() < 1000) {
      initialization_scan = std::move(initialization_mid);
      DownsampleClose(&initialization_scan, config_.down_size / 2.0);
    }
    std::sort(initialization_scan.points.begin(), initialization_scan.points.end(),
              [](const auto& a, const auto& b) { return a.curvature < b.curvature; });
  }
  const sensor::ImuData* imu_after_end = nullptr;
  if (!meas.measures.empty() && meas.measures.back().imu_after_end) {
    imu_after_end = &*meas.measures.back().imu_after_end;
  }
  const std::deque<sensor::ImuData> imus_raw = imus;
  const int ekf_ret = imu_ekf_.Process(&x_curr_, &pl, &imus, imu_after_end);
  if (imu_ekf_.init_flag && !imu_pre_scale_initialized_) {
    imu_pre_scale_gravity_ = imu_ekf_.scale_gravity;
    imu_pre_scale_initialized_ = true;
    init_buf_.scale_gravity = imu_pre_scale_gravity_;
    LOG(INFO) << "imupre_scale_gravity=" << imu_pre_scale_gravity_;
  }
  if (ekf_ret == 0) {
    out->status = ::argus::odometry::ProcessStatus::kPropagateOnly;
    out->soft_skip = true;
    SyncStateMirror();
    return true;
  }

  // Keep the deskewed scan for publication. Estimation and mapping still
  // use the same voxel averages, computed directly from that scan.
  sensor::PointCloudXYZI deskewed;
  if (motion_init_flag_) {
    const double init_leaf = std::max(config_.down_size, 0.5);
    DownsampleVoxel(&pl, init_leaf);
  } else {
    std::swap(deskewed, pl);
    DownsampleVoxel(deskewed, tracking_leaf_size_, &pl);
    if (pl.size() < 500) {
      DownsampleVoxel(deskewed, tracking_leaf_size_ / 2.0, &pl);
    }
  }

  if (motion_init_flag_) {
    // The upstream initializer first aligns scans against a local KD map.
    // Pure IMU propagation provides no observable translational bootstrap and
    // leaves gravity BA fitting misaligned clouds. Reuse the existing KD LIO.
    auto bootstrap = std::make_shared<PointVarList>();
    InitPointVars(extrin_, pl, config_.dept_err, config_.beam_err, bootstrap.get());
    if (kd_odom_.SeedOrReady(*bootstrap, x_curr_))
      (void)kd_odom_.Estimate(bootstrap, &x_curr_);
    init_buf_.clouds.push_back(
        std::make_shared<sensor::PointCloudXYZI>(std::move(initialization_scan)));
    init_buf_.imus.push_back(imus);
    init_buf_.beg_times.push_back(meas.lidar_frame_beg_time);
    const size_t idx = init_buf_.clouds.size() - 1;
    if (idx < x_buf_.size()) {
      x_buf_[idx] = x_curr_;
    }
    if (idx > 0 && idx <= imu_pres_.size() + 1) {
      auto* pre = new ImuPreintegration(x_buf_[idx - 1].bg, x_buf_[idx - 1].ba);
      pre->scale_gravity = imu_pre_scale_gravity_;
      pre->PushImu(imus);
      imu_pres_.push_back(pre);
    }
    return TryMotionInit(out, imus_raw);
  }

  system_ready_ = true;
  auto pvec = std::make_shared<PointVarList>();
  InitPointVars(extrin_, pl, config_.dept_err, config_.beam_err, pvec.get());

  // The EKF already advanced through this packet even if LiDAR matching
  // rejects the scan. Keep the same interval for the next window factor.
  if (win_count_ > 0) {
    if (!pending_imu_preintegration_) {
      const auto& previous = x_buf_[static_cast<std::size_t>(win_count_ - 1)];
      pending_imu_preintegration_ =
          std::make_unique<ImuPreintegration>(previous.bg, previous.ba);
      pending_imu_preintegration_->scale_gravity = imu_pre_scale_gravity_;
    }
    pending_imu_preintegration_->PushImu(imus);
  }
  bool ok = true;
  if (feat_map_.empty()) {
    // Bootstrap like Voxel-SLAM lio_state_estimation_kdtree.
    if (kd_odom_.SeedOrReady(*pvec, x_curr_)) {
      ok = kd_odom_.Estimate(pvec, &x_curr_);
    }
  } else {
    ok = LioStateEstimation(pvec);
  }
  // Voxel-SLAM still inserts a degenerate scan into the window, then resets
  // after degrade_bound consecutive-net failures.
  if (ok) {
    if (degrade_cnt_ > 0) {
      --degrade_cnt_;
    }
  } else {
    ++degrade_cnt_;
    LOG_EVERY_N(WARNING, 5) << "LIO fail degrade_cnt=" << degrade_cnt_ << "/"
                            << config_.degrade_bound;
  }

  VectorList<3> pwld;
  UpdateWorldVars(x_curr_, pvec.get(), &pwld);

  // Voxel-SLAM tracking: insert → cut → recut → degrade check → LocalBA →
  // enqueue x_buf[0] → margi. After MotionInit the same-iteration margi
  // leaves win_count = win_size-1, so this write stays in [0, win_size).
  if (win_count_ >= config_.win_size) {
    MarginalizeOldestFrame();
  }
  x_buf_[static_cast<size_t>(win_count_)] = x_curr_;
  pvec_buf_[static_cast<size_t>(win_count_)] = pvec;
  if (pending_imu_preintegration_) {
    imu_pres_.push_back(pending_imu_preintegration_.get());
    pending_imu_preintegration_.release();
  }

  {
    std::lock_guard<std::mutex> lock(map_mutex_);
    CutVoxel_multi(feat_map_, pvec, win_count_, feat_map_slide_,
                   config_.win_size, pwld, sws_);
    if (history_kfsize_ > 0) {
      KeyframeLoading(&feat_map_, keyframes_, x_curr_.p, 10.0,
                      config_.win_size, &history_kfsize_, jour_);
    }
  }

  ++win_count_;
  if (degrade_cnt_ > config_.degrade_bound) {
    SystemReset(imus_raw);
    out->status = ::argus::odometry::ProcessStatus::kPropagateOnly;
    out->soft_skip = true;
    SyncStateMirror();
    return true;
  }
  if (win_count_ >= config_.win_size) {
    LocalBaIfReady();
    EnqueueLoopScan();
    MarginalizeOldestFrame();
  }
  SyncStateMirror();

  out->state = state_mirror_;
  out->timestamp = x_curr_.t;
  out->undistorted =
      std::make_shared<sensor::PointCloudXYZI>(std::move(deskewed));
  out->map_updated = true;
  out->status = ::argus::odometry::ProcessStatus::kOk;
  return true;
}

}  // namespace vxslam
}  // namespace argus
