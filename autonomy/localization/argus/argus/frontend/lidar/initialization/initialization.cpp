/*
 * Copyright 2026 The Openbot Authors
 */
#include "frontend/lidar/initialization/initialization.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>

#include "common/math/so3.hpp"
#include "frontend/lidar/local_mapping/li_ba_optimizer.hpp"
#include "frontend/lidar/imu/imu_step.hpp"
#include "frontend/lidar/odometry/point_cov.hpp"
#include "glog/logging.h"

namespace argus {
namespace vxslam {
namespace {

struct ScopedFrontendVoxelParameters {
  double min_eigen_value = vxslam::min_eigen_value;
  std::vector<double> plane_thresholds = vxslam::plane_eigenvalue_thresholds;

  ~ScopedFrontendVoxelParameters() {
    vxslam::min_eigen_value = min_eigen_value;
    vxslam::plane_eigenvalue_thresholds.swap(plane_thresholds);
  }
};

}  // namespace

namespace initialization_internal {

// Check the pose directions supported by distinct plane voxels. Rotational
// columns are scaled by the RMS lever arm so metres and radians do not make
// the relative spectrum depend on the units or the depth of this scene.
bool HasIndependentPlaneSupport(const LidarFactor& factors,
                                const Eigen::Vector3d& center,
                                const Eigen::Vector3d& normal_eigenvalues) {
  constexpr std::size_t kMinPlaneVoxels = 30;
  constexpr double kMinNormalCount = 6.0;
  constexpr double kMinNormalRatio = 0.15;
  constexpr double kMinPoseRatio = 0.015;
  if (factors.pcr_adds.size() != factors.eig_vectors.size() ||
      factors.pcr_adds.size() < kMinPlaneVoxels ||
      !normal_eigenvalues.allFinite() ||
      normal_eigenvalues[0] < kMinNormalCount ||
      normal_eigenvalues[0] < kMinNormalRatio * normal_eigenvalues[2]) {
    return false;
  }
  using PoseMatrix = Eigen::Matrix<double, 6, 6>;
  using PoseJacobian = Eigen::Matrix<double, 6, 1>;
  PoseMatrix information = PoseMatrix::Zero();
  double sum_r2 = 0.0;
  std::size_t count = 0;
  for (std::size_t i = 0; i < factors.pcr_adds.size(); ++i) {
    const auto& cluster = factors.pcr_adds[i];
    if (cluster.N <= 0) continue;
    const Eigen::Vector3d normal = factors.eig_vectors[i].col(0);
    const Eigen::Vector3d lever = cluster.v / cluster.N - center;
    if (!normal.allFinite() || !lever.allFinite()) continue;
    PoseJacobian j;
    j << lever.cross(normal), normal;
    information.noalias() += j * j.transpose();
    sum_r2 += lever.squaredNorm();
    ++count;
  }
  if (count < kMinPlaneVoxels || !std::isfinite(sum_r2)) return false;
  PoseJacobian scales = PoseJacobian::Ones();
  scales.head<3>().setConstant(1.0 / std::max(0.5, std::sqrt(sum_r2 / count)));
  information = (scales.asDiagonal() * information * scales.asDiagonal()).eval();
  const Eigen::SelfAdjointEigenSolver<PoseMatrix> eigen(
      information, Eigen::EigenvaluesOnly);
  return eigen.info() == Eigen::Success && eigen.eigenvalues().allFinite() &&
         eigen.eigenvalues()[5] > 0.0 &&
         eigen.eigenvalues()[0] / eigen.eigenvalues()[5] >= kMinPoseRatio;
}

}  // namespace initialization_internal

bool AlignGravity(const std::deque<sensor::ImuData>& imus, ImuState* x,
                  double scale_gravity) {
  if (x == nullptr || imus.size() < 10) {
    return false;
  }
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  for (const auto& imu : imus) {
    mean += imu.linear_acceleration;
  }
  mean /= static_cast<double>(imus.size());
  x->SetZero();
  x->g = -mean * scale_gravity;
  return true;
}

bool MotionInitReady(int buffered_scans, int min_scans) {
  return buffered_scans >= min_scans;
}

void AlignGravityStates(std::vector<ImuState>* xs) {
  if (xs == nullptr || xs->empty()) {
    return;
  }
  Eigen::Vector3d g0 = (*xs)[0].g;
  Eigen::Vector3d n0 = g0 / g0.norm();
  Eigen::Vector3d n1(0, 0, 1);
  if (n0[2] < 0) {
    n1[2] = -1;
  }
  Eigen::Vector3d rotvec = n0.cross(n1);
  const double rnorm = rotvec.norm();
  if (rnorm < 1e-12) {
    return;
  }
  rotvec /= rnorm;
  const Eigen::AngleAxisd angaxis(std::asin(std::min(1.0, rnorm)), rotvec);
  const Eigen::Matrix3d rot = angaxis.matrix();
  g0 = rot * g0;
  const Eigen::Vector3d p0 = (*xs)[0].p;
  for (ImuState& x : *xs) {
    x.p = rot * (x.p - p0) + p0;
    x.R = rot * x.R;
    x.v = rot * x.v;
    x.g = g0;
  }
}

void MotionBlur(const sensor::PointCloudXYZI& pl, PointVarList* pvec,
                ImuState xc, const ImuState& xl,
                const std::deque<sensor::ImuData>& imus, double pcl_beg_time,
                const ImuState& extrin, bool point_notime) {
  if (pvec == nullptr) {
    return;
  }
  pvec->clear();
  pvec->reserve(pl.size());
  if (pl.empty()) {
    return;
  }

  PointVar pv;
  pv.var.setIdentity();
  if (point_notime || imus.size() < 2) {
    for (const sensor::PointType& point : pl.points) {
      pv.pnt = extrin.R * Eigen::Vector3d(point.x, point.y, point.z) + extrin.p;
      pvec->push_back(pv);
    }
    return;
  }

  Eigen::Vector3d vel_imu(xc.v);
  Eigen::Vector3d pos_imu(xc.p);
  Eigen::Matrix3d R_imu(xc.R);
  std::vector<ImuState> imu_poses;
  imu_poses.reserve(imus.size() - 1);
  for (auto it = imus.end() - 1; it != imus.begin(); --it) {
    const sensor::ImuData& head = *(it - 1);
    const sensor::ImuData& tail = *it;
    const Eigen::Vector3d angvel =
        0.5 * (head.angular_velocity + tail.angular_velocity) - xl.bg;
    const Eigen::Vector3d tail_force = tail.linear_acceleration - xl.ba;
    const Eigen::Vector3d head_force = head.linear_acceleration - xl.ba;
    const double dt = head.time - tail.time;
    const auto step = imu_internal::ProjectImuEndpoints(angvel, tail_force, head_force, dt);
    const Eigen::Vector3d world_acc = R_imu * step.average_body_force + xc.g;
    pos_imu += vel_imu * dt + 0.5 * world_acc * dt * dt;
    vel_imu += world_acc * dt;
    R_imu *= step.rotation;
    imu_poses.emplace_back(head.time - pcl_beg_time, R_imu, pos_imu, vel_imu,
                           angvel, world_acc);
  }

  const auto append = [&](const sensor::PointType& point, const ImuState& head,
                          double dt) {
    const Eigen::Matrix3d rotation = head.R * math::Exp(head.bg, dt);
    const Eigen::Vector3d translation =
        head.p + head.v * dt + 0.5 * head.ba * dt * dt - xc.p;
    const Eigen::Vector3d lidar_point(point.x, point.y, point.z);
    pv.pnt = xc.R.transpose() *
             (rotation * (extrin.R * lidar_point + extrin.p) + translation);
    pvec->push_back(pv);
  };
  std::size_t remaining = pl.points.size();
  double tail_offset = imus.back().time - pcl_beg_time;
  for (const ImuState& head : imu_poses) {
    while (remaining > 0 && pl.points[remaining - 1].curvature >= head.t) {
      const auto& point = pl.points[--remaining];
      append(point, head, std::min<double>(point.curvature, tail_offset) - head.t);
    }
    if (remaining == 0) {
      return;
    }
    tail_offset = head.t;
  }
  // Uncovered early firings use the oldest available pose rather than being lost.
  while (remaining > 0) {
    append(pl.points[--remaining], imu_poses.back(), 0.0);
  }
}

int MotionInit(MotionInitInput* input, Eigen::MatrixXd* hess,
               LidarFactor* voxhess, std::vector<ImuState>* x_buf,
               std::unordered_map<VoxelKey, SlidingOctree*>* surf_map,
               std::unordered_map<VoxelKey, SlidingOctree*>* surf_map_slide,
               std::vector<PointVarListPtr>* pvec_buf, int win_size,
               std::vector<std::vector<FrameWindow*>>* sws, ImuState* x_curr,
               std::deque<ImuPreintegration*>* imu_pre_buf) {
  if (input == nullptr || voxhess == nullptr || x_buf == nullptr ||
      surf_map == nullptr || surf_map_slide == nullptr || pvec_buf == nullptr ||
      sws == nullptr || sws->empty() || x_curr == nullptr ||
      imu_pre_buf == nullptr) {
    return 0;
  }
  if (static_cast<int>(input->clouds.size()) < win_size ||
      static_cast<int>(x_buf->size()) < win_size) {
    return 0;
  }

  VectorList<3> pwld;
  int converge_flag = 0;
  const ScopedFrontendVoxelParameters original_parameters;
  min_eigen_value = 0.02;
  for (double& v : plane_eigenvalue_thresholds) {
    v = 1.0 / 4.0;
  }

  double converge_thre = 0.05;
  bool is_degrade = true;
  Eigen::Vector3d eigvalue = Eigen::Vector3d::Zero();

  for (int iterCnt = 0; iterCnt < 10; ++iterCnt) {
    if (converge_flag == 1) {
      min_eigen_value = original_parameters.min_eigen_value;
      plane_eigenvalue_thresholds = original_parameters.plane_thresholds;
    }

    for (auto& kv : *surf_map) {
      kv.second->clear_slwd((*sws)[0]);
      delete kv.second;
    }
    surf_map->clear();
    surf_map_slide->clear();

    for (int i = 0; i < win_size; ++i) {
      pwld.clear();
      if (!(*pvec_buf)[static_cast<size_t>(i)]) {
        (*pvec_buf)[static_cast<size_t>(i)] = std::make_shared<PointVarList>();
      }
      (*pvec_buf)[static_cast<size_t>(i)]->clear();
      const int l = i == 0 ? i : i - 1;
      MotionBlur(*input->clouds[static_cast<size_t>(i)],
                 (*pvec_buf)[static_cast<size_t>(i)].get(),
                 (*x_buf)[static_cast<size_t>(i)],
                 (*x_buf)[static_cast<size_t>(l)],
                 input->imus[static_cast<size_t>(i)],
                 input->beg_times[static_cast<size_t>(i)], input->extrin,
                 input->point_notime);

      if (converge_flag == 1) {
        for (PointVar& pv : *(*pvec_buf)[static_cast<size_t>(i)]) {
          CalcBodyVar(pv.pnt, static_cast<float>(input->dept_err),
                      static_cast<float>(input->beam_err), &pv.var);
        }
        UpdateWorldVars((*x_buf)[static_cast<size_t>(i)],
                        (*pvec_buf)[static_cast<size_t>(i)].get(), &pwld);
      } else {
        for (PointVar& pv : *(*pvec_buf)[static_cast<size_t>(i)]) {
          pwld.push_back((*x_buf)[static_cast<size_t>(i)].R * pv.pnt +
                         (*x_buf)[static_cast<size_t>(i)].p);
        }
      }
      CutVoxel(*surf_map, (*pvec_buf)[static_cast<size_t>(i)], i,
               *surf_map_slide, win_size, pwld, (*sws)[0]);
    }

    voxhess->clear();
    voxhess->win_size = win_size;
    for (auto& kv : *surf_map) {
      kv.second->Recut(win_size, *x_buf, (*sws)[0]);
      kv.second->CollectFactors(*voxhess);
    }
    if (voxhess->plvec_voxels.size() < 10) {
      break;
    }

    GravityLiBaOptimizer opt_lsv;
    opt_lsv.fixed_gravity_magnitude = input->gravity_magnitude;
    std::vector<double> resis;
    opt_lsv.DampingIter(*x_buf, *voxhess, *imu_pre_buf, resis, hess, 3);

    for (int i = 0; i < win_size - 1 && !imu_pre_buf->empty(); ++i) {
      delete imu_pre_buf->front();
      imu_pre_buf->pop_front();
    }
    imu_pre_buf->clear();
    for (int i = 1; i < win_size; ++i) {
      imu_pre_buf->push_back(
          new ImuPreintegration((*x_buf)[static_cast<size_t>(i - 1)].bg,
                                (*x_buf)[static_cast<size_t>(i - 1)].ba));
      imu_pre_buf->back()->PushImu(input->imus[static_cast<size_t>(i)]);
    }

    if (resis.size() >= 2 &&
        std::fabs(resis[0] - resis[1]) / std::max(resis[0], 1e-9) <
            converge_thre &&
        iterCnt >= 2) {
      Eigen::Matrix3d nnt = Eigen::Matrix3d::Zero();
      for (Eigen::Matrix3d& evec : voxhess->eig_vectors) {
        const Eigen::Vector3d v3 = evec.col(0);
        nnt += v3 * v3.transpose();
      }
      const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> saes(nnt);
      eigvalue = saes.eigenvalues();
      is_degrade = eigvalue[0] < 15.0 &&
                   !initialization_internal::HasIndependentPlaneSupport(
                       *voxhess, x_buf->front().p, eigvalue);
      if (!is_degrade && eigvalue[0] < 15.0) {
        VLOG(1) << "MotionInit accepted independent plane support; normal eig="
                << eigvalue.transpose();
      }
      converge_thre = 0.01;
      if (converge_flag == 0) {
        AlignGravityStates(x_buf);
        converge_flag = 1;
        continue;
      }
      break;
    }
  }

  *x_curr = (*x_buf)[static_cast<size_t>(win_size - 1)];
  const double gnm = x_curr->g.norm();
  if (is_degrade || gnm < 9.6 || gnm > 10.0) {
    converge_flag = 0;
  }
  if (converge_flag == 0) {
    for (auto& kv : *surf_map) {
      kv.second->clear_slwd((*sws)[0]);
      delete kv.second;
    }
    surf_map->clear();
    surf_map_slide->clear();
  }

  VLOG(1) << "motion_init eig=" << eigvalue.transpose()
          << " flag=" << converge_flag << " gravity=" << gnm
          << " plane_factors=" << voxhess->plvec_voxels.size();
  input->clouds.clear();
  input->imus.clear();
  input->beg_times.clear();
  return converge_flag;
}

}  // namespace vxslam
}  // namespace argus
