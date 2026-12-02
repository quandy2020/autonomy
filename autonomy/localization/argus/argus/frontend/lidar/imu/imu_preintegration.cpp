/*
 * Copyright 2026 The Openbot Authors
 */

#include "frontend/lidar/imu/imu_preintegration.hpp"

#include "common/math/so3.hpp"
#include "frontend/lidar/imu/imu_step.hpp"

namespace argus {
namespace vxslam {

Eigen::Matrix<double, 6, 6> g_noise_meas =
    Eigen::Matrix<double, 6, 6>::Identity();
Eigen::Matrix<double, 6, 6> g_noise_walk =
    Eigen::Matrix<double, 6, 6>::Identity();

ImuPreintegration::ImuPreintegration(const Eigen::Vector3d& bg1,
                                     const Eigen::Vector3d& ba1)
    : bg(bg1), ba(ba1) {}

void ImuPreintegration::PushImu(const std::deque<sensor::ImuData>& imu_batch) {
  imus.insert(imus.end(), imu_batch.begin(), imu_batch.end());
  if (imu_batch.size() < 2) {
    return;
  }
  for (size_t i = 1; i < imu_batch.size(); ++i) {
    const sensor::ImuData& imu1 = imu_batch[i - 1];
    const sensor::ImuData& imu2 = imu_batch[i];
    const double dt = imu2.time - imu1.time;
    const Eigen::Vector3d angular_rate =
        0.5 * (imu1.angular_velocity + imu2.angular_velocity) - bg;
    const Eigen::Vector3d first_force = imu1.linear_acceleration - ba;
    const Eigen::Vector3d last_force = imu2.linear_acceleration - ba;
    AddImuInterval(angular_rate, first_force, last_force, dt);
  }
}

void ImuPreintegration::AddImu(Eigen::Vector3d cur_gyr, Eigen::Vector3d cur_acc,
                               double dt) {
  AddImuInterval(cur_gyr, cur_acc, cur_acc, dt);
}

void ImuPreintegration::AddImuInterval(const Eigen::Vector3d& angular_rate,
                                       const Eigen::Vector3d& first_force,
                                       const Eigen::Vector3d& last_force,
                                       double dt) {
  if (!(dt > 0.0) || !std::isfinite(dt)) return;
  dtime += dt;
  const auto step = imu_internal::ProjectImuEndpoints(angular_rate, first_force,
                                                     last_force, dt);
  const auto model = imu_internal::LinearizeImuStep(step, R_delta, last_force, dt);
  Eigen::Matrix<double, 9, 6> prior_bias;
  prior_bias.topLeftCorner<3, 3>() = R_bg;
  prior_bias.topRightCorner<3, 3>().setZero();
  prior_bias.block<3, 3>(3, 0) = p_bg;
  prior_bias.block<3, 3>(3, 3) = p_ba;
  prior_bias.bottomLeftCorner<3, 3>() = v_bg;
  prior_bias.bottomRightCorner<3, 3>() = v_ba;
  const Eigen::Matrix<double, 9, 6> bias =
      model.motion * prior_bias - model.measurement;
  R_bg = bias.topLeftCorner<3, 3>();
  p_bg = bias.block<3, 3>(3, 0);
  p_ba = bias.block<3, 3>(3, 3);
  v_bg = bias.bottomLeftCorner<3, 3>();
  v_ba = bias.bottomRightCorner<3, 3>();

  cov.topLeftCorner<9, 9>() =
      (model.motion * cov.topLeftCorner<9, 9>() * model.motion.transpose() +
       model.measurement * g_noise_meas * model.measurement.transpose()).eval();
  cov.bottomRightCorner<6, 6>() += g_noise_walk * dt;

  const Eigen::Vector3d acceleration = R_delta * step.average_body_force;
  p_delta += v_delta * dt + 0.5 * dt * dt * acceleration;
  v_delta += dt * acceleration;
  R_delta = R_delta * step.rotation;
}

double ImuPreintegration::Evaluate(ImuState& st1, ImuState& st2,
                                   Eigen::MatrixXd& jtj, Eigen::VectorXd& gg,
                                   bool jac_enable) {
  Eigen::Matrix<double, kStateDim, kStateDim> joca =
      Eigen::Matrix<double, kStateDim, kStateDim>::Zero();
  Eigen::Matrix<double, kStateDim, kStateDim> jocb =
      Eigen::Matrix<double, kStateDim, kStateDim>::Zero();
  Eigen::Matrix<double, kStateDim, 1> rr =
      Eigen::Matrix<double, kStateDim, 1>::Zero();

  // Bias corrections must come from the factor's current starting state.
  // Cached LM deltas omit changes made by EKF/window updates and can drift
  // away from the bias at which this measurement was preintegrated.
  const Eigen::Vector3d delta_bg = st1.bg - bg;
  const Eigen::Vector3d delta_ba = st1.ba - ba;
  const Eigen::Matrix3d R_correct = R_delta * math::Exp(R_bg * delta_bg);
  const Eigen::Vector3d t_correct = p_delta + p_bg * delta_bg + p_ba * delta_ba;
  const Eigen::Vector3d v_correct = v_delta + v_bg * delta_bg + v_ba * delta_ba;

  const Eigen::Matrix3d res_r =
      R_correct.transpose() * st1.R.transpose() * st2.R;
  const Eigen::Vector3d exp_v =
      st1.R.transpose() * (st2.v - st1.v - dtime * st1.g);
  const Eigen::Vector3d res_v = exp_v - v_correct;
  const Eigen::Vector3d exp_t =
      st1.R.transpose() *
      (st2.p - st1.p - st1.v * dtime - 0.5 * dtime * dtime * st1.g);
  const Eigen::Vector3d res_t = exp_t - t_correct;
  const Eigen::Vector3d res_bg = st2.bg - st1.bg;
  const Eigen::Vector3d res_ba = st2.ba - st1.ba;

  rr.block<3, 1>(0, 0) = math::Log(res_r);
  rr.block<3, 1>(3, 0) = res_t;
  rr.block<3, 1>(6, 0) = res_v;
  rr.block<3, 1>(9, 0) = res_bg;
  rr.block<3, 1>(12, 0) = res_ba;

  const Eigen::Matrix<double, 15, 15> cov_inv = cov.inverse();
  if (jac_enable) {
    const Eigen::Matrix3d JR_inv = JrInv(res_r);
    joca.block<3, 3>(0, 0) = -JR_inv * st2.R.transpose() * st1.R;
    jocb.block<3, 3>(0, 0) = JR_inv;
    joca.block<3, 3>(0, 9) =
        -JR_inv * res_r.transpose() * Jr(R_bg * delta_bg) * R_bg;

    joca.block<3, 3>(3, 0) = math::SkewSymmetric(exp_t);
    joca.block<3, 3>(3, 3) = -st1.R.transpose();
    joca.block<3, 3>(3, 6) = -st1.R.transpose() * dtime;
    joca.block<3, 3>(3, 9) = -p_bg;
    joca.block<3, 3>(3, 12) = -p_ba;
    jocb.block<3, 3>(3, 3) = st1.R.transpose();

    joca.block<3, 3>(6, 0) = math::SkewSymmetric(exp_v);
    joca.block<3, 3>(6, 6) = -st1.R.transpose();
    joca.block<3, 3>(6, 9) = -v_bg;
    joca.block<3, 3>(6, 12) = -v_ba;
    jocb.block<3, 3>(6, 6) = st1.R.transpose();

    joca.block<3, 3>(9, 9) = -Eigen::Matrix3d::Identity();
    joca.block<3, 3>(12, 12) = -Eigen::Matrix3d::Identity();
    jocb.block<3, 3>(9, 9) = Eigen::Matrix3d::Identity();
    jocb.block<3, 3>(12, 12) = Eigen::Matrix3d::Identity();

    Eigen::Matrix<double, kStateDim, 2 * kStateDim> joc;
    joc.block<kStateDim, kStateDim>(0, 0) = joca;
    joc.block<kStateDim, kStateDim>(0, kStateDim) = jocb;
    jtj = joc.transpose() * cov_inv * joc;
    gg = joc.transpose() * cov_inv * rr;
  }
  return rr.dot(cov_inv * rr);
}

double ImuPreintegration::EvaluateGravity(ImuState& st1, ImuState& st2,
                                          Eigen::MatrixXd& jtj,
                                          Eigen::VectorXd& gg,
                                          bool jac_enable) {
  Eigen::Matrix<double, kStateDim, kStateDim> joca =
      Eigen::Matrix<double, kStateDim, kStateDim>::Zero();
  Eigen::Matrix<double, kStateDim, kStateDim> jocb =
      Eigen::Matrix<double, kStateDim, kStateDim>::Zero();
  Eigen::Matrix<double, kStateDim, 1> rr =
      Eigen::Matrix<double, kStateDim, 1>::Zero();
  Eigen::Matrix<double, kStateDim, 3> jocg =
      Eigen::Matrix<double, kStateDim, 3>::Zero();

  // Bias corrections must come from the factor's current starting state.
  // Cached LM deltas omit changes made by EKF/window updates and can drift
  // away from the bias at which this measurement was preintegrated.
  const Eigen::Vector3d delta_bg = st1.bg - bg;
  const Eigen::Vector3d delta_ba = st1.ba - ba;
  const Eigen::Matrix3d R_correct = R_delta * math::Exp(R_bg * delta_bg);
  const Eigen::Vector3d t_correct = p_delta + p_bg * delta_bg + p_ba * delta_ba;
  const Eigen::Vector3d v_correct = v_delta + v_bg * delta_bg + v_ba * delta_ba;
  const Eigen::Matrix3d res_r =
      R_correct.transpose() * st1.R.transpose() * st2.R;
  const Eigen::Vector3d exp_v =
      st1.R.transpose() * (st2.v - st1.v - dtime * st1.g);
  const Eigen::Vector3d res_v = exp_v - v_correct;
  const Eigen::Vector3d exp_t =
      st1.R.transpose() *
      (st2.p - st1.p - st1.v * dtime - 0.5 * dtime * dtime * st1.g);
  const Eigen::Vector3d res_t = exp_t - t_correct;
  rr.block<3, 1>(0, 0) = math::Log(res_r);
  rr.block<3, 1>(3, 0) = res_t;
  rr.block<3, 1>(6, 0) = res_v;
  rr.block<3, 1>(9, 0) = st2.bg - st1.bg;
  rr.block<3, 1>(12, 0) = st2.ba - st1.ba;
  const Eigen::Matrix<double, 15, 15> cov_inv = cov.inverse();
  if (jac_enable) {
    const Eigen::Matrix3d JR_inv = JrInv(res_r);
    joca.block<3, 3>(0, 0) = -JR_inv * st2.R.transpose() * st1.R;
    jocb.block<3, 3>(0, 0) = JR_inv;
    joca.block<3, 3>(0, 9) =
        -JR_inv * res_r.transpose() * Jr(R_bg * delta_bg) * R_bg;
    joca.block<3, 3>(3, 0) = math::SkewSymmetric(exp_t);
    joca.block<3, 3>(3, 3) = -st1.R.transpose();
    joca.block<3, 3>(3, 6) = -st1.R.transpose() * dtime;
    joca.block<3, 3>(3, 9) = -p_bg;
    joca.block<3, 3>(3, 12) = -p_ba;
    jocb.block<3, 3>(3, 3) = st1.R.transpose();
    joca.block<3, 3>(6, 0) = math::SkewSymmetric(exp_v);
    joca.block<3, 3>(6, 6) = -st1.R.transpose();
    joca.block<3, 3>(6, 9) = -v_bg;
    joca.block<3, 3>(6, 12) = -v_ba;
    jocb.block<3, 3>(6, 6) = st1.R.transpose();
    joca.block<3, 3>(9, 9) = -Eigen::Matrix3d::Identity();
    joca.block<3, 3>(12, 12) = -Eigen::Matrix3d::Identity();
    jocb.block<3, 3>(9, 9) = Eigen::Matrix3d::Identity();
    jocb.block<3, 3>(12, 12) = Eigen::Matrix3d::Identity();
    jocg.block<3, 3>(3, 0) = st1.R.transpose() * (-0.5 * dtime * dtime);
    jocg.block<3, 3>(6, 0) = st1.R.transpose() * (-dtime);
    Eigen::Matrix<double, kStateDim, 2 * kStateDim + 3> joc;
    joc.block<kStateDim, kStateDim>(0, 0) = joca;
    joc.block<kStateDim, kStateDim>(0, kStateDim) = jocb;
    joc.block<kStateDim, 3>(0, 2 * kStateDim) = jocg;
    jtj = joc.transpose() * cov_inv * joc;
    gg = joc.transpose() * cov_inv * rr;
  }
  return rr.dot(cov_inv * rr);
}

void ImuPreintegration::ApplyDelta(
    const Eigen::Matrix<double, kStateDim, 1>& dxi) {
  dbg_buf = dbg;
  dba_buf = dba;
  dbg += dxi.block<3, 1>(9, 0);
  dba += dxi.block<3, 1>(12, 0);
}

void ImuPreintegration::Merge(const ImuPreintegration& imu2) {
  p_bg += v_bg * imu2.dtime +
          R_delta * (imu2.p_bg - math::SkewSymmetric(imu2.p_delta) * R_bg);
  p_ba += v_ba * imu2.dtime + R_delta * imu2.p_ba;
  v_bg += R_delta * (imu2.v_bg - math::SkewSymmetric(imu2.v_delta) * R_bg);
  v_ba += R_delta * imu2.v_ba;
  R_bg = imu2.R_delta.transpose() * R_bg + imu2.R_bg;

  Eigen::Matrix<double, kStateDim, kStateDim> Ai =
      Eigen::Matrix<double, kStateDim, kStateDim>::Identity();
  Eigen::Matrix<double, kStateDim, kStateDim> Bi =
      Eigen::Matrix<double, kStateDim, kStateDim>::Identity();
  Ai.block<3, 3>(0, 0) = imu2.R_delta.transpose();
  Ai.block<3, 3>(3, 0) = -R_delta * math::SkewSymmetric(imu2.p_delta);
  Ai.block<3, 3>(3, 6) = Eigen::Matrix3d::Identity() * imu2.dtime;
  Ai.block<3, 3>(6, 0) = -R_delta * math::SkewSymmetric(imu2.v_delta);
  Bi.block<3, 3>(3, 3) = R_delta;
  Bi.block<3, 3>(6, 6) = R_delta;
  cov = Ai * cov * Ai.transpose() + Bi * imu2.cov * Bi.transpose();

  p_delta += v_delta * imu2.dtime + R_delta * imu2.p_delta;
  v_delta += R_delta * imu2.v_delta;
  R_delta = R_delta * imu2.R_delta;
  dtime += imu2.dtime;
}

}  // namespace vxslam
}  // namespace argus
