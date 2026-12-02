/*
 * Copyright 2026 The Openbot Authors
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

#include "frontend/lidar/imu/imu_preintegration.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <deque>

namespace argus {
namespace vxslam {
namespace {

TEST(ImuPreintegration, MidPointIntegrationProducesFiniteCost) {
  g_noise_meas.setIdentity();
  g_noise_meas *= 1e-4;
  g_noise_walk.setIdentity();
  g_noise_walk *= 1e-6;

  ImuPreintegration pre;
  std::deque<sensor::ImuData> imus;
  for (int i = 0; i < 20; ++i) {
    sensor::ImuData imu;
    imu.time = 0.01 * i;
    imu.linear_acceleration = Eigen::Vector3d(0.0, 0.0, 9.8);
    imu.angular_velocity = Eigen::Vector3d(0.01, 0.0, 0.0);
    imus.push_back(imu);
  }
  pre.PushImu(imus);
  EXPECT_GT(pre.dtime, 0.0);

  ImuState a;
  ImuState b = a;
  b.t = pre.dtime;
  b.p = pre.p_delta;
  b.v = pre.v_delta;
  b.R = pre.R_delta;
  Eigen::MatrixXd jtj;
  Eigen::VectorXd gg;
  const double cost = pre.Evaluate(a, b, jtj, gg, true);
  EXPECT_TRUE(std::isfinite(cost));
  EXPECT_EQ(jtj.rows(), 30);
  EXPECT_EQ(jtj.cols(), 30);
}

TEST(ImuPreintegration, BiasJacobiansMatchFiniteDifferences) {
  g_noise_meas.setIdentity(); g_noise_meas *= .1;
  g_noise_walk.setIdentity(); g_noise_walk *= .0001;
  ImuPreintegration pre;
  std::deque<sensor::ImuData> samples;
  for (int i = 0; i < 41; ++i) {
    sensor::ImuData sample;
    sample.time = .0025 * i;
    sample.angular_velocity = Eigen::Vector3d(.1, .2, .3);
    sample.linear_acceleration = Eigen::Vector3d(1, 2, 9.8);
    samples.push_back(sample);
  }
  pre.PushImu(samples);
  ImuState a, b;
  a.R = math::Exp(Eigen::Vector3d(.2, -.1, .3));
  a.p = Eigen::Vector3d(1, 2, 3); a.v = Eigen::Vector3d(.4, .5, .6);
  a.g = Eigen::Vector3d(0, 0, -9.81); b = a;
  b.R = a.R * pre.R_delta * math::Exp(Eigen::Vector3d(.01, .01, -.01));
  b.p = a.p + a.v * pre.dtime + .5 * pre.dtime * pre.dtime * a.g +
        a.R * pre.p_delta + Eigen::Vector3d(.01, -.01, .02);
  b.v = a.v + pre.dtime * a.g + a.R * pre.v_delta + Eigen::Vector3d(.01, .01, .01);
  Eigen::MatrixXd hessian;
  Eigen::VectorXd gradient;
  pre.Evaluate(a, b, hessian, gradient, true);
  for (int axis = 9; axis < 15; ++axis) {
    auto plus = pre, minus = pre; auto ap = a, am = a;
    Eigen::Matrix<double, 15, 1> delta = Eigen::Matrix<double, 15, 1>::Zero();
    delta[axis] = 1e-6;
    ap += delta; am += -delta; plus.ApplyDelta(delta); minus.ApplyDelta(-delta);
    Eigen::MatrixXd unused_hessian; Eigen::VectorXd unused_gradient;
    const double fp = plus.Evaluate(ap, b, unused_hessian, unused_gradient, false);
    const double fm = minus.Evaluate(am, b, unused_hessian, unused_gradient, false);
    const double numerical = (fp - fm) / 4e-6;
    const double tolerance = 1e-5 * std::max(1., std::abs(numerical));
    EXPECT_NEAR(gradient[axis], numerical, tolerance);
  }
}

TEST(ImuPreintegration, UsesCurrentStartingStateBias) {
  g_noise_meas.setIdentity(); g_noise_walk.setIdentity();
  ImuPreintegration pre;
  for (int i = 0; i < 40; ++i)
    pre.AddImu(Eigen::Vector3d(.1, .2, .3), Eigen::Vector3d(1, 2, 3), .0025);
  ImuState a, b;
  a.g.setZero();
  a.bg = Eigen::Vector3d(.01, -.02, .03);
  a.ba = Eigen::Vector3d(.1, .2, -.1); b = a;
  b.R = pre.R_delta * math::Exp(pre.R_bg * a.bg);
  b.p = pre.p_delta + pre.p_bg * a.bg + pre.p_ba * a.ba;
  b.v = pre.v_delta + pre.v_bg * a.bg + pre.v_ba * a.ba;
  Eigen::MatrixXd hessian; Eigen::VectorXd gradient;
  EXPECT_NEAR(pre.Evaluate(a, b, hessian, gradient, true), 0, 1e-12);
}

TEST(ImuPreintegration, RotationInPlaceDoesNotInventTranslation) {
  const Eigen::Vector3d omega(0.8, -0.4, 0.3);
  const Eigen::Vector3d opposite_gravity(0.0, 0.0, 9.81);
  std::deque<sensor::ImuData> samples;
  for (int i = 0; i <= 100; ++i) {
    sensor::ImuData sample;
    sample.time = i * 0.01;
    sample.linear_acceleration =
        math::Exp(omega, sample.time).transpose() * opposite_gravity;
    sample.angular_velocity = omega;
    samples.push_back(sample);
  }
  ImuPreintegration pre;
  pre.PushImu(samples);
  ASSERT_NEAR(pre.dtime, 1.0, 1e-12);
  EXPECT_TRUE(pre.R_delta.isApprox(math::Exp(omega, 1.0), 1e-12));
  EXPECT_LT((pre.v_delta - opposite_gravity).norm(), 1e-10);
  EXPECT_LT((pre.p_delta - 0.5 * opposite_gravity).norm(), 1e-10);

  // A change to the starting gyro/accelerometer bias must predict the
  // variation of a completely re-integrated trajectory, including the
  // endpoint rotation used by the specific-force projection.
  const Eigen::Vector3d perturb_gyro(0.2, -0.3, 0.6);
  const Eigen::Vector3d perturb_accel(-0.4, 0.2, 0.7);
  constexpr double kStep = 1e-6;
  ImuPreintegration plus(kStep * perturb_gyro, kStep * perturb_accel);
  ImuPreintegration minus(-kStep * perturb_gyro, -kStep * perturb_accel);
  plus.PushImu(samples);
  minus.PushImu(samples);
  const Eigen::Vector3d analytic_v = pre.v_bg * perturb_gyro + pre.v_ba * perturb_accel;
  const Eigen::Vector3d analytic_p = pre.p_bg * perturb_gyro + pre.p_ba * perturb_accel;
  EXPECT_LT(((plus.v_delta - minus.v_delta) / (2 * kStep) - analytic_v).norm(), 2e-7);
  EXPECT_LT(((plus.p_delta - minus.p_delta) / (2 * kStep) - analytic_p).norm(), 2e-7);
}

TEST(ImuPreintegration, MergeCombinesDeltas) {
  ImuPreintegration first;
  ImuPreintegration second;
  first.dtime = 0.5;
  second.dtime = 0.25;
  first.p_delta = Eigen::Vector3d(1.0, 0.0, 0.0);
  second.R_delta = math::Exp(Eigen::Vector3d(0.0, 0.0, 0.1));
  first.Merge(second);
  EXPECT_NEAR(first.dtime, 0.75, 1e-12);
}

}  // namespace
}  // namespace vxslam
}  // namespace argus
