// Copyright 2026 Caio Mauro
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the Caio Mauro nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include "imu_pose_predictor.hpp"

#include <vector>

#include <gtest/gtest.h>

namespace {

using basalt_wrapper::ImuPosePredictor;
using State = ImuPosePredictor::State;
using Imu = ImuPosePredictor::Imu;

constexpr int64_t kSecond = 1000000000;
const Eigen::Vector3d kGravity(0, 0, -9.81);

Imu sample(int64_t t_ns, const Eigen::Vector3d &accel = -kGravity,
           const Eigen::Vector3d &gyro = Eigen::Vector3d::Zero()) {
  Imu imu;
  imu.t_ns = t_ns;
  imu.accel = accel;
  imu.gyro = gyro;
  return imu;
}

TEST(ImuPosePredictor, CancelsGravityInTiltedBodyAndSubtractsBothBiases) {
  ImuPosePredictor predictor(32, kGravity);
  State anchor;
  anchor.T_w_i.so3() = Sophus::SO3d::exp(Eigen::Vector3d(0.4, -0.3, 0.2));
  anchor.bias_accel = Eigen::Vector3d(0.02, -0.05, 0.1);
  anchor.bias_gyro = Eigen::Vector3d(0.001, 0.002, -0.003);
  const Eigen::Vector3d accel =
      anchor.T_w_i.so3().inverse() * (-kGravity) + anchor.bias_accel;

  std::vector<State> poses;
  const auto publish = [&](const State &state) { poses.push_back(state); };
  ASSERT_TRUE(predictor.correct(anchor, publish));
  for (int64_t i = 1; i <= 10; ++i) {
    predictor.addImu(sample(i * kSecond / 100, accel, anchor.bias_gyro), publish);
  }
  ASSERT_EQ(poses.size(), 10u);
  EXPECT_EQ(poses.back().t_ns, kSecond / 10);
  for (const auto &state : poses) {
    EXPECT_LT(state.T_w_i.translation().norm(), 1e-12);
    EXPECT_LT(state.vel_w_i.norm(), 1e-12);
    EXPECT_LT((anchor.T_w_i.so3().inverse() * state.T_w_i.so3()).log().norm(),
              1e-12);
  }
}

TEST(ImuPosePredictor, MatchesBasaltPreintegrationForVariableSteps) {
  ImuPosePredictor predictor(32, kGravity);
  State anchor;
  anchor.t_ns = kSecond;
  anchor.T_w_i.translation() = Eigen::Vector3d(0.5, 1, -2);
  anchor.T_w_i.so3() = Sophus::SO3d::exp(Eigen::Vector3d(0.2, 0.3, -0.1));
  anchor.vel_w_i = Eigen::Vector3d(0.8, -0.2, 0.1);
  anchor.bias_gyro = Eigen::Vector3d(0.003, 0.002, -0.001);
  anchor.bias_accel = Eigen::Vector3d(0.06, -0.02, 0.08);
  basalt::IntegratedImuMeasurement<double> integrated(
      anchor.t_ns, anchor.bias_gyro, anchor.bias_accel);
  std::vector<State> poses;
  const auto publish = [&](const State &state) { poses.push_back(state); };
  ASSERT_TRUE(predictor.correct(anchor, publish));

  for (int64_t i = 1; i <= 5; ++i) {
    const Imu imu = sample(anchor.t_ns + i * i * kSecond / 1000,
                           Eigen::Vector3d(0.5 * i, -0.2, 9.7),
                           Eigen::Vector3d(0.2, 0.1 * i, -0.3));
    integrated.integrate(imu, Eigen::Vector3d::Ones(), Eigen::Vector3d::Ones());
    State expected;
    integrated.predictState(anchor, kGravity, expected);
    predictor.addImu(imu, publish);

    ASSERT_EQ(poses.size(), static_cast<std::size_t>(i));
    EXPECT_EQ(poses.back().t_ns, imu.t_ns);
    EXPECT_TRUE(poses.back().T_w_i.matrix().isApprox(expected.T_w_i.matrix(),
                                                     1e-12));
    EXPECT_TRUE(poses.back().vel_w_i.isApprox(expected.vel_w_i, 1e-12));
  }
}

TEST(ImuPosePredictor, ReplaysDelayedCorrectionWithoutRepublishingOldStamps) {
  ImuPosePredictor predictor(32, kGravity);
  std::vector<State> poses;
  const auto publish = [&](const State &state) { poses.push_back(state); };
  predictor.addImu(sample(kSecond), publish);
  predictor.addImu(sample(2 * kSecond), publish);
  EXPECT_TRUE(poses.empty());

  State anchor;
  anchor.t_ns = kSecond / 2;
  ASSERT_TRUE(predictor.correct(anchor, publish));
  ASSERT_EQ(poses.size(), 2u);
  EXPECT_EQ(poses[0].t_ns, kSecond);
  EXPECT_EQ(poses[1].t_ns, 2 * kSecond);

  // The visual timestamp is between IMU samples. Both the corrected velocity
  // and the new bias must be used from that exact timestamp, including replay.
  anchor.t_ns = 3 * kSecond / 2;
  anchor.T_w_i.translation().x() = 5.0;
  anchor.vel_w_i.x() = 2.0;
  anchor.bias_accel.x() = -1.0;
  ASSERT_TRUE(predictor.correct(anchor, publish));
  predictor.addImu(sample(2 * kSecond), publish);
  predictor.addImu(sample(3 * kSecond / 2), publish);
  EXPECT_EQ(poses.size(), 2u);

  predictor.addImu(sample(3 * kSecond), publish);
  ASSERT_EQ(poses.size(), 3u);
  EXPECT_EQ(poses.back().t_ns, 3 * kSecond);
  EXPECT_NEAR(poses.back().T_w_i.translation().x(), 9.125, 1e-12);
  EXPECT_NEAR(poses.back().vel_w_i.x(), 3.5, 1e-12);
}

TEST(ImuPosePredictor, WaitsForSufficientHistoryAndCanResumeAfterReset) {
  ImuPosePredictor predictor(2, kGravity);
  std::vector<State> poses;
  const auto publish = [&](const State &state) { poses.push_back(state); };
  predictor.addImu(sample(kSecond), publish);
  predictor.addImu(sample(2 * kSecond), publish);
  predictor.addImu(sample(3 * kSecond), publish);

  State anchor;
  EXPECT_FALSE(predictor.correct(anchor, publish));
  EXPECT_TRUE(poses.empty());

  anchor.t_ns = kSecond;
  ASSERT_TRUE(predictor.correct(anchor, publish));
  ASSERT_EQ(poses.size(), 2u);
  EXPECT_EQ(poses.front().t_ns, 2 * kSecond);

  predictor.reset();
  predictor.addImu(sample(4 * kSecond), publish);
  EXPECT_EQ(poses.size(), 2u);
  anchor.t_ns = 3 * kSecond;
  ASSERT_TRUE(predictor.correct(anchor, publish));
  ASSERT_EQ(poses.size(), 3u);
  EXPECT_EQ(poses.back().t_ns, 4 * kSecond);
}

}  // namespace
