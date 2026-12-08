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


#include <Eigen/Dense>
#include <basalt/calibration/calib_bias.hpp>
#include <gtest/gtest.h>

namespace {

template <class Calibration>
void checkResidualCompensation(const Calibration &calibration,
                               const Eigen::Vector3d &reference,
                               const Eigen::Vector3d &residual) {
  const Eigen::Vector3d raw =
      calibration.invertCalibration(reference + residual);
  const Eigen::Vector3d calibrated = calibration.getCalibrated(raw);
  const Eigen::Vector3d queue_input =
      calibration.invertCalibration(calibrated - residual);
  EXPECT_LT((calibration.getCalibrated(queue_input) - reference).norm(), 1e-12);

  // A subsequent moving sample must retain its motion after bias removal.
  const Eigen::Vector3d motion(0.12, -0.23, 0.34);
  const Eigen::Vector3d moving_raw =
      calibration.invertCalibration(reference + residual + motion);
  const Eigen::Vector3d moving_queue_input = calibration.invertCalibration(
      calibration.getCalibrated(moving_raw) - residual);
  EXPECT_TRUE(calibration.getCalibrated(moving_queue_input)
                  .isApprox(reference + motion, 1e-12));

  // Before startup locks, calibration followed by its inverse is a no-op.
  EXPECT_TRUE(calibration.invertCalibration(calibrated).isApprox(raw, 1e-12));
}

}  // namespace

TEST(ImuCalibration, StaticBiasIsNotSubtractedTwice) {
  basalt::CalibAccelBias<double> accel;
  basalt::CalibGyroBias<double> gyro;
  accel.getParam().head<3>().setConstant(5.6e-5);
  gyro.getParam().head<3>().setConstant(3e-4);
  const Eigen::Vector3d gravity =
      Eigen::Vector3d(0.2, -0.3, 1.0).normalized() * 9.81;
  checkResidualCompensation(accel, gravity, Eigen::Vector3d::Zero());
  checkResidualCompensation(gyro, Eigen::Vector3d::Zero(),
                            Eigen::Vector3d::Zero());
  checkResidualCompensation(accel, gravity, gravity.normalized() * 0.02);
  checkResidualCompensation(gyro, Eigen::Vector3d::Zero(),
                            Eigen::Vector3d(0.001, -0.002, 0.003));
}

TEST(ImuCalibration, PreservesScaleAndAxisMisalignment) {
  basalt::CalibAccelBias<double> accel;
  basalt::CalibGyroBias<double> gyro;
  accel.getParam() << 0.01, -0.02, 0.03,
      0.02, 0.003, -0.004, -0.01, 0.005, 0.015;
  gyro.getParam() << 0.001, -0.002, 0.003,
      0.01, 0.002, -0.003, 0.004, -0.02, 0.005, -0.006, 0.007, 0.03;
  const Eigen::Vector3d gravity =
      Eigen::Vector3d(0.2, -0.3, 1.0).normalized() * 9.81;
  checkResidualCompensation(accel, gravity, gravity.normalized() * 0.02);
  checkResidualCompensation(gyro, Eigen::Vector3d::Zero(),
                            Eigen::Vector3d(0.001, -0.002, 0.003));
}
