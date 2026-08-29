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


#include "frame_conversions.hpp"
#include "odometry_kinematics.hpp"

#include <array>
#include <cmath>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <gtest/gtest.h>

TEST(FrameConversions, PublishesLinearTwistInOdometryChildFrame) {
  const Eigen::Quaterniond body_to_world(
      Eigen::AngleAxisd(0.5 * std::acos(-1.0), Eigen::Vector3d::UnitZ()));
  const Eigen::Vector3d world_velocity(0.0, 5.0, -1.0);

  const Eigen::Vector3d body_velocity =
      basalt_wrapper::worldVelocityToBody(body_to_world, world_velocity);

  EXPECT_NEAR(body_velocity.x(), 5.0, 1e-12);
  EXPECT_NEAR(body_velocity.y(), 0.0, 1e-12);
  EXPECT_NEAR(body_velocity.z(), -1.0, 1e-12);
  EXPECT_TRUE(
      (body_to_world * body_velocity).isApprox(world_velocity, 1e-12));
}

TEST(FrameConversions, HandlesCardinalYawAngles) {
  struct CardinalCase {
    double yaw_rad;
    Eigen::Vector3d world_velocity;
  };
  const double pi = std::acos(-1.0);
  const std::array<CardinalCase, 4> cases{{
      {0.0, Eigen::Vector3d(5.0, 0.0, -1.0)},
      {0.5 * pi, Eigen::Vector3d(0.0, 5.0, -1.0)},
      {-0.5 * pi, Eigen::Vector3d(0.0, -5.0, -1.0)},
      {pi, Eigen::Vector3d(-5.0, 0.0, -1.0)},
  }};
  const Eigen::Vector3d expected_body_velocity(5.0, 0.0, -1.0);

  for (const CardinalCase &test_case : cases) {
    SCOPED_TRACE(test_case.yaw_rad);
    const Eigen::Quaterniond body_to_world(Eigen::AngleAxisd(
        test_case.yaw_rad, Eigen::Vector3d::UnitZ()));
    const Eigen::Vector3d body_velocity =
        basalt_wrapper::worldVelocityToBody(body_to_world,
                                            test_case.world_velocity);
    EXPECT_TRUE(body_velocity.isApprox(expected_body_velocity, 1e-12));
    EXPECT_TRUE((body_to_world * body_velocity)
                    .isApprox(test_case.world_velocity, 1e-12));
  }
}

TEST(FrameConversions, PreservesVelocityNormForArbitraryAttitude) {
  const Eigen::Quaterniond body_to_world =
      Eigen::AngleAxisd(0.31, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(-0.22, Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(0.17, Eigen::Vector3d::UnitX());
  const Eigen::Vector3d world_velocity(4.0, -2.5, 0.8);

  const Eigen::Vector3d body_velocity =
      basalt_wrapper::worldVelocityToBody(body_to_world, world_velocity);

  EXPECT_NEAR(body_velocity.norm(), world_velocity.norm(), 1e-12);
  EXPECT_TRUE(
      (body_to_world * body_velocity).isApprox(world_velocity, 1e-12));
}

TEST(OdometryKinematics, AssignsFramesPoseAndBodyTwist) {
  nav_msgs::msg::Odometry odometry;
  const Eigen::Quaterniond body_to_world(
      Eigen::AngleAxisd(0.5 * std::acos(-1.0),
                        Eigen::Vector3d::UnitZ()));
  const Eigen::Vector3d translation(1.0, -2.0, 3.5);
  const Eigen::Vector3d world_velocity(0.0, 5.0, -1.0);
  const Eigen::Vector3d body_angular_velocity(0.1, -0.2, 0.3);

  basalt_wrapper::populateOdometryKinematics(
      odometry, "basalt_world", "basalt_body", translation, body_to_world,
      world_velocity, body_angular_velocity);

  EXPECT_EQ(odometry.header.frame_id, "basalt_world");
  EXPECT_EQ(odometry.child_frame_id, "basalt_body");
  EXPECT_NEAR(odometry.pose.pose.position.x, translation.x(), 1e-12);
  EXPECT_NEAR(odometry.pose.pose.position.y, translation.y(), 1e-12);
  EXPECT_NEAR(odometry.pose.pose.position.z, translation.z(), 1e-12);
  EXPECT_NEAR(odometry.pose.pose.orientation.w, body_to_world.w(), 1e-12);
  EXPECT_NEAR(odometry.pose.pose.orientation.x, body_to_world.x(), 1e-12);
  EXPECT_NEAR(odometry.pose.pose.orientation.y, body_to_world.y(), 1e-12);
  EXPECT_NEAR(odometry.pose.pose.orientation.z, body_to_world.z(), 1e-12);
  EXPECT_NEAR(odometry.twist.twist.linear.x, 5.0, 1e-12);
  EXPECT_NEAR(odometry.twist.twist.linear.y, 0.0, 1e-12);
  EXPECT_NEAR(odometry.twist.twist.linear.z, -1.0, 1e-12);
  EXPECT_NEAR(odometry.twist.twist.angular.x,
              body_angular_velocity.x(), 1e-12);
  EXPECT_NEAR(odometry.twist.twist.angular.y,
              body_angular_velocity.y(), 1e-12);
  EXPECT_NEAR(odometry.twist.twist.angular.z,
              body_angular_velocity.z(), 1e-12);
}
