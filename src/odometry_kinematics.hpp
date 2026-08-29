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


#pragma once

#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <nav_msgs/msg/odometry.hpp>

#include "frame_conversions.hpp"

namespace basalt_wrapper {

inline void populateOdometryKinematics(
    nav_msgs::msg::Odometry &odometry, const std::string &world_frame_id,
    const std::string &body_frame_id, const Eigen::Vector3d &translation,
    const Eigen::Quaterniond &body_to_world,
    const Eigen::Vector3d &world_velocity,
    const Eigen::Vector3d &body_angular_velocity) {
  const Eigen::Vector3d body_velocity =
      worldVelocityToBody(body_to_world, world_velocity);

  odometry.header.frame_id = world_frame_id;
  odometry.child_frame_id = body_frame_id;
  odometry.pose.pose.position.x = translation.x();
  odometry.pose.pose.position.y = translation.y();
  odometry.pose.pose.position.z = translation.z();
  odometry.pose.pose.orientation.w = body_to_world.w();
  odometry.pose.pose.orientation.x = body_to_world.x();
  odometry.pose.pose.orientation.y = body_to_world.y();
  odometry.pose.pose.orientation.z = body_to_world.z();
  odometry.twist.twist.linear.x = body_velocity.x();
  odometry.twist.twist.linear.y = body_velocity.y();
  odometry.twist.twist.linear.z = body_velocity.z();
  odometry.twist.twist.angular.x = body_angular_velocity.x();
  odometry.twist.twist.angular.y = body_angular_velocity.y();
  odometry.twist.twist.angular.z = body_angular_velocity.z();
}

}  // namespace basalt_wrapper
