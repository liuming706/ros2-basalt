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

#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <optional>

#include <basalt/imu/preintegration.h>

namespace basalt_wrapper {

// Calls to the predictor and its publication callback must be serialized.
class ImuPosePredictor {
 public:
  using State = basalt::PoseVelBiasState<double>;
  using Imu = basalt::ImuData<double>;

  ImuPosePredictor(std::size_t history_limit, const Eigen::Vector3d &gravity)
      : history_limit_(history_limit), gravity_(gravity) {}

  template <class Publish>
  void addImu(const Imu &imu, const Publish &publish) {
    if (imu.t_ns <= last_correction_t_ns_ ||
        (!history_.empty() && imu.t_ns <= history_.back().t_ns) ||
        !imu.accel.allFinite() || !imu.gyro.allFinite()) {
      return;
    }
    history_.push_back(imu);
    if (history_.size() > history_limit_) {
      discarded_through_t_ns_ = history_.front().t_ns;
      history_.pop_front();
    }
    propagate(imu, publish);
  }

  template <class Publish>
  bool correct(const State &anchor, const Publish &publish) {
    if (anchor.t_ns <= last_correction_t_ns_) {
      return true;
    }
    last_correction_t_ns_ = anchor.t_ns;
    if (anchor.t_ns < discarded_through_t_ns_) {
      // A single step across missing samples cannot reconstruct this segment.
      reset();
      return false;
    }
    while (!history_.empty() && history_.front().t_ns <= anchor.t_ns) {
      history_.pop_front();
    }
    state_ = anchor;
    for (const auto &imu : history_) {
      propagate(imu, publish);
    }
    return true;
  }

  void reset() { state_.reset(); }

 private:
  template <class Publish>
  void propagate(Imu imu, const Publish &publish) {
    if (!state_) {
      return;
    }
    imu.gyro -= state_->bias_gyro;
    imu.accel -= state_->bias_accel;
    const double dt = static_cast<double>(imu.t_ns - state_->t_ns) * 1e-9;
    basalt::PoseVelState<double> next;
    basalt::IntegratedImuMeasurement<double>::propagateState(*state_, imu, next);
    next.T_w_i.translation() += 0.5 * dt * dt * gravity_;
    next.vel_w_i += dt * gravity_;
    static_cast<basalt::PoseVelState<double> &>(*state_) = next;

    // Delayed camera corrections change the prediction, not past messages.
    if (state_->t_ns > last_published_t_ns_) {
      last_published_t_ns_ = state_->t_ns;
      publish(*state_);
    }
  }

  const std::size_t history_limit_;
  const Eigen::Vector3d gravity_;
  std::deque<Imu> history_;
  std::optional<State> state_;
  int64_t discarded_through_t_ns_{std::numeric_limits<int64_t>::min()};
  int64_t last_correction_t_ns_{std::numeric_limits<int64_t>::min()};
  int64_t last_published_t_ns_{std::numeric_limits<int64_t>::min()};
};

}  // namespace basalt_wrapper
