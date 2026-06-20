// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Peter Bohm
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <memory>
#include <opencv2/core.hpp>
#include <string>

namespace ov_msckf { class VioManager; }

namespace rover_vio {

// Wraps OpenVINS's VioManager: feed IMU + IR images, read back the latest
// global IMU pose. Kept transport-agnostic — main.cpp owns the RealSense
// source and the MQTT sink and wires them to this.
//
// API target: OpenVINS master (~2.7). The exact symbol names
// (VioManagerOptions::print_and_load, get_state()->_imu->pos()/Rot(),
// feed_measurement_*) are stable across recent versions but verify against the
// build you install — flagged inline in the .cpp.
class VioEstimator {
public:
  struct Pose {
    double timestamp = 0.0;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();  // Hamilton, I-in-G
  };

  explicit VioEstimator(const std::string &config_path);
  ~VioEstimator();

  void feed_imu(double t, const Eigen::Vector3d &wm, const Eigen::Vector3d &am);
  // Returns true once VIO has initialized (and after each camera update).
  void feed_camera(double t, const cv::Mat &image, int cam_id = 0);

  bool initialized() const;
  // Latest global IMU pose. Returns false until VIO has initialized.
  bool latest_pose(Pose &out) const;

private:
  std::shared_ptr<ov_msckf::VioManager> sys_;
};

}  // namespace rover_vio
