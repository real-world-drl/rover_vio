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

  // align_initial_yaw: rotate the published trajectory about gravity so the
  // heading reads 0 at init (OpenVINS leaves an arbitrary init yaw). Default on.
  explicit VioEstimator(const std::string &config_path,
                        bool align_initial_yaw = true);
  ~VioEstimator();

  void feed_imu(double t, const Eigen::Vector3d &wm, const Eigen::Vector3d &am);
  // Feed a camera measurement. left is cam0; if right is non-empty it's fed as
  // cam1 in the same synchronized CameraData (stereo). Mono = empty right.
  void feed_camera(double t, const cv::Mat &left, const cv::Mat &right = cv::Mat());

  bool initialized() const;
  // Latest global IMU pose. Returns false until VIO has initialized.
  bool latest_pose(Pose &out) const;

private:
  std::shared_ptr<ov_msckf::VioManager> sys_;

  // Initial-yaw alignment: captured once on the first pose after init.
  bool align_initial_yaw_ = true;
  mutable bool have_yaw_anchor_ = false;
  mutable Eigen::Matrix3d R_yawfix_ = Eigen::Matrix3d::Identity();
};

}  // namespace rover_vio
