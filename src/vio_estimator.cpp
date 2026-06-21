// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Peter Bohm

#include "vio_estimator.h"

// OpenVINS headers. These come from the ov_core / ov_msckf packages built
// without ROS (see README "Building OpenVINS"). Include paths are provided by
// the OpenVINS targets the CMakeLists links against.
#include "core/VioManager.h"
#include "core/VioManagerOptions.h"
#include "state/State.h"
#include "types/IMU.h"
#include "utils/opencv_yaml_parse.h"
#include "utils/sensor_data.h"

#include <cmath>
#include <iostream>
#include <vector>

namespace rover_vio {

VioEstimator::VioEstimator(const std::string &config_path, bool align_initial_yaw)
    : align_initial_yaw_(align_initial_yaw) {
  // Parse the estimator YAML (intrinsics/extrinsics/IMU noise + their kalibr
  // sub-files). VioManagerOptions::print_and_load reads everything off it.
  auto parser = std::make_shared<ov_core::YamlParser>(config_path);
  ov_msckf::VioManagerOptions params;
  params.print_and_load(parser);
  // NOTE: OpenVINS's successful() flag goes false if ANY param it knows about is
  // absent from the YAML — including the many optional ones (zupt / aruco /
  // dynamic-init refinement / IMU intrinsics / timing) that our minimal template
  // deliberately omits and that fall back to sane built-in defaults. So we warn
  // rather than abort. The calibration that actually matters (camera intrinsics,
  // resolution, distortion, T_cam_imu, IMU noise) is loaded above; watch the
  // "node ... not found" lines to confirm none of *those* are missing. For a
  // fully-specified config, base it on an OpenVINS example (see README).
  if (!parser->successful()) {
    std::cerr << "[vio] WARNING: some OpenVINS params were absent from "
              << config_path << " and used built-in defaults (see lines above)."
              << std::endl;
  }
  sys_ = std::make_shared<ov_msckf::VioManager>(params);
  std::cout << "[vio] OpenVINS VioManager constructed from " << config_path
            << std::endl;
}

VioEstimator::~VioEstimator() = default;

void VioEstimator::feed_imu(double t, const Eigen::Vector3d &wm,
                            const Eigen::Vector3d &am) {
  ov_core::ImuData m;
  m.timestamp = t;
  m.wm = wm;
  m.am = am;
  sys_->feed_measurement_imu(m);
}

void VioEstimator::feed_camera(double t, const cv::Mat &left, const cv::Mat &right) {
  ov_core::CameraData m;
  m.timestamp = t;
  // cam0 (left) always; cam1 (right) appended for stereo. OpenVINS expects the
  // sensor_ids sorted ascending and one mask per image (zeros = whole image).
  m.sensor_ids.push_back(0);
  m.images.push_back(left);
  m.masks.push_back(cv::Mat::zeros(left.rows, left.cols, CV_8UC1));
  if (!right.empty()) {
    m.sensor_ids.push_back(1);
    m.images.push_back(right);
    m.masks.push_back(cv::Mat::zeros(right.rows, right.cols, CV_8UC1));
  }
  sys_->feed_measurement_camera(m);
}

bool VioEstimator::initialized() const { return sys_ && sys_->initialized(); }

bool VioEstimator::latest_pose(Pose &out) const {
  if (!initialized()) return false;
  auto state = sys_->get_state();

  // OpenVINS stores the IMU orientation as R_GtoI (global->IMU, JPL). We want
  // the pose of the IMU expressed in the global frame, so rotate back:
  //   R_ItoG = R_GtoI^T,  position = p_IinG.
  Eigen::Matrix3d R_GtoB = state->_imu->Rot().transpose();  // optical/IMU in global
  Eigen::Vector3d p = state->_imu->pos();

  // Map the published pose into a ROVER BODY frame (REP-103: x-forward, y-left,
  // z-up) and zero the initial heading, so downstream gets a clean robot frame.
  //
  // OpenVINS reports the IMU/optical orientation (z-forward, x-right, y-down) in
  // a gravity-aligned global frame with an arbitrary init yaw. Two fixes:
  //  1. R_opt_body relabels optical axes to body: body_x=+opt_z, body_y=-opt_x,
  //     body_z=-opt_y (so a level rover reads roll=pitch=0, not roll~-95).
  //  2. R_yawfix_ (captured once at init) rotates about gravity so the initial
  //     heading is 0 and +x = initial-forward for position too.
  // Result: forward->+x, left->+y, up->+z, yaw CCW-positive starting at 0.
  // --raw-yaw (align_initial_yaw_=false) skips this and publishes OpenVINS's
  // native optical/global frame.
  if (align_initial_yaw_) {
    static const Eigen::Matrix3d R_opt_body =
        (Eigen::Matrix3d() << 0, -1, 0,
                              0,  0, -1,
                              1,  0, 0).finished();
    Eigen::Matrix3d R_body = R_GtoB * R_opt_body;  // body frame in global
    if (!have_yaw_anchor_) {
      const double yaw0 = std::atan2(R_body(1, 0), R_body(0, 0));
      const double c = std::cos(-yaw0), s = std::sin(-yaw0);
      R_yawfix_ << c, -s, 0.0,
                   s,  c, 0.0,
                   0.0, 0.0, 1.0;
      have_yaw_anchor_ = true;
    }
    R_GtoB = R_yawfix_ * R_body;   // body orientation, init heading -> 0
    p = R_yawfix_ * p;             // position in the aligned (forward=+x) frame
  }

  out.timestamp = state->_timestamp;
  out.position = p;
  out.orientation = Eigen::Quaterniond(R_GtoB).normalized();  // -> Hamilton x,y,z,w
  return true;
}

}  // namespace rover_vio
