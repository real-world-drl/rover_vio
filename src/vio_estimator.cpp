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

#include <iostream>
#include <vector>

namespace rover_vio {

VioEstimator::VioEstimator(const std::string &config_path) {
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

void VioEstimator::feed_camera(double t, const cv::Mat &image, int cam_id) {
  ov_core::CameraData m;
  m.timestamp = t;
  m.sensor_ids.push_back(cam_id);
  m.images.push_back(image);
  // Empty mask = use the whole image.
  m.masks.push_back(cv::Mat::zeros(image.rows, image.cols, CV_8UC1));
  sys_->feed_measurement_camera(m);
}

bool VioEstimator::initialized() const { return sys_ && sys_->initialized(); }

bool VioEstimator::latest_pose(Pose &out) const {
  if (!initialized()) return false;
  auto state = sys_->get_state();

  // OpenVINS stores the IMU orientation as R_GtoI (global->IMU, JPL). We want
  // the pose of the IMU expressed in the global frame, so rotate back:
  //   R_ItoG = R_GtoI^T,  position = p_IinG.
  const Eigen::Matrix3d R_ItoG = state->_imu->Rot().transpose();

  out.timestamp = state->_timestamp;
  out.position = state->_imu->pos();
  out.orientation = Eigen::Quaterniond(R_ItoG).normalized();  // -> Hamilton x,y,z,w
  return true;
}

}  // namespace rover_vio
