// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Peter Bohm

#include "calib_print.h"

#include <librealsense2/rs.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <thread>

#include "config.h"

namespace rover_vio {

void print_calibration(const Options &o) {
  rs2::config cfg;
  if (!o.serial.empty()) cfg.enable_device(o.serial);
  cfg.enable_stream(RS2_STREAM_INFRARED, o.ir_index, o.width, o.height,
                    RS2_FORMAT_Y8, o.fps);
  cfg.enable_stream(RS2_STREAM_ACCEL, RS2_FORMAT_MOTION_XYZ32F);
  cfg.enable_stream(RS2_STREAM_GYRO, RS2_FORMAT_MOTION_XYZ32F);

  rs2::pipeline pipe;
  rs2::pipeline_profile profile = pipe.start(cfg);
  auto ir = profile.get_stream(RS2_STREAM_INFRARED, o.ir_index)
                .as<rs2::video_stream_profile>();
  auto accel = profile.get_stream(RS2_STREAM_ACCEL);

  rs2_intrinsics intr = ir.get_intrinsics();
  // p_ir = R * p_accel + t  — i.e. the IMU(accel)-frame -> camera-frame
  // transform, which IS kalibr's T_cam_imu.
  rs2_extrinsics e = accel.get_extrinsics_to(ir);
  pipe.stop();

  // rs2_extrinsics.rotation is COLUMN-major: R(row,col) = rotation[col*3 + row].
  auto R = [&](int row, int col) { return e.rotation[col * 3 + row]; };

  std::printf(
      "# === paste into config/d435i/kalibr_imucam_chain.yaml (cam0) ===\n");
  std::printf("# Factory D435i calibration: IMU(accel) frame -> IR%d camera.\n",
              o.ir_index);
  std::printf("cam0:\n");
  std::printf("  T_cam_imu:\n");
  for (int r = 0; r < 3; ++r)
    std::printf("    - [%+.8f, %+.8f, %+.8f, %+.8f]\n", R(r, 0), R(r, 1), R(r, 2),
                e.translation[r]);
  std::printf("    - [0.0, 0.0, 0.0, 1.0]\n");
  std::printf("  camera_model: pinhole\n");
  std::printf("  intrinsics: [%.6f, %.6f, %.6f, %.6f]\n", intr.fx, intr.fy,
              intr.ppx, intr.ppy);
  std::printf("  distortion_model: radtan\n");
  std::printf("  distortion_coeffs: [%.6f, %.6f, %.6f, %.6f]\n", intr.coeffs[0],
              intr.coeffs[1], intr.coeffs[2], intr.coeffs[3]);
  std::printf("  resolution: [%d, %d]\n", intr.width, intr.height);
  std::printf("  timeshift_cam_imu: 0.0\n");
  std::printf("# SDK distortion model id: %d (0=none, 2=brown-conrady, 4=KB). "
              "IR is normally rectified -> coeffs ~0.\n",
              static_cast<int>(intr.model));
}

void save_ir_frame(const Options &o, const std::string &path) {
  rs2::config cfg;
  if (!o.serial.empty()) cfg.enable_device(o.serial);
  cfg.enable_stream(RS2_STREAM_INFRARED, o.ir_index, o.width, o.height,
                    RS2_FORMAT_Y8, o.fps);

  rs2::pipeline pipe;
  rs2::pipeline_profile profile = pipe.start(cfg);
  for (auto &s : profile.get_device().query_sensors())
    if (s.supports(RS2_OPTION_EMITTER_ENABLED))
      s.set_option(RS2_OPTION_EMITTER_ENABLED, o.emitter ? 1.f : 0.f);

  // Discard ~30 frames so auto-exposure settles before we sample.
  rs2::video_frame ir = rs2::frame{};
  for (int i = 0; i < 30; ++i)
    ir = pipe.wait_for_frames().get_infrared_frame(o.ir_index);

  cv::Mat img(cv::Size(ir.get_width(), ir.get_height()), CV_8UC1,
              const_cast<void *>(ir.get_data()), cv::Mat::AUTO_STEP);
  cv::imwrite(path, img);
  const double mean = cv::mean(img)[0];
  pipe.stop();

  std::printf("saved IR%d frame to %s  (mean brightness %.1f/255, emitter %s)\n",
              o.ir_index, path.c_str(), mean, o.emitter ? "ON" : "off");
  std::printf("# < ~25 = too dark to track; a usable VIO frame is bright with "
              "visible texture/edges.\n");
}

void record_calib(const Options &o, const std::string &dir, double seconds) {
  namespace fs = std::filesystem;
  // Record BOTH IR streams for a stereo cam-IMU calibration: left IR -> cam0,
  // right IR -> cam1 (Kalibr's multi-cam folder layout). A mono calibration can
  // still use cam0/ alone. The D435i streams both IR hardware-synced in one
  // frameset, so the two folders share timestamps.
  const int left_index = o.ir_index;                 // primary (default 1 = left)
  const int right_index = (o.ir_index == 1) ? 2 : 1; // the other IR
  const std::string cam0dir = (fs::path(dir) / "cam0").string();
  const std::string cam1dir = (fs::path(dir) / "cam1").string();
  fs::create_directories(cam0dir);
  fs::create_directories(cam1dir);
  std::ofstream imu_csv((fs::path(dir) / "imu0.csv").string());
  imu_csv.precision(10);
  imu_csv << "#timestamp [ns],wx [rad/s],wy,wz,ax [m/s^2],ay,az\n";

  rs2::config cfg;
  if (!o.serial.empty()) cfg.enable_device(o.serial);
  cfg.enable_stream(RS2_STREAM_INFRARED, left_index, o.width, o.height,
                    RS2_FORMAT_Y8, o.fps);
  cfg.enable_stream(RS2_STREAM_INFRARED, right_index, o.width, o.height,
                    RS2_FORMAT_Y8, o.fps);
  // Match the live driver's IMU rates (--gyro-fps/--accel-fps) so the recording
  // and the runtime feed are configured identically.
  if (o.accel_fps > 0)
    cfg.enable_stream(RS2_STREAM_ACCEL, RS2_FORMAT_MOTION_XYZ32F, o.accel_fps);
  else
    cfg.enable_stream(RS2_STREAM_ACCEL, RS2_FORMAT_MOTION_XYZ32F);
  if (o.gyro_fps > 0)
    cfg.enable_stream(RS2_STREAM_GYRO, RS2_FORMAT_MOTION_XYZ32F, o.gyro_fps);
  else
    cfg.enable_stream(RS2_STREAM_GYRO, RS2_FORMAT_MOTION_XYZ32F);

  // Shared state between the RealSense callback thread(s) and the main loop.
  std::mutex mtx;
  bool have_accel = false;
  double ax = 0, ay = 0, az = 0;
  size_t n_img0 = 0, n_img1 = 0, n_imu = 0;

  auto handle = [&](const rs2::frame &f) {
    if (auto mf = f.as<rs2::motion_frame>()) {
      const auto st = mf.get_profile().stream_type();
      const rs2_vector v = mf.get_motion_data();
      std::lock_guard<std::mutex> lk(mtx);
      if (st == RS2_STREAM_ACCEL) {
        ax = v.x; ay = v.y; az = v.z; have_accel = true;
      } else if (st == RS2_STREAM_GYRO && have_accel) {
        // Pair each gyro sample with the latest accel (Kalibr wants one row per
        // sample: ns, gyro xyz, accel xyz). Apply the same gyro_scale as the
        // live driver so the recording matches what VIO will actually consume
        // (the live D435i feed reads ~2x; see config.h gyro_scale).
        const double g = o.gyro_scale;
        const uint64_t ns = static_cast<uint64_t>(mf.get_timestamp() * 1e6);
        imu_csv << ns << ',' << v.x * g << ',' << v.y * g << ',' << v.z * g << ','
                << ax << ',' << ay << ',' << az << '\n';
        ++n_imu;
      }
      return;
    }
    if (auto vf = f.as<rs2::video_frame>()) {
      if (vf.get_profile().stream_type() != RS2_STREAM_INFRARED) return;
      const int idx = vf.get_profile().stream_index();
      const std::string *camdir = nullptr;
      size_t *counter = nullptr;
      if (idx == left_index) { camdir = &cam0dir; counter = &n_img0; }
      else if (idx == right_index) { camdir = &cam1dir; counter = &n_img1; }
      else return;
      const uint64_t ns = static_cast<uint64_t>(vf.get_timestamp() * 1e6);
      cv::Mat img(cv::Size(vf.get_width(), vf.get_height()), CV_8UC1,
                  const_cast<void *>(vf.get_data()), cv::Mat::AUTO_STEP);
      cv::imwrite(*camdir + "/" + std::to_string(ns) + ".png", img);
      std::lock_guard<std::mutex> lk(mtx);
      ++(*counter);
    }
  };

  rs2::pipeline pipe;
  auto profile = pipe.start(cfg, [&](const rs2::frame &f) {
    if (auto fset = f.as<rs2::frameset>()) {
      for (const rs2::frame &sub : fset) handle(sub);
    } else {
      handle(f);
    }
  });
  for (auto &s : profile.get_device().query_sensors()) {
    if (s.supports(RS2_OPTION_EMITTER_ENABLED))
      s.set_option(RS2_OPTION_EMITTER_ENABLED, o.emitter ? 1.f : 0.f);
    if (s.supports(RS2_OPTION_GLOBAL_TIME_ENABLED))
      s.set_option(RS2_OPTION_GLOBAL_TIME_ENABLED, 1.f);  // common clock for cam+imu
  }

  std::printf("[record] %.0fs into %s — move the camera SLOWLY in front of the "
              "AprilGrid, exciting all 3 rotations + 3 translations, keeping the "
              "whole target in view ...\n",
              seconds, dir.c_str());
  const int total = static_cast<int>(seconds);
  for (int i = 0; i < total; ++i) {
    std::this_thread::sleep_for(std::chrono::seconds(1));
    size_t n0, n1, nm;
    { std::lock_guard<std::mutex> lk(mtx); n0 = n_img0; n1 = n_img1; nm = n_imu; }
    std::printf("  %d/%ds  cam0=%zu cam1=%zu imu=%zu\r", i + 1, total, n0, n1, nm);
    std::fflush(stdout);
  }
  pipe.stop();
  imu_csv.close();
  std::printf("\n[record] done: cam0=%zu cam1=%zu images, %zu imu rows -> %s\n",
              n_img0, n_img1, n_imu, dir.c_str());
}

}  // namespace rover_vio
