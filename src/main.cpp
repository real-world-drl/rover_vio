// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Peter Bohm
//
// rover_vio — standalone (no ROS) Visual-Inertial Odometry for the RoverLink
// rover. Runs OpenVINS on a RealSense D435i and publishes the resulting pose
// over MQTT in rover_bridge's PoseStamped JSON contract. rover_bridge
// subscribes (pose_source: vio) and feeds it to the waypoint follower.
//
// Pipeline:
//   D435i (IR + IMU) --callbacks--> measurement queue --worker--> OpenVINS
//                                                          |--> MQTT pose out
//
// A single worker thread drains the queue and feeds OpenVINS, so VioManager is
// only ever touched from one thread (it is not safe to feed concurrently from
// the RealSense accel/gyro/image callback threads).

#include <atomic>
#include <condition_variable>
#include <csignal>
#include <cstring>
#include <deque>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

#include "calib_print.h"
#include "config.h"
#include "mqtt_pose_publisher.h"
#include "pose_json.h"
#include "realsense_driver.h"
#include "vio_estimator.h"

namespace {

std::atomic<bool> g_running{true};
void on_signal(int) { g_running = false; }

// One queued measurement: either an IMU sample or an IR image.
struct Measurement {
  enum Kind { IMU, IMAGE } kind;
  double t = 0.0;
  Eigen::Vector3d wm, am;  // IMU
  cv::Mat image;           // IMAGE
};

void print_usage(const char *prog) {
  std::cout
      << "Usage: " << prog << " [options]\n"
      << "  --ov-config PATH     OpenVINS estimator config (default config/d435i/estimator_config.yaml)\n"
      << "  --broker HOST        MQTT broker (default darkhorse)\n"
      << "  --port N             MQTT port (default 1883)\n"
      << "  --pose-topic T       pose output topic (default r2/slam/odom/tip/pose)\n"
      << "  --frame-id F         header.frame_id (default odom)\n"
      << "  --serial S           pin a specific D435i by serial\n"
      << "  --ir-index N         1=left 2=right IR (default 1)\n"
      << "  --width N --height N --fps N   IR capture (default 640x480@30)\n"
      << "  --decimation N       publish every Nth VIO update (default 1)\n"
      << "  --print-calib        print factory intrinsics/extrinsics for the config, then exit\n"
      << "  --save-frame PATH    save one IR frame (+ brightness) and exit (image-quality check)\n"
      << "  --emitter            keep the IR projector ON (A/B test for feature-poor scenes)\n"
      << "  --record-calib DIR   record an IR+IMU dataset (Kalibr layout) for cam-IMU calibration\n"
      << "  --record-seconds N   recording duration (default 60)\n";
}

rover_vio::Options parse_args(int argc, char **argv) {
  rover_vio::Options o;
  auto need = [&](int &i) -> const char * {
    if (i + 1 >= argc) { print_usage(argv[0]); std::exit(2); }
    return argv[++i];
  };
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--ov-config") o.ov_config = need(i);
    else if (a == "--broker") o.broker = need(i);
    else if (a == "--port") o.port = std::stoi(need(i));
    else if (a == "--pose-topic") o.pose_topic = need(i);
    else if (a == "--frame-id") o.frame_id = need(i);
    else if (a == "--serial") o.serial = need(i);
    else if (a == "--ir-index") o.ir_index = std::stoi(need(i));
    else if (a == "--width") o.width = std::stoi(need(i));
    else if (a == "--height") o.height = std::stoi(need(i));
    else if (a == "--fps") o.fps = std::stoi(need(i));
    else if (a == "--decimation") o.publish_decimation = std::stoi(need(i));
    else if (a == "--print-calib") o.print_calib = true;
    else if (a == "--save-frame") o.save_frame_path = need(i);
    else if (a == "--emitter") o.emitter = true;
    else if (a == "--record-calib") o.record_calib_dir = need(i);
    else if (a == "--record-seconds") o.record_seconds = std::stod(need(i));
    else if (a == "-h" || a == "--help") { print_usage(argv[0]); std::exit(0); }
    else { std::cerr << "unknown arg: " << a << "\n"; print_usage(argv[0]); std::exit(2); }
  }
  return o;
}

}  // namespace

int main(int argc, char **argv) {
  const rover_vio::Options opts = parse_args(argc, argv);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  if (opts.print_calib) {
    rover_vio::print_calibration(opts);  // dump factory calibration and exit
    return 0;
  }
  if (!opts.save_frame_path.empty()) {
    rover_vio::save_ir_frame(opts, opts.save_frame_path);  // dump one IR frame and exit
    return 0;
  }
  if (!opts.record_calib_dir.empty()) {
    rover_vio::record_calib(opts, opts.record_calib_dir, opts.record_seconds);
    return 0;
  }

  rover_vio::MqttPosePublisher publisher(opts.broker, opts.port, opts.pose_topic,
                                         opts.client_id);
  publisher.connect();

  rover_vio::VioEstimator vio(opts.ov_config);

  // --- measurement queue + producer callbacks ----------------------------
  std::deque<Measurement> queue;
  std::mutex mtx;
  std::condition_variable cv;
  constexpr size_t kMaxQueue = 2000;  // backpressure guard (~seconds of IMU)

  // Diagnostic counters (callbacks run on RealSense threads -> atomic).
  std::atomic<size_t> rx_imu{0}, rx_img{0}, published{0};
  std::atomic<bool> vio_init{false};

  rover_vio::RealSenseDriver driver(opts);
  auto push = [&](Measurement m) {
    {
      std::lock_guard<std::mutex> lk(mtx);
      if (queue.size() >= kMaxQueue) queue.pop_front();  // drop oldest, stay live
      queue.push_back(std::move(m));
    }
    cv.notify_one();
  };
  driver.set_imu_callback([&](double t, const Eigen::Vector3d &wm, const Eigen::Vector3d &am) {
    ++rx_imu;
    Measurement m; m.kind = Measurement::IMU; m.t = t; m.wm = wm; m.am = am;
    push(std::move(m));
  });
  driver.set_image_callback([&](double t, const cv::Mat &image) {
    ++rx_img;
    Measurement m; m.kind = Measurement::IMAGE; m.t = t; m.image = image;
    push(std::move(m));
  });

  // --- consumer: the only thread that touches OpenVINS --------------------
  uint64_t seq = 0;
  int since_pub = 0;
  std::thread worker([&] {
    while (g_running) {
      Measurement m;
      {
        std::unique_lock<std::mutex> lk(mtx);
        cv.wait(lk, [&] { return !queue.empty() || !g_running; });
        if (!g_running && queue.empty()) break;
        m = std::move(queue.front());
        queue.pop_front();
      }
      if (m.kind == Measurement::IMU) {
        vio.feed_imu(m.t, m.wm, m.am);
      } else {
        vio.feed_camera(m.t, m.image);
        const bool init = vio.initialized();
        if (init && !vio_init.exchange(true))
          std::cout << "[vio] INITIALIZED — publishing pose" << std::endl;
        rover_vio::VioEstimator::Pose p;
        if (vio.latest_pose(p) && (++since_pub >= opts.publish_decimation)) {
          since_pub = 0;
          const auto &q = p.orientation;
          publisher.publish(rover_vio::make_pose_stamped_json(
              seq++, p.position.x(), p.position.y(), p.position.z(),
              q.x(), q.y(), q.z(), q.w(), opts.frame_id));
          ++published;
        }
      }
    }
  });

  driver.start();
  std::cout << "[main] running — Ctrl-C to stop" << std::endl;

  // Periodic health line so it's obvious where the pipeline is stuck:
  //   img/imu  = frames/IMU samples received from the D435i (0 => camera/IMU
  //              not streaming into our process)
  //   queue    = backlog (grows => worker can't keep up)
  //   vio_init = has OpenVINS initialized yet (needs motion + visible features;
  //              stays no on a blank/dark scene even with movement)
  //   pub      = poses published
  int ticks = 0;
  while (g_running) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    if (++ticks % 20 == 0) {  // ~every 2 s
      size_t qsz;
      { std::lock_guard<std::mutex> lk(mtx); qsz = queue.size(); }
      std::cout << "[stat] img=" << rx_img << " imu=" << rx_imu
                << " queue=" << qsz << " vio_init=" << (vio_init ? "yes" : "no")
                << " pub=" << published << std::endl;
    }
  }

  std::cout << "[main] stopping ..." << std::endl;
  driver.stop();
  cv.notify_all();
  if (worker.joinable()) worker.join();
  publisher.disconnect();
  std::cout << "[main] published " << seq << " poses" << std::endl;
  return 0;
}
