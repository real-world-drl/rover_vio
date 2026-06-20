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
      << "  --broker HOST        MQTT broker (default localhost)\n"
      << "  --port N             MQTT port (default 1883)\n"
      << "  --pose-topic T       pose output topic (default rover/vio/pose)\n"
      << "  --frame-id F         header.frame_id (default odom)\n"
      << "  --serial S           pin a specific D435i by serial\n"
      << "  --ir-index N         1=left 2=right IR (default 1)\n"
      << "  --width N --height N --fps N   IR capture (default 640x480@30)\n"
      << "  --decimation N       publish every Nth VIO update (default 1)\n";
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

  rover_vio::MqttPosePublisher publisher(opts.broker, opts.port, opts.pose_topic,
                                         opts.client_id);
  publisher.connect();

  rover_vio::VioEstimator vio(opts.ov_config);

  // --- measurement queue + producer callbacks ----------------------------
  std::deque<Measurement> queue;
  std::mutex mtx;
  std::condition_variable cv;
  constexpr size_t kMaxQueue = 2000;  // backpressure guard (~seconds of IMU)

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
    Measurement m; m.kind = Measurement::IMU; m.t = t; m.wm = wm; m.am = am;
    push(std::move(m));
  });
  driver.set_image_callback([&](double t, const cv::Mat &image) {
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
        rover_vio::VioEstimator::Pose p;
        if (vio.latest_pose(p) && (++since_pub >= opts.publish_decimation)) {
          since_pub = 0;
          const auto &q = p.orientation;
          publisher.publish(rover_vio::make_pose_stamped_json(
              seq++, p.position.x(), p.position.y(), p.position.z(),
              q.x(), q.y(), q.z(), q.w(), opts.frame_id));
        }
      }
    }
  });

  driver.start();
  std::cout << "[main] running — Ctrl-C to stop" << std::endl;
  while (g_running) std::this_thread::sleep_for(std::chrono::milliseconds(100));

  std::cout << "[main] stopping ..." << std::endl;
  driver.stop();
  cv.notify_all();
  if (worker.joinable()) worker.join();
  publisher.disconnect();
  std::cout << "[main] published " << seq << " poses" << std::endl;
  return 0;
}
