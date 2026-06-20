// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Peter Bohm
#pragma once

// Pose wire contract — MUST match rover_bridge's
// rover_bridge/odometry.py:pose_stamped_dict(). This is the host-side seam:
// rover_vio publishes pose here, rover_bridge subscribes and feeds it to the
// waypoint follower (same relationship rover_bridge has with RoverLink — two
// repos, one shared contract).
//
// Shape (geometry_msgs/PoseStamped serialized to JSON):
//   {"header":{"seq":N,"stamp":{"secs":S,"nsecs":NS},"frame_id":"odom"},
//    "pose":{"position":{"x":..,"y":..,"z":..},
//            "orientation":{"x":..,"y":..,"z":..,"w":..}}}
//
// Unlike the wheel-odometry publisher, VIO produces a real z and a full 3D
// orientation; rover_bridge only reads position.x/y + yaw, but the rest is
// valid for other consumers.

#include <chrono>
#include <cstdint>
#include <sstream>
#include <string>

namespace rover_vio {

inline std::string make_pose_stamped_json(uint64_t seq,
                                          double px, double py, double pz,
                                          double qx, double qy, double qz, double qw,
                                          const std::string &frame_id) {
  // Stamp with host wall-clock at publish time, matching rover_bridge (its
  // consumers treat the stamp as a wall-clock arrival time, not the sensor
  // clock). Swap to the VIO measurement timestamp if you need latency stats.
  const auto now = std::chrono::system_clock::now().time_since_epoch();
  const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
  const long long secs = ns / 1000000000LL;
  const long long nsecs = ns % 1000000000LL;

  std::ostringstream os;
  os.setf(std::ios::fixed);
  os.precision(9);
  os << "{\"header\":{\"seq\":" << seq
     << ",\"stamp\":{\"secs\":" << secs << ",\"nsecs\":" << nsecs << "}"
     << ",\"frame_id\":\"" << frame_id << "\"},"
     << "\"pose\":{\"position\":{\"x\":" << px << ",\"y\":" << py << ",\"z\":" << pz << "},"
     << "\"orientation\":{\"x\":" << qx << ",\"y\":" << qy
     << ",\"z\":" << qz << ",\"w\":" << qw << "}}}";
  return os.str();
}

}  // namespace rover_vio
