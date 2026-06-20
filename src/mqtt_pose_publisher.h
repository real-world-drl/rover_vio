// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Peter Bohm
#pragma once

#include <memory>
#include <string>

namespace mqtt { class async_client; }

namespace rover_vio {

// Thin wrapper over paho-mqtt-cpp for publishing pose JSON (QoS 0, the same
// fire-and-forget cadence rover_bridge uses for its pose/camera streams).
class MqttPosePublisher {
public:
  MqttPosePublisher(const std::string &broker, int port,
                    const std::string &topic, const std::string &client_id);
  ~MqttPosePublisher();

  void connect();           // blocks until connected (or throws)
  void publish(const std::string &payload);
  void disconnect();

private:
  std::string topic_;
  std::unique_ptr<mqtt::async_client> client_;
};

}  // namespace rover_vio
