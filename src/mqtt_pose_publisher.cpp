// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Peter Bohm

#include "mqtt_pose_publisher.h"

#include <mqtt/async_client.h>

#include <iostream>

namespace rover_vio {

MqttPosePublisher::MqttPosePublisher(const std::string &broker, int port,
                                     const std::string &topic,
                                     const std::string &client_id)
    : topic_(topic) {
  const std::string uri = "tcp://" + broker + ":" + std::to_string(port);
  client_ = std::make_unique<mqtt::async_client>(uri, client_id);
}

MqttPosePublisher::~MqttPosePublisher() {
  try {
    disconnect();
  } catch (...) {
  }
}

void MqttPosePublisher::connect() {
  auto opts = mqtt::connect_options_builder()
                  .clean_session(true)
                  .automatic_reconnect(true)
                  .finalize();
  std::cout << "[mqtt] connecting to " << client_->get_server_uri() << " ..."
            << std::endl;
  client_->connect(opts)->wait();
  std::cout << "[mqtt] connected; publishing pose -> " << topic_ << std::endl;
}

void MqttPosePublisher::publish(const std::string &payload) {
  if (!client_ || !client_->is_connected()) return;
  // QoS 0, not retained — same as rover_bridge's pose stream. Fire and forget;
  // a dropped pose is replaced by the next one ~33 ms later.
  client_->publish(mqtt::make_message(topic_, payload, /*qos=*/0, /*retained=*/false));
}

void MqttPosePublisher::disconnect() {
  if (client_ && client_->is_connected()) {
    client_->disconnect()->wait();
  }
}

}  // namespace rover_vio
