# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with
code in this repository.

## What this is

**rover_vio** — standalone (no ROS) Visual-Inertial Odometry for the RoverLink
rover. OpenVINS on a RealSense D435i, publishing pose over MQTT in the
`PoseStamped` JSON contract that [`rover_bridge`](../rover_bridge) consumes
(`pose_source: vio`). A sibling repo to `rover_bridge` and `RoverLink`, sharing
a wire contract — not a subdir.

For build/calibration/run details see `README.md` — don't duplicate it here.

## Verify

There is no host-side test suite, and this **does not build on a dev box**
without librealsense2, OpenCV, paho-mqtt-cpp, and a no-ROS OpenVINS install —
it's a Pi-5 (aarch64) target. "Verified" means it builds on the Pi and
`scripts/pose_echo.py` shows pose updating as the camera moves.

## Architecture, in one paragraph

`main.cpp` runs a single worker thread draining a measurement queue, so
`ov_msckf::VioManager` is only ever touched from one thread — the RealSense
accel/gyro/image callbacks (which fire on the SDK's own threads) just push into
the queue. `realsense_driver` configures the D435i for VIO (left IR, global
shutter, emitter off, hardware clock) and combines the separately-streamed
accel+gyro into OpenVINS IMU samples. `vio_estimator` wraps OpenVINS and
converts its global IMU state to a Hamilton-quaternion pose. `mqtt_pose_publisher`
ships that pose as `pose_json.h`'s JSON to the broker.

## Things to know before changing code

### `src/pose_json.h` is the shared wire contract
It MUST match `rover_bridge/odometry.py:pose_stamped_dict()` byte-for-shape —
same keys, same nesting (`header.stamp.{secs,nsecs}`, `pose.position`,
`pose.orientation`). `rover_bridge` is the owner; this mirrors it (the same way
`rover_bridge` mirrors RoverLink's `ugv_packets`). If the contract changes,
change it there first, then here.

### VioManager is single-threaded by us, on purpose
Don't feed OpenVINS from the RealSense callbacks directly — they run on
multiple SDK threads and `feed_measurement_*` isn't safe to call concurrently.
Everything goes through the queue + worker in `main.cpp`. Keep it that way.

### The RealSense stream choices are load-bearing, not arbitrary
Left IR (global shutter, not the rolling-shutter color), emitter OFF (dots are
camera-fixed, would be tracked as features), global-time OFF (use the device
hardware clock so cam and IMU share a base). These are in `realsense_driver.cpp`
with comments — don't "simplify" them to color or re-enable the emitter.

### OpenVINS frame conventions
OpenVINS stores `R_GtoI` (global→IMU, JPL). `vio_estimator` outputs the IMU
pose *in* global: position `p_IinG` and `R_ItoG = R_GtoI^T` converted to a
Hamilton quaternion via Eigen. The global frame is gravity-aligned (z up) with
an arbitrary origin/yaw set at init — i.e. an odom-like drifting frame, which
is exactly what `rover_bridge`'s follower wants (it uses relative pose).

### Calibration lives in config/, and the placeholders are fake
`config/d435i/*.yaml` ship with PLACEHOLDER intrinsics/extrinsics/IMU-noise so
the thing runs, but pose is not trustworthy until they're replaced with a real
Kalibr + Allan-variance calibration. Never present placeholder-config output as
validated accuracy.

### OpenVINS integration is the build-specific part
The `find_package(ov_msckf)` line in `CMakeLists.txt` and the include paths /
symbol names in `vio_estimator.cpp` (`print_and_load`, `get_state()->_imu->...`)
target recent OpenVINS master. Different versions may need tweaks — this is the
first place to look if it won't build/link.

## Memory & user context

The user runs this on a Pi 5 with conda, alongside `rover_bridge`. They have a
D435i (chosen for VIO) and an OAK-D Lite (kept as the inference camera, no IMU).
Wheel odometry exists in `rover_bridge` but drifts too much — VIO is the
replacement pose source, wired in via `rover_bridge`'s `pose_source` switch
(which is the next piece of work, on the rover_bridge side).
