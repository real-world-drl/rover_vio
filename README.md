# rover_vio

Standalone (no ROS) Visual-Inertial Odometry for the RoverLink rover. Runs
[OpenVINS](https://github.com/rpng/open_vins) on an Intel RealSense **D435i**
and publishes the estimated pose over MQTT in the same `PoseStamped` JSON
contract that [`rover_bridge`](../rover_bridge) already uses — so the bridge
just subscribes (`pose_source: vio`) and feeds it to the waypoint follower,
replacing drift-prone wheel odometry.

```
 D435i (left IR + IMU) ──callbacks──▶ measurement queue ──worker──▶ OpenVINS
                                                              │
                                                              ▼
                                       MQTT pose out  r2/slam/odom/tip/pose
                                                              │
                                              rover_bridge consumers ───▶ control
```

It is a **sibling repo** to `rover_bridge` and `RoverLink` (each its own repo,
sharing wire contracts), not a subdir — it has a heavy independent C++/CMake
toolchain and is reusable on any D435i robot.

## Why these design choices

- **D435i, not OAK-D Lite + external IMU.** The D435i co-timestamps its camera
  and IMU in firmware and ships factory cam-IMU extrinsics. VIO is brutally
  sensitive to cam-IMU time offset; doing it with a separate IMU on a separate
  clock is the hard-mode version. (The OAK-D Lite also has no IMU.)
- **Left INFRARED stream, not color.** The color sensor is rolling shutter
  (bad under motion); the IR cameras are global shutter.
- **IR emitter OFF.** The projected dot pattern is fixed to the camera, not the
  world — it would be tracked as bogus features.
- **Separate process, MQTT seam.** Process isolation (a VIO crash doesn't take
  down control) and a language-agnostic boundary. The pose contract is owned by
  `rover_bridge` (`rover_bridge/odometry.py:pose_stamped_dict`) and mirrored
  here in `src/pose_json.h` — same pattern as RoverLink↔rover_bridge.

## Dependencies

Built and run on the Pi 5, **Ubuntu 24.04 (aarch64)**.

Build everything with the **system toolchain** — librealsense, OpenCV, Eigen,
paho, OpenVINS and `rover_vio` then share one libstdc++/ABI, the binary runs
standalone (e.g. from systemd, no env to activate), and OpenVINS (a source
build regardless) links cleanly. Don't mix in conda-forge C++ libs here: Intel
ships no arm64 `.deb` and Ubuntu doesn't package librealsense, so conda is the
only *prebuilt* option — but linking conda's libstdc++ against a system-gcc
OpenVINS build invites ABI pain. Source-build librealsense instead.

From apt:

```bash
sudo apt install build-essential cmake git pkg-config libssl-dev \
                 libopencv-dev libeigen3-dev libusb-1.0-0-dev libudev-dev \
                 libpaho-mqtt-dev libpaho-mqttpp-dev
```

### Building librealsense (from source — no arm64 apt package)

`FORCE_RSUSB_BACKEND=ON` is required on the Pi (no kernel-patched backend).

```bash
git clone https://github.com/IntelRealSense/librealsense && cd librealsense
cmake -B build -DCMAKE_BUILD_TYPE=Release -DFORCE_RSUSB_BACKEND=ON \
      -DBUILD_EXAMPLES=false -DBUILD_PYTHON_BINDINGS=false
cmake --build build -j4 && sudo cmake --install build
sudo ./scripts/setup_udev_rules.sh    # USB access without root
```

### Building OpenVINS (no ROS)

```bash
# Cloned as a sibling of rover_vio (workspace/robotics/open_vins).
cd ~/workspace/robotics
git clone https://github.com/rpng/open_vins
cd open_vins
for pkg in ov_core ov_init ov_msckf; do
  cmake -S $pkg -B build/$pkg -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=$HOME/.local -DENABLE_ROS=OFF
  cmake --build build/$pkg -j4
  cmake --install build/$pkg
done
```

This installs the `ov_core` / `ov_init` / `ov_msckf` libraries to `~/.local`.

> **OpenVINS exports no CMake config** (there is no `ov_msckfConfig.cmake`), so
> `find_package(ov_msckf)` fails with *"Could not find a package configuration
> file"*. `rover_vio` therefore locates OpenVINS's libraries and headers
> **directly** — you pass it the install prefix and the source tree (its
> `*/src` dirs are the header include roots, which the install step often skips
> copying). Keep the cloned `open_vins/` source around. This is the single most
> build-specific part of the project.

## Build

Point CMake at OpenVINS via `OPENVINS_INSTALL` (libraries) and `OPENVINS_SRC`
(headers); the rest (librealsense, OpenCV, paho) is on the default search path.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
      -DOPENVINS_INSTALL=$HOME/.local \
      -DOPENVINS_SRC=$HOME/workspace/robotics/open_vins
cmake --build build -j4
```

If configuration fails, the error prints exactly which OpenVINS libs/headers it
found vs. didn't — adjust the two paths above to match your build.

## Run

```bash
# Defaults match rover_bridge: broker darkhorse, topic r2/slam/odom/tip/pose,
# left IR 640x480@30, emitter off.
./build/rover_vio --ov-config config/d435i/estimator_config.yaml

# Override broker/topic if needed:
./build/rover_vio --broker localhost --pose-topic rover/vio/pose
```

Verify it's publishing (no need for the bridge):

```bash
python scripts/pose_echo.py            # defaults to darkhorse / r2/slam/odom/tip/pose
```

`rover_vio` publishes to the pose topic `rover_bridge`'s consumers already
subscribe to, so it drops in as the pose source. Turn off the bridge's
wheel-odometry pose (`publish_pose: false`) so the two don't both publish there
— or once the bridge's `pose_source: vio` switch lands, point that at this topic.

## Calibration

This is where the real accuracy comes from — the engine choice barely matters
next to it. The factory values get VIO *running* but not *stable* (it drifts
even sitting still); a proper Kalibr cam-IMU calibration is what makes the pose
hold. **Full step-by-step workflow: [CALIBRATION.md](CALIBRATION.md).**

Quick orientation — three things, all in `config/d435i/`:

1. **Camera intrinsics** (`kalibr_imucam_chain.yaml`) — seed from `--print-calib`
   (`./build/rover_vio --print-calib`); the IR streams are rectified, distortion ≈ 0.
2. **Cam-IMU extrinsics + time offset** (`kalibr_imucam_chain.yaml`) — the
   factory extrinsic from `--print-calib` is an identity-rotation approximation;
   a Kalibr run finds the true rotation + timeshift (the bit that stops the drift).
3. **IMU noise** (`kalibr_imu_chain.yaml`) — D435i-realistic values are set;
   refine with an Allan-variance run for best results.

Record the calibration dataset on the rover with `--record-calib` (Kalibr
layout); see CALIBRATION.md for the recording motion and the Kalibr steps.

## Layout

```
CMakeLists.txt              # deps + OpenVINS integration (the build-specific bit)
src/
  main.cpp                  # queue + worker; wires RealSense -> OpenVINS -> MQTT
  realsense_driver.{h,cpp}  # D435i: left IR (GS, emitter off) + accel/gyro
  vio_estimator.{h,cpp}     # OpenVINS VioManager wrapper -> global IMU pose
  mqtt_pose_publisher.{h,cpp}
  pose_json.h               # the shared PoseStamped JSON contract
  config.h                  # CLI-populated options
config/d435i/               # OpenVINS estimator + calibration templates (TODO)
scripts/pose_echo.py        # subscribe + print, to verify output
```

## Known limitations / next steps

- **Calibration placeholders** must be replaced before the pose is trustworthy.
- **IMU sync** holds the latest accel per gyro sample; linear interpolation to
  the gyro timestamp is more correct (see `realsense_driver.cpp`).
- **Fast in-place spins** are the VIO failure mode for a small differential
  rover (rotation-dominant, low translation) — keep `rover_bridge`'s wheel
  odometry around as a fallback / future fusion input rather than deleting it.
- **OpenVINS API** here targets recent master; symbol names are flagged in
  `vio_estimator.cpp` if your version differs.
