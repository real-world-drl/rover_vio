# rover_vio

Standalone (no ROS) Visual-Inertial Odometry for the RoverLink rover. Runs
[OpenVINS](https://github.com/rpng/open_vins) on an Intel RealSense **D435i**
and publishes the estimated pose over MQTT in the same `PoseStamped` JSON
contract that [`rover_bridge`](../rover_bridge) already uses — so the bridge
just subscribes (`pose_source: vio`) and feeds it to the waypoint follower,
replacing drift-prone wheel odometry.

```
 D435i (stereo IR + IMU) ──callbacks──▶ measurement queue ──worker──▶ OpenVINS
                                                               │
                                                               ▼
                                        MQTT pose out  gemnav/odometry_vio
                                                               │
                                               rover_bridge consumers ───▶ control
```

VIO runs **stereo by default** (both IR cameras): the fixed baseline gives
per-frame metric depth, which keeps pure in-place rotation — a small
differential rover's worst case — from diverging the way a single camera does
without parallax. `--mono` falls back to a single IR stream.

It is a **sibling repo** to `rover_bridge` and `RoverLink` (each its own repo,
sharing wire contracts), not a subdir — it has a heavy independent C++/CMake
toolchain and is reusable on any D435i robot.

## Why these design choices

- **D435i, not OAK-D Lite + external IMU.** The D435i co-timestamps its camera
  and IMU in firmware and ships factory cam-IMU extrinsics. VIO is brutally
  sensitive to cam-IMU time offset; doing it with a separate IMU on a separate
  clock is the hard-mode version. (The OAK-D Lite also has no IMU.)
- **INFRARED streams, not color.** The color sensor is rolling shutter (bad
  under motion); the IR cameras are global shutter. Both IR cameras feed
  OpenVINS as a stereo pair by default — the baseline gives metric depth so
  in-place rotation stays bounded (`--mono` uses just the left IR).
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
# Defaults match rover_bridge: broker darkhorse, topic gemnav/odometry_vio,
# stereo IR 640x480@30, emitter off, body-frame pose output.
./build/rover_vio --ov-config config/d435i/estimator_config.yaml

# Override broker/topic if needed:
./build/rover_vio --broker localhost --pose-topic gemnav/odometry_vio

# Single-camera fallback. --mono only changes the driver, so for it to fully
# take effect also set use_stereo:false / max_cameras:1 in the estimator YAML:
./build/rover_vio --mono
```

`--help` lists every flag. The ones worth knowing:

- `--mono` — single left-IR VIO instead of the default stereo.
- `--raw-yaw` — publish OpenVINS's native optical/global frame (z-forward,
  y-down, arbitrary init yaw). By default the pose is remapped to a **rover body
  frame** (REP-103: x-forward, y-left, z-up) with the initial heading zeroed, so
  `rover_bridge` gets an odom-like frame aligned to where the rover started.
- `--decimation N` — publish only every Nth VIO update (VIO runs at camera rate).
- `--accel-clamp M` / `--gyro-clamp M` — opt-in impact-spike limiter (default
  off). A collision injects an IMU spike that VIO double-integrates into a
  position run-away; clamping `|accel|`/`|gyro|` caps it (only while tracking, so
  it doesn't eat the static-init jerk). For **driving** tests, not hand-shaking —
  a hand-held jerk also exceeds the bound and breaks tracking. Suggested when on:
  `--accel-clamp 30 --gyro-clamp 8`.
- `--gyro-scale`, `--gyro-fps`, `--accel-fps`, `--imu-dump` — IMU diagnostics
  (see *Known limitations* on the live-vs-recording gyro-scale discrepancy).

Verify it's publishing (no need for the bridge):

```bash
python scripts/pose_echo.py            # defaults to darkhorse / gemnav/odometry_vio
```

`rover_vio` owns `gemnav/odometry_vio`; nothing else publishes there.
`rover_bridge` consumes it in one of two roles, set by its `pose_source`:

- **`vio`** — the VIO pose drives the waypoint follower, and the bridge
  republishes it as the active pose on `gemnav/odometry`.
- **`wheel`** (the bridge's default) — the rover navigates on wheel odometry and
  this pose is recorded as the **ground-truth reference** on
  `gemnav/odometry_gt`, so encoder drift can be measured against it. It never
  touches control in this mode.

Either way the bridge's own pose output stays on its own topic, so there is no
second publisher on `gemnav/odometry_vio` — the bridge refuses to start if those
topics are configured to overlap.

## Calibration

This is where the real accuracy comes from — the engine choice barely matters
next to it. The factory values get VIO *running* but not *stable* (it drifts
even sitting still); a proper Kalibr cam-IMU calibration is what makes the pose
hold. **Full step-by-step workflow: [CALIBRATION.md](CALIBRATION.md).**

Quick orientation — three things, all in `config/d435i/`:

1. **Stereo camera intrinsics** (`kalibr_imucam_chain.yaml`, cam0 + cam1) — use
   the **factory IR intrinsics** (`--print-calib`), zero distortion, both cams
   identical, factory 50.1 mm baseline. The IR is factory-rectified, so letting
   Kalibr fit distortion overfits noise and drifts the focal length — don't.
2. **Cam-IMU extrinsics + time offset** (`kalibr_imucam_chain.yaml`) — this is
   the *only* thing Kalibr solves here; the factory extrinsic from `--print-calib`
   is an identity-rotation approximation, and the Kalibr run finds the true
   rotation + timeshift (the bit that stops the drift). The estimator also
   refines extrinsics + timeoffset online, but **not** intrinsics.
3. **IMU noise** (`kalibr_imu_chain.yaml`) — D435i-realistic values are set;
   refine with an Allan-variance run for best results.

Record the calibration dataset on the rover with `--record-calib` (Kalibr
layout); see CALIBRATION.md for the recording motion and the Kalibr steps.

## Layout

```
CMakeLists.txt              # deps + OpenVINS integration (the build-specific bit)
src/
  main.cpp                  # queue + worker; wires RealSense -> OpenVINS -> MQTT
  realsense_driver.{h,cpp}  # D435i: stereo IR (GS, emitter off) + accel/gyro
  vio_estimator.{h,cpp}     # OpenVINS VioManager wrapper -> global IMU pose
  mqtt_pose_publisher.{h,cpp}
  pose_json.h               # the shared PoseStamped JSON contract
  config.h                  # CLI-populated options
config/d435i/               # OpenVINS estimator + Kalibr cam-IMU calibration
  estimator_config.yaml     #   OpenVINS estimator (use_stereo, max_cameras 2)
  kalibr_imucam_chain.yaml  #   stereo intrinsics + cam-IMU extrinsics/timeshift
  kalibr_imu_chain.yaml     #   IMU noise (OpenVINS-side)
  aprilgrid.yaml            #   Kalibr calibration target
  imu_kalibr.yaml           #   IMU noise (Kalibr-side input)
scripts/pose_echo.py        # subscribe + print, to verify output
```

## Known limitations / next steps

- **Calibration** is real now (factory stereo intrinsics + a Kalibr cam-IMU
  solve), but the IMU-noise values are still defaults — run Allan variance for
  the trustworthy numbers. See [CALIBRATION.md](CALIBRATION.md).
- **IMU sync** holds the latest accel per gyro sample; linear interpolation to
  the gyro timestamp is more correct (see `realsense_driver.cpp`).
- **Live-vs-recording gyro scale.** The live D435i feed was seen reading ~2×
  while a recording of the same motion read 1× through the same code; root cause
  is still under investigation. `--gyro-scale`/`--gyro-fps`/`--imu-dump` exist to
  diagnose it — don't band-aid with `--gyro-scale` outside controlled tests.
- **Zero-velocity updates (ZUPT) — now ON, needs a hardware run to confirm.**
  When the rover bumps an obstacle and stalls, the wheels stop but the collision
  spike keeps integrating, so the estimate runs away even though the rover is
  physically still. The `--accel-clamp`/`--gyro-clamp` limiter above only caps
  the spike's magnitude; ZUPT is the real fix, and `estimator_config.yaml` now
  enables it (`try_zupt: true`, `zupt_max_velocity: 0.05`,
  `zupt_max_disparity: 0.5`, `zupt_noise_multiplier: 10`,
  `zupt_only_at_beginning: false`) with the thresholds derived from this rover's
  speeds — see the comment block there for the arithmetic. **Unverified on
  hardware:** the failure to watch for is the mirror image, a ZUPT that misfires
  while creeping and freezes position. Test by driving slowly in a straight line
  and confirming the pose keeps advancing, then by bumping an obstacle and
  confirming it re-anchors. Loosen `zupt_max_disparity` if it never fires,
  tighten `zupt_max_velocity` if it fires while moving. A wheel-odometry
  "stopped" signal from `rover_bridge` would gate it more reliably than the
  vision/IMU disparity test, and is still the better long-term answer.
- **Fast in-place spins** are the VIO failure mode for a small differential
  rover (rotation-dominant, low translation). Stereo helps (metric depth without
  parallax), but keep `rover_bridge`'s wheel odometry around as a fallback /
  future fusion input rather than deleting it.
- **OpenVINS API** here targets recent master; symbol names are flagged in
  `vio_estimator.cpp` if your version differs.

## License

[Apache License 2.0](LICENSE) — © 2026 Peter Bohm. Every source file carries an
`SPDX-License-Identifier: Apache-2.0` header. OpenVINS (GPLv3) is a separate
dependency you build and link yourself, not vendored here.
