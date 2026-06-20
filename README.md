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
                                              MQTT pose out  rover/vio/pose
                                                              │
                                              rover_bridge subscribes ───▶ control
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

Built and run on the Pi 5 (aarch64). Install:

- **librealsense2** (`realsense2`) — Intel RealSense SDK.
- **OpenCV** (`opencv4`) and **Eigen3**.
- **paho-mqtt-cpp** (`PahoMqttCpp` / `paho-mqttpp3`, which needs `paho-mqtt-c`).
- **OpenVINS**, built without ROS (see below).

```bash
# Debian/Ubuntu-ish names (RealSense per Intel's apt repo):
sudo apt install librealsense2-dev libopencv-dev libeigen3-dev \
                 libpaho-mqttpp-dev libpaho-mqtt-dev cmake build-essential
```

### Building OpenVINS (no ROS)

```bash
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
`rover_vio`'s CMake finds them via `find_package(ov_msckf)`.

> If your OpenVINS version doesn't export CMake config files, `find_package`
> will fail. Fallback: clone OpenVINS next to this repo and replace the
> `find_package(ov_msckf REQUIRED)` line in `CMakeLists.txt` with
> `add_subdirectory(../open_vins/ov_core ...)` etc. for each package. The
> integration with OpenVINS is the single most build-specific part — expect to
> adjust this line for your install.

## Build

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=$HOME/.local
cmake --build build -j4
```

## Run

```bash
# Defaults: left IR 640x480@30, emitter off, broker localhost, topic rover/vio/pose
./build/rover_vio --ov-config config/d435i/estimator_config.yaml

# Custom broker/topic to match rover_bridge:
./build/rover_vio --broker darkhorse --pose-topic r2/slam/odom/tip/pose
```

Verify it's publishing (no need for the bridge):

```bash
python scripts/pose_echo.py --broker localhost --topic rover/vio/pose
```

Then point `rover_bridge` at it (once its `pose_source` switch is added):
set `pose_source: vio` and `vio_pose_topic: rover/vio/pose`.

## Calibration

This is where the real accuracy comes from — the engine choice barely matters
next to it. Three things, all in `config/d435i/`:

1. **Camera intrinsics** (`kalibr_imucam_chain.yaml`) — seed from
   `rs-enumerate-devices -c` (the IR streams are rectified, so distortion ≈ 0).
2. **Cam-IMU extrinsics + time offset** (`kalibr_imucam_chain.yaml`) — seed
   from the factory extrinsic via the RealSense SDK; refine with a Kalibr
   cam-IMU run for good results.
3. **IMU noise** (`kalibr_imu_chain.yaml`) — start from the provided typical
   values (inflate 2-5×), refine with an Allan-variance run.

Every value to replace is flagged `TODO`/`PLACEHOLDER` in those files. Running
with the placeholders will init and produce *a* pose, but it won't be accurate
until you calibrate.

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
