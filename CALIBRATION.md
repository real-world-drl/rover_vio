# Cam–IMU calibration (Kalibr)

The factory intrinsics + identity extrinsic from `--print-calib` get VIO
*running*, but not *stable* — VIO drifts even while the camera sits still
because the cam↔IMU rotation/time-offset aren't precise enough. This walks
through a proper [Kalibr](https://github.com/ethz-asl/kalibr) cam–IMU
calibration, which is what makes the pose actually hold.

**Split of work:** record the dataset **on the Pi** (the camera is there);
run Kalibr **on an x86 machine** (laptop/desktop) — Kalibr is painful to build
on ARM, and its Docker image is x86. The Pi-side recorder is built into
`rover_vio` (`--record-calib`).

## 1. Print the target (AprilGrid)

Use a Kalibr **AprilGrid** (robust to partial views, no orientation ambiguity).
Kalibr no longer hosts the pre-made PDFs — **generate** one with
`kalibr_create_target_pdf` (in the same x86 Docker image as the rest of step 3).
A 6×8 grid fills A3 nicely; the matching target description ships in this repo
as `config/d435i/aprilgrid.yaml`.

```bash
# In a dir mounted into the container; writes a3_aprilgrid.pdf there.
docker run --rm --entrypoint bash -v "$PWD:/data" -w /data kalibr \
  -c "source /catkin_ws/devel/setup.bash && \
      rosrun kalibr kalibr_create_target_pdf --type apriltag \
        --nx 6 --ny 8 --tsize 0.03 --tspace 0.3 a3_aprilgrid"
sudo chown $(id -u):$(id -g) a3_aprilgrid.pdf   # comes out root-owned
```

Print it **at 100% / "Actual size"** (never "fit to page" — that rescales and
ruins the metric scale), print as large as your paper allows (A3 here; A4 works
for a 640×480 camera up close), and **tape it flat to a rigid board** — any bend
ruins the calibration.

Then **caliper a black tag's edge** and put that into `tagSize` in
`config/d435i/aprilgrid.yaml`. Printers fudge scale a percent or two, so the
measured value is what counts:

```yaml
# config/d435i/aprilgrid.yaml  (copy to the calib folder as aprilgrid.yaml)
target_type: 'aprilgrid'
tagCols: 6
tagRows: 8
tagSize: 0.0358         # MEASURED black tag edge length, metres
tagSpacing: 0.3         # gap/tagSize RATIO == --tspace; scale-invariant, don't remeasure
```

`tagSpacing` is the dimensionless `gap ÷ tagSize` ratio — it equals the
`--tspace` you generated with (0.3) and is unaffected by print scaling, so you
only ever measure `tagSize`.

## 2. Record the dataset on the Pi

Good IR exposure (emitter off, well-lit room), the **whole grid in frame**, and
**slow, smooth** motion exciting all 6 axes — three rotations (pan/tilt/roll)
and three translations — over ~60–90 s. Too fast = motion blur + the IMU
saturates; too slow = the IMU isn't excited enough to observe the offsets.

**Two framing rules that make or break it (a far/flat-on recording fails):**

- **Fill the frame.** Get close enough that the grid covers ~half to two-thirds
  of the image (~0.4–0.7 m for the A3 sheet). Small/far tags don't get detected
  — a too-far first attempt detected only 131 of 2249 frames (~6%) and the
  whole calibration came out NaN.
- **Tilt steeply.** View the grid from strong angles (up to ~45° off-axis) from
  left/right/above/below — *don't* hold it fronto-parallel. Kalibr initializes
  focal length from perspective; flat-on views make that init fail (→ NaN
  intrinsics). Steep tilts also help the cam-IMU extrinsic.

Sanity check the result: after `kalibr_calibrate_cameras`, "Extracted corners
for N images" should be a large fraction of the total, and intrinsics must be
finite (not `.nan`). If you see NaN, it's a recording problem (too far / too
flat / too blurry), not a config one — re-record closer and with more tilt.

```bash
./build/rover_vio --record-calib ~/calib_imucam --record-seconds 75
```

This writes Kalibr's expected layout, with camera and IMU on the **same clock**
(global time on):

```
~/calib_imucam/
  cam0/<timestamp_ns>.png     # IR frames
  imu0.csv                    # ns, wx,wy,wz, ax,ay,az
```

Sanity-check the printed `img=`/`imu=` counts grow (~30/s and ~200/s). Copy the
folder to the x86 machine: `rsync -a ~/calib_imucam x86host:~/`. Then drop the
target + IMU-noise configs in alongside it so Kalibr can see them under `/data`:

```bash
cp config/d435i/aprilgrid.yaml  ~/calib_imucam/   # plain YAML, Kalibr-only
cp config/d435i/imu_kalibr.yaml ~/calib_imucam/   # FLAT IMU format for Kalibr's --imu
```

> **Two IMU files, two formats — don't mix them up.** Kalibr's `--imu` reader
> wants a **flat** file (`imu_kalibr.yaml`: noise keys + `update_rate` +
> `rostopic` at top level, no `%YAML:1.0`). The other file,
> `kalibr_imu_chain.yaml`, is the **nested** `imu0:` / `%YAML:1.0` format that
> *OpenVINS* reads — feeding it to Kalibr fails with "Field 'update_rate'
> missing". Keep the noise numbers in the two files in sync.

## 3. Run Kalibr on the x86 machine (Docker)

Build the image once from the Kalibr repo (`docker build -t kalibr -f
Dockerfile_ros1_20_04 .`). Two gotchas with that image:

- Its **ENTRYPOINT swallows appended commands**, so non-interactive runs need
  `--entrypoint bash`.
- Kalibr's tools aren't on the bare `PATH`; **source the workspace** and invoke
  via `rosrun kalibr <tool>`.

Work interactively (the shell auto-sources ROS via bashrc):

```bash
docker run -it -v ~/calib_imucam:/data kalibr bash
source /catkin_ws/devel/setup.bash    # if rosrun can't find the kalibr package
cd /data
```

(For a one-shot instead: `docker run --rm --entrypoint bash -v ~/calib_imucam:/data
-w /data kalibr -c "source /catkin_ws/devel/setup.bash && rosrun kalibr <tool> ..."`.)

**3a. Build a ROS bag** from the folder (Kalibr's tools consume bags):

```bash
rosrun kalibr kalibr_bagcreater --folder /data --output-bag /data/imucam.bag
```

**3b. Camera intrinsics** — IR is monocular pinhole/radtan. `--dont-show-report`
is required (no X display in the container):

```bash
rosrun kalibr kalibr_calibrate_cameras \
  --bag /data/imucam.bag --topics /cam0/image_raw \
  --models pinhole-radtan --target /data/aprilgrid.yaml --dont-show-report
# -> imucam-camchain.yaml  (named after the bag: imucam.bag)
```

Sanity check: "Extracted corners for N images" should be a large fraction of the
total and the printed intrinsics must be finite (not `.nan`). NaN ⇒ recording
too far / too flat / too blurry (see step 2), not a config problem.

> Shortcut: the factory intrinsics are already good, so you *can* skip this and
> hand-write the camchain from `--print-calib`'s `intrinsics`. Doing the real
> intrinsic calibration is still better.

**3c. IMU noise** — pass `config/d435i/imu_kalibr.yaml` (the FLAT Kalibr-input
format — NOT the nested `kalibr_imu_chain.yaml`, which is OpenVINS-only and will
error with "Field 'update_rate' missing"). For best results do a separate
multi-hour stationary Allan-variance run (`allan_variance_ros`) and update both
IMU files; otherwise the current inflated values are an acceptable input.

**3d. Cam–IMU calibration** — the main event (computes `T_cam_imu` rotation +
`timeshift_cam_imu`):

```bash
rosrun kalibr kalibr_calibrate_imu_camera \
  --bag /data/imucam.bag \
  --cam /data/imucam-camchain.yaml \
  --imu /data/imu_kalibr.yaml \
  --target /data/aprilgrid.yaml --dont-show-report
# -> imucam-camchain-imucam.yaml (T_cam_imu + timeshift_cam_imu) + report PDF
```

Check the result: reprojection error should be **sub-pixel** and the estimated
gravity ~9.81 m/s². If errors are large, the recording was too fast / the target
wasn't rigid / coverage was poor — re-record.

## 4. Drop the results into the config

From the Kalibr `imucam-camchain-imucam.yaml`, copy into
`config/d435i/kalibr_imucam_chain.yaml` (keep that file's `%YAML:1.0` header —
OpenVINS reads it via OpenCV):

- `intrinsics`, `distortion_coeffs` (if you did 3b),
- the full **`T_cam_imu`** 4×4 (the rotation will no longer be identity),
- `timeshift_cam_imu`.

Update `config/d435i/kalibr_imu_chain.yaml` if you did the Allan-variance run.

Then **re-enable online refinement on top of the good seed** — in
`estimator_config.yaml`:

```yaml
calib_cam_extrinsics: true     # small online refinement of a now-good seed
calib_cam_intrinsics: true
calib_cam_timeoffset: true
```

(With a *good* Kalibr seed, online refinement helps; the earlier divergence was
from refining a *bad* identity seed.)

## 5. Verify

Run VIO, do the still→move init, then set it on the floor: `ba` should be small
(not 0.77), and a stationary `dist` should hold to centimetres instead of
walking away. Then drive the rover and watch the trajectory in `pose_echo`.
