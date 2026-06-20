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
Get `april_6x6.pdf` from the Kalibr wiki / repo, print it as large as you can
(A2/A1 is great; A4 works for a 640×480 camera up close), and **tape it flat
to a rigid board** — any bend ruins the calibration. Measure the printed tag
size and spacing and note them for the target `.yaml`:

```yaml
# aprilgrid.yaml
target_type: 'aprilgrid'
tagCols: 6
tagRows: 6
tagSize: 0.030          # measured black tag edge length, metres
tagSpacing: 0.3         # gap/tagSize ratio (printed on the sheet)
```

## 2. Record the dataset on the Pi

Good IR exposure (emitter off, well-lit room), the **whole grid in frame**, and
**slow, smooth** motion exciting all 6 axes — three rotations (pan/tilt/roll)
and three translations — over ~60–90 s. Too fast = motion blur + the IMU
saturates; too slow = the IMU isn't excited enough to observe the offsets.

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
folder to the x86 machine: `rsync -a ~/calib_imucam x86host:~/`.

## 3. Run Kalibr on the x86 machine (Docker)

```bash
# Pull a Kalibr image (e.g. stereolabs/kalibr or build per the Kalibr wiki).
docker run -it -v ~/calib_imucam:/data kalibr bash
cd /data
```

**3a. Build a ROS bag** from the folder (Kalibr's tools consume bags):

```bash
rosrun kalibr kalibr_bagcreater --folder /data --output-bag /data/imucam.bag
```

**3b. Camera intrinsics** — IR is monocular pinhole/radtan:

```bash
rosrun kalibr kalibr_calibrate_cameras \
  --bag /data/imucam.bag --topics /cam0/image_raw \
  --models pinhole-radtan --target /data/aprilgrid.yaml
# -> camchain-imucam.yaml (intrinsics)
```

> Shortcut: the factory intrinsics are already good, so you *can* skip this and
> hand-write `camchain.yaml` from `--print-calib`'s `intrinsics`. Doing the real
> intrinsic calibration is still better.

**3c. IMU noise** — start from `config/d435i/kalibr_imu_chain.yaml` (the values
we already set). For best results do a separate multi-hour stationary
Allan-variance run (`allan_variance_ros`) and update it; otherwise the current
inflated values are an acceptable input.

**3d. Cam–IMU calibration** — the main event (computes `T_cam_imu` rotation +
`timeshift_cam_imu`):

```bash
rosrun kalibr kalibr_calibrate_imu_camera \
  --bag /data/imucam.bag \
  --cam /data/camchain-imucam.yaml \
  --imu /data/kalibr_imu_chain.yaml \
  --target /data/aprilgrid.yaml
# -> camchain-imucam.yaml updated with T_cam_imu + timeshift_cam_imu, plus a report PDF
```

Check the report: reprojection errors should be **sub-pixel**, and the
estimated gravity should be ~9.81. If errors are large, the recording was too
fast / the target wasn't rigid / coverage was poor — re-record.

## 4. Drop the results into the config

From the Kalibr `camchain-imucam.yaml`, copy into
`config/d435i/kalibr_imucam_chain.yaml`:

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
