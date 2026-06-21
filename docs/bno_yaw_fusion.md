# BNO055/BNO085 yaw fusion — design (PARKED)

> Status: **design only, not implemented.** Parked 2026-06-22. The goal is to
> bound the VIO's long-term **yaw drift** with an absolute magnetic heading
> reference, without touching the OpenVINS estimator.

## Why

VIO yaw about gravity is **unobservable** — there is no absolute heading
reference in a camera+IMU system, so yaw drifts slowly and without bound. No
amount of calibration fixes this (it's structural). Position, roll and pitch are
fine (gravity anchors roll/pitch; stereo + IMU anchor scale/position). A
magnetometer supplies the missing absolute-heading constraint. Mag heading has
its own errors (hard/soft-iron, motor fields) but its drift is *bounded*, unlike
VIO's unbounded yaw walk.

## Approach: loose coupling (do NOT modify OpenVINS)

OpenVINS has no magnetometer input, and adding a measurement model to its filter
is a large, fragile job. Instead, run VIO exactly as today and fuse only **yaw**,
downstream of the estimator:

```
VIO (D435i cam+IMU) ─▶ pose (position + smooth relative orientation, drifty yaw)
BNO (accel+gyro+mag) ─▶ absolute heading
                          │
                          ▼
            complementary yaw filter ─▶ published pose (position + drift-bounded yaw)
```

VIO keeps owning position, roll, pitch, and short-term yaw (smooth, low-latency).
The BNO only slowly corrects the *accumulated* yaw drift. As a bonus this also
catches a gross VIO yaw fault (e.g. the intermittent 2× gyro state) and reels it
back in.

## Chip & interface

- **Recommended: BNO085** (newer than BNO055; better on-chip fusion, lower mag
  drift, configurable reports). BNO055 works too but its fusion is a blacker box.
- **Interface: UART-RVC mode** is simplest — the BNO085 streams fused
  yaw/pitch/roll at 100 Hz over a plain UART, one fixed-length binary frame per
  sample, no SH-2/I2C protocol stack. I2C gives more control (raw reports,
  calibration status, choosing report types) at the cost of a driver.
  - Start with **UART-RVC**: a tiny parser thread, yaw is all we need.
  - Report type if using I2C/SH-2: **Rotation Vector** (accel+gyro+mag, full
    fusion, responsive) is the default choice. *Geomagnetic Rotation Vector*
    (accel+mag only, no gyro) is lower-drift but laggy — the complementary
    filter below makes the responsive one fine.

## Fusion algorithm (complementary yaw filter)

Let, in the body frame:
- `psi_vio(t)` — VIO yaw (relative to init; `psi_vio(0)=0`), = true_rel + drift(t)
- `psi_bno(t)` — BNO absolute yaw (vs magnetic north) = true_rel + C0 + noise(t),
  where `C0` is the constant offset between magnetic north and VIO-init-forward.

Track the slowly-varying offset and use it to cancel drift:

```
# once, at init (first valid BNO + VIO sample):
b0 = wrap(psi_bno(0) - psi_vio(0))          # == C0

# every update (BNO ~100 Hz):
d  = wrap(psi_bno - psi_vio)                  # = C0 + noise - drift
b += alpha * wrap(d - b)                      # low-pass; alpha from time const tau

# published yaw:
psi_out = wrap(psi_vio + (b - b0))            # starts at 0, drift-corrected
```

- `wrap(x)` wraps to (-pi, pi]; all yaw arithmetic must wrap.
- `alpha = dt / (tau + dt)`, with **tau ~ 10–60 s** — slow enough to reject mag
  glitches and short distortions (passing metal, motor transients), fast enough
  to catch VIO drift before it grows. VIO yaw drift is slow (deg/min), so a long
  tau is fine.
- Optional: **clamp the per-update correction rate** and **gate on BNO
  calibration status / motor-current** so a bad mag reading can't yank the
  heading. Freeze `b` when mag quality is low or motors are drawing hard.

Output orientation: keep VIO roll/pitch, replace yaw with `psi_out`
(recompose the quaternion as Rz(psi_out) * R_rollpitch).

## Where it plugs into rover_vio

- New `bno_driver.{h,cpp}`: opens the UART, parses RVC frames on its own thread,
  exposes the latest `(yaw, pitch, roll, stamp, quality)` atomically.
- `main.cpp` worker: after `vio.latest_pose(p)` and before publishing, run the
  complementary filter to correct `p`'s yaw using the latest BNO heading.
- Keep it behind a flag (`--bno PORT` / config `bno_port`) so VIO runs unchanged
  when no BNO is connected. Default off.

## Frame alignment

The BNO must be mounted so its yaw axis is the rover's gravity/yaw axis (flat,
z-up). Then BNO yaw = rover heading + constant, and the constant is absorbed by
`b0` (no explicit cam↔BNO calibration needed for yaw-only fusion). If the BNO is
mounted tilted, apply its mounting rotation first (or use its full quaternion and
extract heading in the body frame).

## Mounting & magnetometer caveats (from drone experience this applies double)

- **Keep it away from the motors and wheel-current paths.** Brushed DC motors and
  their leads create strong, *dynamic* magnetic fields the on-chip hard/soft-iron
  calibration cannot remove. Mount high/forward, away from the motor deck; route
  motor wires away from it.
- **In-situ calibration**: do the BNO figure-8 calibration with it mounted on the
  rover, and re-check heading vs a known direction with motors idle *and* running.
- **Degraded-environment gating**: indoors near steel/rebar the mag can be off by
  tens of degrees locally. The slow `tau` + a quality gate keep these from
  corrupting the estimate; worst case it falls back to pure VIO between good fixes.

## Config / CLI sketch

```
--bno PORT           # e.g. /dev/ttyAMA1; enables BNO yaw fusion (default off)
--bno-tau SECONDS    # complementary time constant (default ~20 s)
bno_port, bno_tau    # config.h equivalents
```

## Implementation steps (when picked up)

1. `bno_driver` + UART-RVC parser; print parsed yaw to verify wiring/mounting.
2. Log `psi_vio` vs `psi_bno` over a few minutes stationary and driving — confirm
   the offset is ~constant and the mag isn't wandering with motors.
3. Add the complementary filter in the publish path; tune `tau`.
4. Verify: drive a long loop / spin in place repeatedly — published yaw should no
   longer accumulate drift, while staying smooth.

## Future: tight coupling

A proper magnetometer measurement update inside the estimator (or switching to a
VIO that supports it) would be better — it constrains yaw continuously rather
than correcting after the fact. Much larger effort; only if the loose filter
proves insufficient.

## Open decisions (for when we pick this up)

- BNO085 vs BNO055 (lean 085).
- UART-RVC vs I2C/SH-2 (lean UART-RVC to start).
- Mounting location on the rover (needs to clear the motor deck).
- `tau` and whether to gate on motor current / mag quality.
