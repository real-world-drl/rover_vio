#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Peter Bohm
"""Subscribe to the VIO pose topic and print position + yaw.

A quick smoke test that rover_vio is publishing the shared pose contract that
rover_bridge expects — no need to bring up the bridge.

    pip install paho-mqtt
    python scripts/pose_echo.py --broker localhost --topic rover/vio/pose
"""

import argparse
import json
import math
import sys

import paho.mqtt.client as mqtt


def on_message(_c, _u, msg):
    try:
        d = json.loads(msg.payload)
        p = d["pose"]["position"]
        o = d["pose"]["orientation"]
        x, y, z, w = o["x"], o["y"], o["z"], o["w"]
        # Full ZYX (roll-pitch-yaw) decomposition — useful for reading the actual
        # sensor mounting, not just the (possibly gimbal-prone) yaw.
        roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        print(f"seq={d['header'].get('seq', '?'):>6}  "
              f"x={p['x']:+.3f} y={p['y']:+.3f} z={p['z']:+.3f}  "
              f"q=[{x:+.3f} {y:+.3f} {z:+.3f} {w:+.3f}]  "
              f"rpy=[{math.degrees(roll):+6.1f} {math.degrees(pitch):+6.1f} "
              f"{math.degrees(yaw):+6.1f}] deg")
    except (KeyError, json.JSONDecodeError) as e:
        print(f"bad pose payload: {e}", file=sys.stderr)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--broker", default="darkhorse")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--topic", default="r2/slam/odom/tip/pose")
    args = ap.parse_args()

    client = mqtt.Client()
    client.on_message = on_message
    client.connect(args.broker, args.port, 30)
    client.subscribe(args.topic, qos=0)
    print(f"listening on {args.topic} @ {args.broker}:{args.port} (Ctrl-C to stop)")
    try:
        client.loop_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
