#!/usr/bin/env python3
"""
udp_test_sender.py - stands in for the SCALEXIO when testing se50_udp_ros2_gateway.py (no vehicle needed).
Sends  [v_x_Ref km/h, steer deg, brake %, enable]  as 4 little-endian float64 at 20 Hz.

    python3 udp_test_sender.py --host 127.0.0.1 --seconds 6              # ramp 0 -> 60 km/h, steering sine
    python3 udp_test_sender.py --host 127.0.0.1 --seconds 3 --garbage    # wrong-size packets (must be rejected)
"""
import argparse
import math
import socket
import struct
import time

ap = argparse.ArgumentParser()
ap.add_argument("--host", default="127.0.0.1")
ap.add_argument("--port", type=int, default=5005)
ap.add_argument("--seconds", type=float, default=6)
ap.add_argument("--garbage", action="store_true")
ap.add_argument("--three", action="store_true", help="send 24-byte packets (no enable value)")
a = ap.parse_args()

s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
t0 = time.time()
while time.time() - t0 < a.seconds:
    t = time.time() - t0
    v = min(60.0, 10.0 * t)                              # km/h ramp
    steer = 90.0 * math.sin(0.8 * t)                     # deg: far beyond +-30 on purpose
    brake = 40.0 if t > a.seconds - 1.0 else 0.0
    if a.garbage:
        data = b"\x00" * 13
    elif a.three:
        data = struct.pack("<3d", v, steer, brake)
    else:
        data = struct.pack("<4d", v, steer, brake, 1.0)
    s.sendto(data, (a.host, a.port))
    time.sleep(0.05)
print("sender done")
