#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
se50_udp_ros2_gateway.py  -  SCALEXIO (UDP)  ->  VIRYA DBW skateboard (ROS2)        runs on the SE50
===================================================================================================
Receives UDP datagrams from the SCALEXIO and republishes them as the documented DBW topics at 20 Hz:
    /dbw/deadman_switch  std_msgs/String   "Auto"          20 Hz
    /dbw/auto/cmd_vel    std_msgs/Float64  m/s             20 Hz
    /dbw/auto/cmd_steer  std_msgs/Float64  deg (left +)    20 Hz     (steering-WHEEL angle, per Virya)
    /dbw/auto/brake      std_msgs/Bool     True = brake    on change (+ 1 s refresh)

UDP payload (little-endian float64, all fixed order):
    [0] v_x_Ref   km/h   (Driver:v_x_Ref)
    [1] steer     deg    (Driver:Angle_SteeringWheel)
    [2] brake     %      (Driver:Pos_BrakePedal)
    [3] enable    0/1    optional - 24-byte packets (3 values) are accepted and mean enable = 1

SAFETY (read before --arm)
  * DEFAULT IS DRY RUN: nothing is published, no ROS2 needed. Use it to look at what WOULD be sent.
  * --arm publishes to the real vehicle. It needs ROS_DOMAIN_ID=5 (Virya), a typed confirmation and the
    pre-operation checklist: trained operator present, E-stop reachable, handbrake released, Auto Mode button engaged,
    vehicle on a bench / free of people, SE50 on wired LAN only.
  * Hard limits (cannot be raised from the command line): speed 0..1.39 m/s, steering +-30 deg.
    --speed-scale / --steer-scale only scale DOWN a profile (e.g. 60 km/h scenario -> 1.39 m/s needs 0.083).
  * Link loss (no valid packet for --timeout s), enable = 0, or Ctrl+C: brake = True, speed -> 0, steering -> 0
    (rate limited), then after --holdoff s the gateway STOPS publishing (the DBW goes idle and brakes by itself).
  * The ModelDesk scenarios are NOT limited to walking speed: never feed them unscaled.

Usage on the SE50 (after the Virya DBW node is running, see the Virya setup document):
    python3 se50_udp_ros2_gateway.py                         # dry run, port 5005
    python3 se50_udp_ros2_gateway.py --speed-scale 0.083 --steer-scale 0.1     # dry run with scaling
    source /opt/ros/<distro>/setup.bash; export ROS_DOMAIN_ID=5
    python3 se50_udp_ros2_gateway.py --arm --speed-scale 0.083 --steer-scale 0.1 --feedback-log fb.csv
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import socket
import struct
import sys
import threading
import time

V_MAX = 1.39        # m/s   (Virya: "up to 1.39 m/s")
STEER_MAX = 30.0    # deg   (Virya: "up to 30 degrees left and right")
RATE_HZ = 20.0      # Virya: deadman, velocity, steering must be published at 20 Hz


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def slew(cur, tgt, rate, dt):
    step = rate * dt
    return cur + clamp(tgt - cur, -step, step)


class Gateway:
    def __init__(self, a):
        self.a = a
        self.lock = threading.Lock()
        self.pkt = None            # (v_kmh, steer_deg, brake_pct, enable)
        self.t_rx = None
        self.good = self.bad = 0
        self.v = 0.0               # commanded speed after slew limit
        self.steer = 0.0
        self.brake = True          # start braked
        self.lost_since = None
        self.clipped = False

    # ---- receiver --------------------------------------------------------------------------------
    def decode(self, data):
        if len(data) not in (24, 32):
            return None
        fmt = ("<" if self.a.byteorder == "little" else ">") + "d" * (len(data) // 8)
        vals = struct.unpack(fmt, data)
        if not all(math.isfinite(x) for x in vals):
            return None
        enable = vals[3] if len(vals) == 4 else 1.0
        return vals[0], vals[1], vals[2], enable

    def rx_loop(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind((self.a.bind, self.a.port))
        s.settimeout(0.5)
        while True:
            try:
                data, addr = s.recvfrom(1024)
            except socket.timeout:
                continue
            if self.a.allow_ip and addr[0] != self.a.allow_ip:
                self.bad += 1
                continue
            p = self.decode(data)
            with self.lock:
                if p is None:
                    self.bad += 1
                else:
                    self.pkt, self.t_rx = p, time.monotonic()
                    self.good += 1

    # ---- 20 Hz control law -----------------------------------------------------------------------
    def compute(self, now, dt):
        a = self.a
        with self.lock:
            pkt, t_rx = self.pkt, self.t_rx
        age = (now - t_rx) if t_rx is not None else float("inf")
        link_ok = age <= a.timeout
        enable = pkt is not None and pkt[3] >= 0.5
        reason = "OK"
        if not link_ok:
            reason = "NO-LINK" if t_rx is None else "TIMEOUT(%.2fs)" % age
        elif not enable:
            reason = "DISABLED"

        if reason == "OK":
            self.lost_since = None
            v_t = max(0.0, pkt[0] / 3.6) * a.speed_scale
            s_t = pkt[1] * a.steer_scale
            self.clipped = v_t > a.vmax or abs(s_t) > a.smax
            v_t = clamp(v_t, 0.0, a.vmax)
            s_t = clamp(s_t, -a.smax, a.smax)
            brake_t = pkt[2] >= a.brake_threshold
            if brake_t:
                v_t = 0.0
        else:
            if self.lost_since is None:
                self.lost_since = now
            v_t, s_t, brake_t = 0.0, 0.0, True
        # braking / stop is never rate limited; acceleration and steering are
        self.v = v_t if v_t < self.v else slew(self.v, v_t, a.max_accel, dt)
        self.steer = slew(self.steer, s_t, a.max_steer_rate, dt)
        self.brake = brake_t
        publish = reason == "OK" or (now - self.lost_since) <= a.holdoff
        return dict(reason=reason, publish=publish, v=self.v, steer=self.steer, brake=self.brake,
                    clipped=self.clipped, age=age)


# --------------------------------------------------------------------------------------------------
class DryPublisher:
    def __init__(self):
        self.n = 0

    def publish(self, out, t):
        self.n += 1
        if self.n % 10 == 1 or out["reason"] != "OK":      # ~2 lines per second
            print("[DRY] %-14s publish=%-5s cmd_vel=%5.2f m/s  cmd_steer=%6.2f deg  brake=%-5s%s" % (
                out["reason"], out["publish"], out["v"], out["steer"], out["brake"],
                "  (CLIPPED to vehicle limit)" if out["clipped"] else ""))

    def spin(self):
        pass

    def shutdown(self):
        pass


class RosPublisher:
    def __init__(self, a):
        import rclpy
        from std_msgs.msg import Bool, Float64, Int32, String
        self.rclpy, self.Bool, self.Float64, self.String = rclpy, Bool, Float64, String
        rclpy.init()
        self.node = rclpy.create_node("scalexio_udp_bridge")
        self.p_dead = self.node.create_publisher(String, "/dbw/deadman_switch", 10)
        self.p_vel = self.node.create_publisher(Float64, "/dbw/auto/cmd_vel", 10)
        self.p_steer = self.node.create_publisher(Float64, "/dbw/auto/cmd_steer", 10)
        self.p_brake = self.node.create_publisher(Bool, "/dbw/auto/brake", 10)
        self.last_brake, self.t_brake = None, 0.0
        self.fb = None
        if a.feedback_log:
            self.fb = open(a.feedback_log, "w", newline="", encoding="utf-8")
            self.fbw = csv.writer(self.fb)
            self.fbw.writerow(["t_epoch", "topic", "value"])
            for topic, typ in (("/dbw/feedback/current_steer", Float64), ("/dbw/feedback/vehicle_speed", Float64),
                               ("/dbw/feedback/brake_status", Int32), ("/dbw/feedback/mode", Int32),
                               ("/dbw/feedback/status", Int32), ("/dbw/diagnostics", String)):
                self.node.create_subscription(typ, topic, self._mk_cb(topic), 10)

    def _mk_cb(self, topic):
        def cb(msg):
            self.fbw.writerow(["%.3f" % time.time(), topic, msg.data])
            self.fb.flush()
        return cb

    def publish(self, out, t):
        if not out["publish"]:
            return                                   # let the DBW time out into idle + brakes
        m = self.String(); m.data = "Auto"; self.p_dead.publish(m)
        m = self.Float64(); m.data = float(out["v"]); self.p_vel.publish(m)
        m = self.Float64(); m.data = float(out["steer"]); self.p_steer.publish(m)
        if out["brake"] != self.last_brake or t - self.t_brake > 1.0:
            m = self.Bool(); m.data = bool(out["brake"]); self.p_brake.publish(m)
            self.last_brake, self.t_brake = out["brake"], t
        if self.p_dead.get_subscription_count() == 0:
            print("[WARN] nobody subscribes to /dbw/deadman_switch - is the DBW node running?")

    def spin(self):
        self.rclpy.spin_once(self.node, timeout_sec=0.0)

    def shutdown(self):
        try:
            m = self.Bool(); m.data = True; self.p_brake.publish(m)
            m = self.Float64(); m.data = 0.0; self.p_vel.publish(m)
            self.node.destroy_node()
            self.rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass
        if self.fb:
            self.fb.close()


def checklist_and_confirm():
    print("""
PRE-OPERATION CHECKLIST (Virya document)  - all must be true:
  [ ] a trained operator is present with both hands free
  [ ] E-stop is reachable and DISENGAGED, handbrake RELEASED
  [ ] Auto Mode button is engaged, steering wheel re-centred
  [ ] ROS_DOMAIN_ID = 5, SE50 on wired LAN only (no Wi-Fi)
  [ ] the vehicle is on a bench or in a clear area, nobody in front of it
  [ ] the SCALEXIO profile is scaled to <= 1.39 m/s and <= 30 deg
""")
    return input("Type ARM to publish to the vehicle (anything else = abort): ").strip() == "ARM"


def main(argv=None):
    ap = argparse.ArgumentParser(description="SCALEXIO UDP -> VIRYA DBW ROS2 gateway (dry run by default)")
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--allow-ip", help="accept packets only from this source IP")
    ap.add_argument("--byteorder", choices=("little", "big"), default="little")
    ap.add_argument("--timeout", type=float, default=0.25, help="s without a valid packet -> stop")
    ap.add_argument("--holdoff", type=float, default=1.0, help="s of brake/zero commands after link loss, then publishing stops")
    ap.add_argument("--speed-scale", type=float, default=1.0, help="scale the incoming speed DOWN (60 km/h -> 1.39 m/s = 0.083)")
    ap.add_argument("--steer-scale", type=float, default=1.0)
    ap.add_argument("--vmax", type=float, default=V_MAX)
    ap.add_argument("--smax", type=float, default=STEER_MAX)
    ap.add_argument("--max-accel", type=float, default=0.5, help="m/s^2 limit on speed increase (my default - tune with the operator)")
    ap.add_argument("--max-steer-rate", type=float, default=20.0, help="deg/s steering limit (my default - tune with the operator)")
    ap.add_argument("--brake-threshold", type=float, default=5.0, help="pedal %% at or above which the brake topic is True")
    ap.add_argument("--feedback-log", help="CSV file for /dbw/feedback/* (ARM mode only)")
    ap.add_argument("--arm", action="store_true", help="REALLY publish to the vehicle")
    ap.add_argument("--yes", action="store_true", help="skip the typed confirmation (not recommended)")
    ap.add_argument("--duration", type=float, help="stop after this many seconds (testing)")
    a = ap.parse_args(argv)

    a.vmax = min(a.vmax, V_MAX)          # limits can only be lowered
    a.smax = min(a.smax, STEER_MAX)
    if a.speed_scale <= 0 or a.speed_scale > 1 or a.steer_scale <= 0 or a.steer_scale > 1:
        print("speed/steer scale must be in (0, 1].")
        return 2

    if a.arm:
        if os.environ.get("ROS_DOMAIN_ID") != "5":
            print("STOP: ROS_DOMAIN_ID must be 5 (Virya). Run: export ROS_DOMAIN_ID=5")
            return 3
        if not a.yes and not checklist_and_confirm():
            print("Aborted - nothing published.")
            return 4
        pub = RosPublisher(a)
        print("ARMED: publishing to the DBW at %.0f Hz. Ctrl+C = brake and stop." % RATE_HZ)
    else:
        pub = DryPublisher()
        print("DRY RUN - nothing is published. Listening on UDP %s:%d" % (a.bind, a.port))

    gw = Gateway(a)
    threading.Thread(target=gw.rx_loop, daemon=True).start()
    dt = 1.0 / RATE_HZ
    t0 = nxt = time.monotonic()
    last_stat = t0
    try:
        while True:
            now = time.monotonic()
            if now >= nxt:
                out = gw.compute(now, dt)
                pub.publish(out, now)
                nxt += dt
                if now > nxt + 1.0:
                    nxt = now
            pub.spin()
            if now - last_stat > 5.0:
                print("[stat] packets ok=%d rejected=%d" % (gw.good, gw.bad))
                last_stat = now
            if a.duration and now - t0 > a.duration:
                break
            time.sleep(0.002)
    except KeyboardInterrupt:
        print("\nStopping: brake + zero speed.")
    finally:
        gw.v = 0.0
        pub.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
