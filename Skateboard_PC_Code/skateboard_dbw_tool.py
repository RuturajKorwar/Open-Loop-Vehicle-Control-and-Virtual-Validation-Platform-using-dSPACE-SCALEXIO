#!/usr/bin/env python3
"""
skateboard_dbw_tool.py - standalone tool for the VIRYA skateboard DBW (ROS2).
Runs on the PC that is on the skateboard's wired network (normally the SE50).
No SCALEXIO, no gateway, no UDP: it talks to the /dbw/* ROS2 topics only.

  inspect   READ-ONLY. Checks the environment and network, discovers the ROS2
            graph, compares the /dbw topics against the Virya document,
            subscribes to the feedback topics, prints rates and values and a
            readiness verdict. It never publishes.

  drive     Commands steering, speed ("accelerate") and brake.
            DRY RUN by default (nothing is published, rclpy is not needed).
            --arm publishes for real, after the safety gates and typing ARM.
            Sources:  --profile steer|accel|brake   (built-in, low speed)
                      --csv FILE   (columns: t,speed_mps,steer_deg,brake)
                      --keyboard   (w/s speed, a/d steer, space brake, r release,
                                    x zero, q quit; no key for 1 s = brake)

Topics (from the Virya document, Rev 1.0.1):
  /dbw/deadman_switch  std_msgs/String  "Auto"       20 Hz
  /dbw/auto/cmd_vel    std_msgs/Float64 m/s          20 Hz   max 1.39
  /dbw/auto/cmd_steer  std_msgs/Float64 deg (steering WHEEL, left +) 20 Hz  +-30
  /dbw/auto/brake      std_msgs/Bool    True = stop + brake   on change
  /dbw/feedback/*, /dbw/diagnostics   (read only)
Note: cmd_vel is a SPEED command, so "accelerate" = raise the speed command.

Safety design (do not remove): hard limits 1.39 m/s and +-30 deg (options can
only LOWER them); defaults are lower still; acceleration and steering-rate
limits; braking is never rate limited; refuses to arm unless ROS_DOMAIN_ID=5,
no Wi-Fi is up, topic types match, nobody else publishes the command topics,
the DBW is in Auto mode and not in Fault; aborts on Fault/mode loss/feedback
loss; Ctrl+C or the end of a run brakes, then stops publishing so the DBW idles.
This tool never bypasses the deadman: it publishes it only while it commands.
Untested against the real vehicle. A trained operator, the E-stop and a clear
area (or the wheels off the ground) are required.
"""
import argparse
import csv
import glob
import math
import os
import platform
import select
import socket
import subprocess
import sys
import time

V_HARD = 1.39
STEER_HARD = 30.0
DOMAIN = "5"
HZ = 20.0
DT = 1.0 / HZ

EXPECTED = {
    "/dbw/deadman_switch": "std_msgs/msg/String",
    "/dbw/auto/cmd_vel": "std_msgs/msg/Float64",
    "/dbw/auto/cmd_steer": "std_msgs/msg/Float64",
    "/dbw/auto/brake": "std_msgs/msg/Bool",
}
FEEDBACK_HINT = ["current_steer", "vehicle_speed", "brake_status", "mode", "status"]
MODE = {0: "manual", 1: "AUTO"}
STATUS = {1: "IDLE", 3: "AUTO", 5: "FAULT"}


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def say(*a):
    print(*a, flush=True)


# --------------------------------------------------------------------------
# environment / network
# --------------------------------------------------------------------------
def wifi_interfaces():
    out = []
    for p in glob.glob("/sys/class/net/*/wireless"):
        name = p.split("/")[4]
        try:
            st = open("/sys/class/net/%s/operstate" % name).read().strip()
        except OSError:
            st = "?"
        out.append((name, st))
    return out


def ip_addresses():
    try:
        r = subprocess.run(["ip", "-o", "-4", "addr"], capture_output=True, text=True, timeout=3)
        rows = []
        for ln in r.stdout.splitlines():
            f = ln.split()
            if len(f) >= 4:
                rows.append((f[1], f[3]))
        if rows:
            return rows
    except (OSError, subprocess.SubprocessError):
        pass
    try:
        return [("host", ip) for ip in sorted({i[4][0] for i in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)})]
    except OSError:
        return []


def env_report():
    say("== Environment")
    say("  host            : %s (%s %s)" % (socket.gethostname(), platform.system(), platform.release()))
    for k in ("ROS_DISTRO", "ROS_DOMAIN_ID", "RMW_IMPLEMENTATION", "ROS_LOCALHOST_ONLY"):
        say("  %-16s: %s" % (k, os.environ.get(k, "(not set)")))
    if os.environ.get("ROS_DOMAIN_ID") != DOMAIN:
        say("  !! ROS_DOMAIN_ID must be %s for the Virya vehicle:  export ROS_DOMAIN_ID=%s" % (DOMAIN, DOMAIN))
    say("  IPv4 addresses  :")
    for n, a in ip_addresses():
        say("      %-10s %s" % (n, a))
    w = wifi_interfaces()
    if w:
        for n, st in w:
            say("  wireless iface  : %s is %s%s" % (n, st, "   !! Virya: wired LAN only, switch Wi-Fi off" if st == "up" else ""))
    else:
        say("  wireless iface  : none found (on non-Linux systems check manually: Wi-Fi must be off)")


# --------------------------------------------------------------------------
# ROS layer
# --------------------------------------------------------------------------
class Feedback:
    """Latest value, count and rate for every subscribed topic."""

    def __init__(self, logfile=None):
        self.last = {}
        self.count = {}
        self.t0 = {}
        self.t1 = {}
        self.log = None
        if logfile:
            self.fh = open(logfile, "w", newline="", encoding="utf-8")
            self.log = csv.writer(self.fh)
            self.log.writerow(["time_s", "topic", "value"])
        self.start = time.monotonic()

    def update(self, topic, msg):
        now = time.monotonic()
        val = getattr(msg, "data", msg)
        self.last[topic] = val
        self.count[topic] = self.count.get(topic, 0) + 1
        self.t0.setdefault(topic, now)
        self.t1[topic] = now
        if self.log:
            self.log.writerow(["%.3f" % (now - self.start), topic, val])

    def rate(self, topic):
        n = self.count.get(topic, 0)
        if n < 2 or self.t1[topic] <= self.t0[topic]:
            return 0.0
        return (n - 1) / (self.t1[topic] - self.t0[topic])

    def age(self, topic):
        return time.monotonic() - self.t1[topic] if topic in self.t1 else float("inf")

    def find(self, suffix):
        for t in self.last:
            if t.endswith("/" + suffix):
                return t
        return None

    def close(self):
        if self.log:
            self.fh.close()


class RosIO:
    def __init__(self, feedback_log=None):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile
        self.rclpy = rclpy
        rclpy.init()
        self.node = Node("skateboard_dbw_tool")
        self.qos = QoSProfile(depth=10)
        self.fb = Feedback(feedback_log)
        self.pubs = {}
        self.subs = {}

    # discovery -----------------------------------------------------------
    def spin(self, secs):
        end = time.monotonic() + secs
        while True:                      # always at least one pass, even for secs == 0
            self.rclpy.spin_once(self.node, timeout_sec=min(0.05, max(0.0, secs)))
            if time.monotonic() >= end:
                break

    def topics(self):
        return dict((n, t[0] if t else "?") for n, t in self.node.get_topic_names_and_types())

    def endpoints(self, topic, kind):
        try:
            fn = self.node.get_publishers_info_by_topic if kind == "pub" else self.node.get_subscriptions_info_by_topic
            return list(fn(topic))
        except Exception:
            return []

    def nodes(self):
        try:
            return self.node.get_node_names_and_namespaces()
        except Exception:
            return []

    # subscriptions ---------------------------------------------------------
    def subscribe_dbw(self, topics):
        from rosidl_runtime_py.utilities import get_message
        for name, typ in topics.items():
            if name in self.subs:
                continue
            if not (name.startswith("/dbw/feedback") or name == "/dbw/diagnostics"):
                continue
            try:
                cls = get_message(typ)
            except Exception as e:
                say("  cannot load message type %s for %s: %s" % (typ, name, e))
                continue
            self.subs[name] = self.node.create_subscription(
                cls, name, (lambda m, n=name: self.fb.update(n, m)), self.qos)

    # publishing ------------------------------------------------------------
    def _pub(self, name, cls):
        if name not in self.pubs:
            self.pubs[name] = self.node.create_publisher(cls, name, self.qos)
        return self.pubs[name]

    def publish(self, deadman, vel, steer, brake):
        """deadman: bool; brake: None (no publish) or bool."""
        from std_msgs.msg import Bool, Float64, String
        if deadman:
            self._pub("/dbw/deadman_switch", String).publish(String(data="Auto"))
        self._pub("/dbw/auto/cmd_vel", Float64).publish(Float64(data=float(vel)))
        self._pub("/dbw/auto/cmd_steer", Float64).publish(Float64(data=float(steer)))
        if brake is not None:
            self._pub("/dbw/auto/brake", Bool).publish(Bool(data=bool(brake)))

    def close(self):
        self.fb.close()
        try:
            self.node.destroy_node()
            self.rclpy.shutdown()
        except Exception:
            pass


class DryIO:
    """Stands in for RosIO in dry-run: prints instead of publishing."""

    def __init__(self):
        self.fb = Feedback(None)

    def spin(self, secs):
        pass

    def publish(self, deadman, vel, steer, brake):
        pass

    def close(self):
        pass


def qos_text(q):
    try:
        return "%s/%s" % (q.reliability.name.replace("RELIABILITY_", ""), q.durability.name.replace("DURABILITY_", ""))
    except Exception:
        return "?"


# --------------------------------------------------------------------------
# inspect
# --------------------------------------------------------------------------
def cmd_inspect(a):
    env_report()
    try:
        io = RosIO(a.log)
    except ImportError:
        say("\n!! rclpy is not available here. Source your ROS2 setup first, e.g.\n"
            "     source /opt/ros/<distro>/setup.bash\n   then run this again.")
        return 2
    try:
        say("\n== Discovering the ROS2 graph for %.0f s ..." % a.discover)
        io.spin(a.discover)
        topics = io.topics()
        nodes = io.nodes()
        say("  %d nodes, %d topics" % (len(nodes), len(topics)))
        for n, ns in sorted(nodes):
            say("    node %s%s" % (ns if ns != "/" else "/", n))
        dbw = sorted(t for t in topics if t.startswith("/dbw"))
        say("\n== /dbw topics found: %d" % len(dbw))
        for t in dbw:
            pubs = io.endpoints(t, "pub")
            subs = io.endpoints(t, "sub")
            say("  %-34s %-26s pub=%d sub=%d" % (t, topics[t], len(pubs), len(subs)))
            for p in pubs:
                say("        publisher  %s  qos=%s" % (p.node_name, qos_text(p.qos_profile)))
            for s in subs:
                say("        subscriber %s  qos=%s" % (s.node_name, qos_text(s.qos_profile)))

        say("\n== Comparison with the Virya document")
        issues = 0
        for t, typ in EXPECTED.items():
            if t not in topics:
                say("  MISSING     %s (is the DBW stack running?)" % t)
                issues += 1
            elif topics[t] != typ:
                say("  TYPE DIFFERS %s: found %s, document says %s  -> do not publish" % (t, topics[t], typ))
                issues += 1
            else:
                subs = io.endpoints(t, "sub")
                pubs = io.endpoints(t, "pub")
                note = []
                if not subs:
                    note.append("nobody is listening")
                if pubs:
                    note.append("already published by %s" % ", ".join(p.node_name for p in pubs))
                say("  ok          %s%s" % (t, ("   !! " + "; ".join(note)) if note else ""))
                issues += 1 if note else 0

        say("\n== Feedback for %.0f s (read only)" % a.watch)
        io.subscribe_dbw(topics)
        io.spin(a.watch)
        fb = io.fb
        if not fb.last:
            say("  no feedback received.")
            issues += 1
        for t in sorted(fb.last):
            say("  %-34s rate %5.1f Hz   last = %s" % (t, fb.rate(t), fb.last[t]))
        mt, st = fb.find("mode"), fb.find("status")
        if mt:
            say("  decoded mode   : %s" % MODE.get(fb.last[mt], fb.last[mt]))
        if st:
            say("  decoded status : %s" % STATUS.get(fb.last[st], fb.last[st]))

        say("\n== Verdict")
        ready = issues == 0 and mt is not None and st is not None and fb.last[mt] == 1 and fb.last[st] != 5
        if ready:
            say("  Topics match and the DBW reports Auto mode: 'drive' could be armed (operator checklist still applies).")
        else:
            say("  NOT ready to arm. Fix the items above; Auto mode needs the Auto Mode button engaged and no fault.")
        say("  Nothing was published.")
        return 0
    finally:
        io.close()


# --------------------------------------------------------------------------
# command sources
# --------------------------------------------------------------------------
class Controller:
    """Rate limits the commands. Braking is immediate."""

    def __init__(self, vmax, smax, acc, rate):
        self.vmax, self.smax, self.acc, self.rate = vmax, smax, acc, rate
        self.v, self.st, self.brake = 0.0, 0.0, True

    def step(self, dt, tv, ts, breq):
        if not (math.isfinite(tv) and math.isfinite(ts)):
            tv, ts, breq = 0.0, 0.0, True
        tv = clamp(tv, 0.0, self.vmax)
        ts = clamp(ts, -self.smax, self.smax)
        if breq:
            self.v, self.brake = 0.0, True
        else:
            self.brake = False
            self.v += clamp(tv - self.v, -self.acc * dt, self.acc * dt)
        self.st += clamp(ts - self.st, -self.rate * dt, self.rate * dt)
        return self.v, self.st, self.brake


class KeyframeSource:
    """Piecewise-linear speed and steering, step brake: rows (t, v, steer, brake)."""

    def __init__(self, rows):
        self.rows = rows
        self.end = rows[-1][0]

    def get(self, t):
        r = self.rows
        if t >= self.end:
            return r[-1][1], r[-1][2], r[-1][3], True
        for i in range(len(r) - 1):
            if r[i][0] <= t < r[i + 1][0]:
                k = (t - r[i][0]) / max(1e-9, r[i + 1][0] - r[i][0])
                return (r[i][1] + k * (r[i + 1][1] - r[i][1]),
                        r[i][2] + k * (r[i + 1][2] - r[i][2]), r[i][3], False)
        return r[0][1], r[0][2], r[0][3], False


def build_profile(name, v, s):
    """Low-speed built-ins. Review them with the operator; they are examples."""
    rows = [(0.0, 0.0, 0.0, True), (1.0, 0.0, 0.0, True)]
    t = 1.0

    def add(dt, vv, ss, b=False):
        nonlocal t
        t += dt
        rows.append((t, vv, ss, b))

    if name == "steer":          # steering only, vehicle stationary (best with wheels off the ground)
        add(0.01, 0.0, 0.0)
        ramp = s / 5.0           # 5 deg/s
        add(ramp, 0.0, s)
        add(2.0, 0.0, s)
        add(2 * ramp, 0.0, -s)
        add(2.0, 0.0, -s)
        add(ramp, 0.0, 0.0)
        add(1.0, 0.0, 0.0, True)
    elif name in ("accel", "brake"):
        add(0.01, 0.0, 0.0)
        add(v / 0.2, v, 0.0)     # 0.2 m/s^2
        add(3.0 if name == "accel" else 2.0, v, 0.0)
        if name == "accel":
            add(0.01, v, 0.0, True)
            add(3.0, 0.0, 0.0, True)
        else:
            add(0.01, v, 0.0, True)
            add(3.0, 0.0, 0.0, True)
    else:
        raise SystemExit("unknown profile %r" % name)
    return KeyframeSource(rows)


def load_csv(path):
    rows = []
    with open(path, newline="", encoding="utf-8-sig") as fh:
        for r in csv.DictReader(fh):
            rows.append((float(r["t"]), float(r["speed_mps"]), float(r["steer_deg"]),
                         str(r["brake"]).strip().lower() in ("1", "true", "yes")))
    if len(rows) < 2:
        raise SystemExit("csv needs at least two rows (t,speed_mps,steer_deg,brake)")
    rows.sort(key=lambda x: x[0])
    if rows[0][0] > 0:
        rows.insert(0, (0.0, 0.0, 0.0, True))
    return KeyframeSource(rows)


class KeyReader:
    def __init__(self, scripted=None):
        self.scripted = scripted

    def __enter__(self):
        self.win = os.name == "nt"
        if self.scripted is None and not self.win:
            import termios
            import tty
            if not sys.stdin.isatty():
                raise SystemExit("keyboard mode needs an interactive terminal")
            self.fd = sys.stdin.fileno()
            self.old = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)
        return self

    def __exit__(self, *exc):
        if self.scripted is None and not self.win:
            import termios
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)

    def read(self):
        if self.scripted is not None:
            if not self.scripted:
                return []
            ch, self.scripted = self.scripted[0], self.scripted[1:]
            return [] if ch == "." else [ch]
        keys = []
        if self.win:
            import msvcrt
            while msvcrt.kbhit():
                keys.append(msvcrt.getwch())
        else:
            while select.select([sys.stdin], [], [], 0)[0]:
                b = os.read(self.fd, 1)
                if not b:
                    break
                keys.append(b.decode("latin-1"))
        return keys


class KeyboardSource:
    def __init__(self, reader, vmax, smax, hold):
        self.r, self.vmax, self.smax, self.hold = reader, vmax, smax, hold
        self.v, self.st, self.brake, self.last = 0.0, 0.0, True, 0.0

    def get(self, t):
        quit_ = False
        for k in self.r.read():
            self.last = t
            k = k.lower()
            if k == "q":
                quit_ = True
            elif k == " ":
                self.brake, self.v = True, 0.0
            elif k == "r":
                self.brake = False
            elif k == "x":
                self.v, self.st = 0.0, 0.0
            elif k == "w" and not self.brake:
                self.v = min(self.vmax, self.v + 0.1)
            elif k == "s":
                self.v = max(0.0, self.v - 0.1)
            elif k == "a":
                self.st = min(self.smax, self.st + 2.0)      # left is positive
            elif k == "d":
                self.st = max(-self.smax, self.st - 2.0)
        if t - self.last > self.hold:                       # operator let go
            self.v, self.brake = 0.0, True
        return self.v, self.st, self.brake, quit_


# --------------------------------------------------------------------------
# drive
# --------------------------------------------------------------------------
CHECKLIST = """
PRE-OPERATION CHECKLIST (Virya document) - all must be true:
  [ ] a trained operator is present, hands free, and can reach the E-stop
  [ ] E-stop is DISENGAGED, handbrake RELEASED, Auto Mode button engaged
  [ ] steering wheel re-centred
  [ ] this PC is on the wired LAN only (no Wi-Fi), ROS_DOMAIN_ID = 5
  [ ] the vehicle is on a stand (wheels off the ground) or in a clear area
  [ ] nobody is in front of or beside the vehicle
"""


def arm_gates(io, a):
    problems = []
    if os.environ.get("ROS_DOMAIN_ID") != DOMAIN:
        problems.append("ROS_DOMAIN_ID must be %s (export ROS_DOMAIN_ID=%s)" % (DOMAIN, DOMAIN))
    for n, st in wifi_interfaces():
        if st == "up":
            problems.append("Wi-Fi interface %s is up; Virya requires wired LAN only" % n)
    io.spin(3.0)
    topics = io.topics()
    for t, typ in EXPECTED.items():
        if t not in topics:
            problems.append("%s not found (is the DBW stack running?)" % t)
            continue
        if topics[t] != typ:
            problems.append("%s has type %s, document says %s" % (t, topics[t], typ))
        if not io.endpoints(t, "sub"):
            problems.append("nobody subscribes to %s" % t)
        pubs = io.endpoints(t, "pub")
        if pubs:
            problems.append("%s already has publisher(s): %s" % (t, ", ".join(p.node_name for p in pubs)))
    io.subscribe_dbw(topics)
    io.spin(2.5)
    fb = io.fb
    mt, st = fb.find("mode"), fb.find("status")
    if not mt or not st:
        problems.append("no mode/status feedback received")
    else:
        if fb.last[mt] != 1:
            problems.append("DBW is not in Auto mode (mode=%s); engage the Auto Mode button" % fb.last[mt])
        if fb.last[st] == 5:
            problems.append("DBW reports FAULT")
        say("  feedback: mode=%s status=%s" % (MODE.get(fb.last[mt], fb.last[mt]), STATUS.get(fb.last[st], fb.last[st])))
    return problems


def fmt_fb(fb):
    parts = []
    for key in FEEDBACK_HINT:
        t = fb.find(key)
        if t:
            v = fb.last[t]
            parts.append("%s=%s" % (key, ("%.2f" % v) if isinstance(v, float) else v))
    return " ".join(parts)


def cmd_drive(a):
    vmax = min(a.vmax, V_HARD)
    smax = min(a.steer_max, STEER_HARD)
    if not (0 < a.vmax <= V_HARD) or not (0 < a.steer_max <= STEER_HARD):
        raise SystemExit("--vmax must be in (0, %.2f] and --steer-max in (0, %.0f]" % (V_HARD, STEER_HARD))
    if a.max_accel <= 0 or a.max_steer_rate <= 0:
        raise SystemExit("--max-accel and --max-steer-rate must be > 0")
    speed = min(a.speed, vmax)
    steer = min(a.steer, smax)

    modes = [bool(a.profile), bool(a.csv), a.keyboard]
    if sum(modes) != 1:
        raise SystemExit("choose exactly one of --profile, --csv, --keyboard")

    ctl = Controller(vmax, smax, a.max_accel, a.max_steer_rate)
    live = a.arm
    io = DryIO()

    if live:
        if os.environ.get("ROS_DOMAIN_ID") != DOMAIN:
            say("STOP: ROS_DOMAIN_ID must be %s. Run: export ROS_DOMAIN_ID=%s" % (DOMAIN, DOMAIN))
            return 3
        try:
            io = RosIO(a.feedback_log)
        except ImportError:
            say("STOP: rclpy not available. source /opt/ros/<distro>/setup.bash first.")
            return 2
        say("== Safety gates")
        problems = arm_gates(io, a)
        if problems:
            for p in problems:
                say("  REFUSED: " + p)
            io.close()
            return 3
        say(CHECKLIST)
        say("Limits: speed <= %.2f m/s, steering <= %.1f deg, accel <= %.2f m/s^2, steer rate <= %.1f deg/s" %
            (vmax, smax, a.max_accel, a.max_steer_rate))
        if not a.yes:
            if input("Type ARM to publish to the vehicle (anything else = abort): ").strip() != "ARM":
                say("Aborted - nothing published.")
                io.close()
                return 4
    else:
        say("DRY RUN - nothing is published, no ROS2 needed. Limits: speed <= %.2f m/s, steer <= %.1f deg" % (vmax, smax))

    keys = None
    if a.keyboard:
        keys = KeyReader(a._keys)
        keys.__enter__()
        source = KeyboardSource(keys, vmax, smax, a.hold)
        say("Keys: w/s speed +-0.1, a/d steer left/right 2 deg, SPACE brake, r release brake, x zero, q quit."
            " No key for %.1f s = brake." % a.hold)
    elif a.csv:
        source = load_csv(a.csv)
    else:
        source = build_profile(a.profile, speed, steer)

    t = 0.0
    nxt_print = 0.0
    last_brake = None
    last_brake_t = -9.0
    reason = "finished"
    wall0 = time.monotonic()
    try:
        while True:
            if a.duration and t > a.duration:
                reason = "duration limit"
                break
            if a.keyboard:
                tv, ts, br, q = source.get(t)
                if q:
                    reason = "operator quit"
                    break
                done = False
            else:
                tv, ts, br, done = source.get(t)
            if done:
                break
            v, st, brake = ctl.step(DT, tv, ts, br)

            if live:
                io.spin(0.0)
                fb = io.fb
                mt, stt = fb.find("mode"), fb.find("status")
                if stt and fb.last.get(stt) == 5:
                    reason = "DBW FAULT"
                    break
                if mt and fb.last.get(mt) != 1:
                    reason = "DBW left Auto mode"
                    break
                if fb.last and min(fb.age(k) for k in fb.last) > 1.0:
                    reason = "feedback lost"
                    break
            send_brake = brake if (brake != last_brake or t - last_brake_t >= 1.0) else None
            if send_brake is not None:
                last_brake, last_brake_t = brake, t
            io.publish(True, v, st, send_brake)

            if t >= nxt_print:
                nxt_print = t + 0.5
                say("t=%6.2f  target v=%4.2f st=%6.1f brk=%d | cmd v=%4.2f st=%6.1f brake=%d%s%s" % (
                    t, tv, ts, br, v, st, brake,
                    ("  [LIVE] " + fmt_fb(io.fb)) if live else "",
                    "  (clamped)" if (tv > vmax or abs(ts) > smax) else ""))
            t += DT
            if live or not a.fast:
                target = wall0 + t
                while time.monotonic() < target:
                    time.sleep(0.002)
    except KeyboardInterrupt:
        reason = "Ctrl+C"
    finally:
        say("\nStopping (%s): brake, speed 0, steering -> 0 for %.1f s, then publishing stops so the DBW idles itself." %
            (reason, a.holdoff))
        n = int(a.holdoff * HZ)
        ctl.v = 0.0
        for i in range(n):
            ctl.st += clamp(0.0 - ctl.st, -ctl.rate * DT, ctl.rate * DT)
            try:
                io.publish(True, 0.0, ctl.st, True if i == 0 or i % int(HZ) == 0 else None)
            except Exception:
                break
            if live:
                time.sleep(DT)
        if keys:
            keys.__exit__(None, None, None)
        io.close()
    return 0


# --------------------------------------------------------------------------
def main(argv=None):
    ap = argparse.ArgumentParser(description="Standalone VIRYA skateboard DBW inspect/drive tool (ROS2).",
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)

    i = sub.add_parser("inspect", help="read-only analysis of the vehicle's ROS2 interface")
    i.add_argument("--discover", type=float, default=3.0, help="graph discovery time in s")
    i.add_argument("--watch", type=float, default=5.0, help="feedback listening time in s")
    i.add_argument("--log", help="write the feedback to this CSV")

    d = sub.add_parser("drive", help="command steering / speed / brake (dry run unless --arm)")
    d.add_argument("--profile", choices=["steer", "accel", "brake"])
    d.add_argument("--csv", help="t,speed_mps,steer_deg,brake")
    d.add_argument("--keyboard", action="store_true")
    d.add_argument("--speed", type=float, default=0.3, help="profile speed m/s (default 0.3)")
    d.add_argument("--steer", type=float, default=8.0, help="profile steering-wheel angle deg (default 8)")
    d.add_argument("--vmax", type=float, default=0.5, help="speed limit m/s (default 0.5, hard max 1.39)")
    d.add_argument("--steer-max", type=float, default=15.0, help="steering limit deg (default 15, hard max 30)")
    d.add_argument("--max-accel", type=float, default=0.3, help="m/s^2 (default 0.3)")
    d.add_argument("--max-steer-rate", type=float, default=10.0, help="deg/s (default 10)")
    d.add_argument("--hold", type=float, default=1.0, help="keyboard: s without a key before braking")
    d.add_argument("--holdoff", type=float, default=1.0, help="s of brake/zero commands at the end")
    d.add_argument("--duration", type=float, default=0.0, help="stop after this many s (0 = none)")
    d.add_argument("--feedback-log", help="write /dbw feedback to this CSV (with --arm)")
    d.add_argument("--arm", action="store_true", help="really publish to the vehicle")
    d.add_argument("--yes", action="store_true", help="skip the typed ARM (gates still apply)")
    d.add_argument("--fast", action="store_true", help="dry run without real-time pacing")
    d.add_argument("--_keys", dest="_keys", default=None, help=argparse.SUPPRESS)

    a = ap.parse_args(argv)
    return cmd_inspect(a) if a.cmd == "inspect" else cmd_drive(a)


if __name__ == "__main__":
    sys.exit(main())
