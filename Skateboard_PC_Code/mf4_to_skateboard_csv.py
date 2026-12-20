#!/usr/bin/env python3
"""
mf4_to_skateboard_csv.py - turn a ControlDesk recording of a simulated test into a LOW-SPEED
replay profile for skateboard_dbw_tool.py (columns: t,speed_mps,steer_deg,brake).

Path B (the executed path): the recording comes from ControlDesk Recorder 1 on the SCALEXIO
(existing real-time application Application_001.rta, loaded by ControlDesk),
and this script prepares an OPEN-LOOP REPLAY of the recorded driver commands on the vehicle.
It is an offline data link (not MIL, not HIL): it does not control the vehicle in real time.
Path A (CAN through Bus Manager and Restbus) is blocked by the expired Bus Manager licence.  It only reads your MF4/CSV and writes a CSV.  It never touches dSPACE or the vehicle.

  python mf4_to_skateboard_csv.py TC01_steering.mf4 --out TC01_skateboard.csv
  python mf4_to_skateboard_csv.py TC03_braking.mf4  --out TC03_skateboard.csv --max-speed 0.5

What it does (all shown in the printed summary):
  * speed   : vehicle speed [km/h] -> m/s, then scaled DOWN (never up) so the peak is <= --max-speed
              (default 0.5 m/s; the vehicle limit is 1.39 m/s). The shape of the profile is kept.
  * steering: steering-wheel angle [deg] x --steer-sign, scaled down if the peak exceeds --max-steer
              (default 15 deg; the vehicle limit is 30 deg).  cmd_steer is the steering-WHEEL angle.
  * brake   : True while the brake pedal is above --brake-pct (default 5 %) or the target speed is
              ~0 (the vehicle is held), False otherwise.
  * 10 Hz by default, starting at t = 0.
Needs dspace_test_plots.py in the same folder (it reuses its signal-name matching) and, for MF4,
asammdf.  If a signal is not found use --list and --map exactly as in dspace_test_plots.py.

Then, on the skateboard PC, ALWAYS dry-run first:
  python3 skateboard_dbw_tool.py drive --csv TC01_skateboard.csv --fast
Armed runs need an operator, E-stop, handbrake released and the wheels off the ground.
The steering sign convention (left positive on the vehicle) is NOT verified against ASM:
check it in the dry-run output and use --steer-sign -1 if it is reversed.
"""
import argparse
import csv
import json
import os
import sys

import numpy as np

try:
    import dspace_test_plots as dtp
except ImportError:
    sys.exit("dspace_test_plots.py must be in the same folder as this script")

VEHICLE_MAX_SPEED = 1.39
VEHICLE_MAX_STEER = 30.0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording", help=".mf4 or .csv recording of one test")
    ap.add_argument("--out", help="output CSV (default: <recording>_skateboard.csv)")
    ap.add_argument("--map", help="JSON map of exact channel names (as for dspace_test_plots.py)")
    ap.add_argument("--max-speed", type=float, default=0.5, help="peak speed in m/s after scaling (default 0.5)")
    ap.add_argument("--max-steer", type=float, default=15.0, help="peak steering-wheel angle in deg (default 15)")
    ap.add_argument("--steer-sign", type=float, default=1.0, choices=[-1.0, 1.0],
                    help="use -1 if the simulated steering sign is opposite to the vehicle's (left positive)")
    ap.add_argument("--brake-pct", type=float, default=5.0, help="brake pedal threshold in %% (default 5)")
    ap.add_argument("--rate", type=float, default=10.0, help="output rate in Hz (default 10)")
    ap.add_argument("--duration", type=float, help="cut the profile at this time in s (default: whole recording)")
    a = ap.parse_args(argv)

    if not (0 < a.max_speed <= VEHICLE_MAX_SPEED):
        sys.exit("--max-speed must be in (0, %.2f] m/s" % VEHICLE_MAX_SPEED)
    if not (0 < a.max_steer <= VEHICLE_MAX_STEER):
        sys.exit("--max-steer must be in (0, %.0f] deg" % VEHICLE_MAX_STEER)
    if not os.path.isfile(a.recording):
        sys.exit("file not found: " + a.recording)
    overrides = {}
    if a.map:
        with open(a.map, encoding="utf-8") as fh:
            overrides = json.load(fh)

    src = dtp.open_source(a.recording)
    try:
        mapping, notes = dtp.resolve(src, overrides)
        sig = dtp.load_roles(src, mapping)
    finally:
        src.close()
    for n in notes:
        print("note:", n)
    if "speed_kmh" in sig:
        ts, vs = sig["speed_kmh"]
        speed_source = "vehicle speed (v_x_Vehicle_CoG)"
    elif "speed_ref_kmh" in sig:
        ts, vs = sig["speed_ref_kmh"]
        speed_source = "reference speed (v_x_Ref), the driver's speed command"
        print("note: vehicle speed is not in this recording; using the reference speed v_x_Ref instead")
    else:
        sys.exit("no speed signal (v_x_Vehicle_CoG or v_x_Ref) found: run dspace_test_plots.py --list FILE and use --map")
    t_end = ts[-1] if a.duration is None else min(a.duration, ts[-1])
    t = np.arange(0.0, t_end + 1e-9, 1.0 / a.rate)
    v = np.clip(np.interp(t, ts, vs) / 3.6, 0.0, None)            # m/s, no reverse
    v_peak = float(v.max())
    speed_scale = min(1.0, a.max_speed / v_peak) if v_peak > 0 else 1.0
    v = v * speed_scale

    if "steer_deg" in sig:
        st = np.interp(t, *sig["steer_deg"]) * a.steer_sign
        st_peak = float(np.abs(st).max())
        steer_scale = min(1.0, a.max_steer / st_peak) if st_peak > 0 else 1.0
        st = st * steer_scale
    else:
        st, st_peak, steer_scale = np.zeros_like(t), 0.0, 1.0
        print("note: steering angle not found, steering set to 0")

    if "brake_pedal" in sig:
        brake = np.interp(t, *sig["brake_pedal"]) > a.brake_pct
    else:
        brake = np.zeros_like(t, dtype=bool)
        print("note: brake pedal not found, brake derived from the speed only")
    brake = brake | (v < 0.02)

    out = a.out or os.path.splitext(a.recording)[0] + "_skateboard.csv"
    with open(out, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["t", "speed_mps", "steer_deg", "brake"])
        for i in range(len(t)):
            w.writerow(["%.3f" % t[i], "%.4f" % v[i], "%.3f" % st[i], int(brake[i])])

    print("\nWrote %s  (%d rows, %.1f s at %.0f Hz)" % (out, len(t), t[-1], a.rate))
    print("  source  : speed from the " + speed_source)
    print("  speed   : peak %.2f km/h = %.2f m/s in the recording; scale %.3f -> peak %.3f m/s"
          % (v_peak * 3.6, v_peak, speed_scale, float(v.max())))
    print("  steering: peak %.2f deg in the recording; scale %.3f -> peak %.2f deg (sign %+d)"
          % (st_peak, steer_scale, float(np.abs(st).max()), int(a.steer_sign)))
    print("  brake   : True for %.0f%% of the profile" % (100.0 * brake.mean()))
    print("\nNext, on the skateboard PC (dry run first):\n  python3 skateboard_dbw_tool.py drive --csv %s --fast" % os.path.basename(out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
