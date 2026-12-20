#!/usr/bin/env python3
"""
pathA_make_dbc.py - build and check the CAN database (DBC) for Path A, the Restbus path.

Path A sends the ASM vehicle signals to the vehicle network through ConfigurationDesk Bus Manager
(Restbus simulation of ESP, EPS, BMS and GATEWAY) on the DS6342 CAN board.  Bus Manager imports a
communication matrix; this script writes that matrix as a DBC file and checks it.

The message layout below is the PROJECT-DEFINED draft from the report (IDs 0x100, 0x200, 0x210,
0x300; cycle 10 ms and 100 ms; steering scaling 0.1 deg).  It is NOT a vehicle supplier's database.
Replace it with the real vehicle DBC/ARXML when one is available (--check FILE checks any DBC).

  python pathA_make_dbc.py                              # writes ../config/PathA_Restbus.dbc + table
  python pathA_make_dbc.py --out my.dbc --table my.csv
  python pathA_make_dbc.py --check ../config/PathA_Restbus.dbc

Needs: cantools (pip install cantools).
"""
import argparse, csv, os, sys

try:
    import cantools
    from cantools.database import Database, Message, Signal
    from cantools.database.can.node import Node
except ImportError:
    sys.exit("cantools is missing: pip install cantools")

HERE = os.path.dirname(os.path.abspath(__file__))
CFG = os.path.normpath(os.path.join(HERE, "..", "config"))

BITRATE = 500000
# name, frame id, sender, cycle ms, [ (signal, start bit, length, signed, scale, offset, min, max, unit, ASM source) ]
LAYOUT = [
    ("VCU_Cmd", 0x100, "VCU", 10, [
        ("TorqueReq", 0, 16, True, 0.1, 0, -3276.8, 3276.7, "Nm", "VCU output (real node, inspected only)"),
        ("BrakeReq", 16, 8, False, 0.5, 0, 0, 100, "%", "VCU output (real node, inspected only)"),
        ("SteerReq", 24, 16, True, 0.1, 0, -780, 780, "deg", "VCU output (real node, inspected only)"),
        ("GearReq", 40, 4, False, 1, 0, 0, 15, "", "VCU output: 0 N, 1 D, 2 R, 3 P"),
    ]),
    ("ESP_Status", 0x200, "ESP_ECU", 10, [
        ("VehSpeed", 0, 16, False, 0.01, 0, 0, 655.35, "km/h", "VehicleDynamics v_x_Vehicle_CoG[km|h]"),
        ("LongAccel", 16, 16, True, 0.01, 0, -327.68, 327.67, "m/s2", "VehicleDynamics a_x_Vehicle_CoG[m|s2]"),
        ("LatAccel", 32, 16, True, 0.01, 0, -327.68, 327.67, "m/s2", "VehicleDynamics a_y_Vehicle_CoG[m|s2]"),
        ("YawRate", 48, 16, True, 0.01, 0, -327.68, 327.67, "deg/s", "VehicleDynamics YawRate_Vehicle_CoG[deg|s]"),
    ]),
    ("EPS_Status", 0x210, "EPS_ECU", 10, [
        ("SteerAngle", 0, 16, True, 0.1, 0, -3276.8, 3276.7, "deg", "Driver Angle_SteeringWheel[deg]"),
    ]),
    ("BMS_Status", 0x300, "BMS_ECU", 100, [
        ("SOC", 0, 8, False, 0.5, 0, 0, 100, "%", "constant (no battery model in this ASM variant)"),
    ]),
]
NODES = ["VCU", "ESP_ECU", "EPS_ECU", "BMS_ECU", "GATEWAY"]


def build():
    msgs = []
    for name, fid, sender, cycle, sigs in LAYOUT:
        signals = [Signal(name=s, start=st, length=ln, byte_order="little_endian", is_signed=sg,
                          conversion=cantools.database.conversion.BaseConversion.factory(scale=sc, offset=of),
                          minimum=mn, maximum=mx, unit=u, comment=src, receivers=["VCU"] if sender != "VCU" else ["GATEWAY"])
                   for (s, st, ln, sg, sc, of, mn, mx, u, src) in sigs]
        msgs.append(Message(frame_id=fid, name=name, length=8, signals=signals, senders=[sender],
                            cycle_time=cycle, comment="Path A draft layout from the project report"))
    return Database(messages=msgs, nodes=[Node(n, comment=None) for n in NODES], version="PathA-draft-1")


def check(db, verbose=True):
    """Encode and decode test values in every message; return a list of problems."""
    problems = []
    for m in db.messages:
        vals = {}
        for s in m.signals:
            lo = s.minimum if s.minimum is not None else 0
            hi = s.maximum if s.maximum is not None else 1
            vals[s.name] = round((lo + hi) / 2.0 + (s.scale if hasattr(s, "scale") else 0), 3)
        try:
            data = m.encode(vals)
            back = m.decode(data)
            for k, v in vals.items():
                if abs(back[k] - v) > (abs(m.get_signal_by_name(k).scale) + 1e-9):
                    problems.append("%s.%s: sent %s, decoded %s" % (m.name, k, v, back[k]))
        except Exception as e:
            problems.append("%s: %s" % (m.name, e))
        if verbose:
            print("  %-11s 0x%03X  %3d ms  sender %-8s %d signals  OK" % (m.name, m.frame_id, m.cycle_time or 0,
                  ",".join(m.senders), len(m.signals)) if not any(p.startswith(m.name) for p in problems) else
                  "  %-11s problem" % m.name)
    return problems


def write_table(db, path):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["message", "id_hex", "cycle_ms", "sender", "signal", "start_bit", "length", "signed",
                    "scale", "offset", "min", "max", "unit", "ASM source / note"])
        for m in db.messages:
            for s in m.signals:
                w.writerow([m.name, "0x%03X" % m.frame_id, m.cycle_time, ",".join(m.senders), s.name, s.start,
                            s.length, s.is_signed, s.scale, s.offset, s.minimum, s.maximum, s.unit or "", s.comment or ""])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=os.path.join(CFG, "PathA_Restbus.dbc"))
    ap.add_argument("--table", default=os.path.join(CFG, "PathA_Restbus_signals.csv"))
    ap.add_argument("--check", metavar="DBC", help="only load and check an existing DBC")
    a = ap.parse_args(argv)
    if a.check:
        db = cantools.database.load_file(a.check)
        print("Checking %s: %d messages" % (a.check, len(db.messages)))
        p = check(db)
    else:
        db = build()
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        cantools.database.dump_file(db, a.out)
        db2 = cantools.database.load_file(a.out)      # re-load what was written
        print("Wrote %s (bit rate %d bit/s, %d messages)" % (a.out, BITRATE, len(db2.messages)))
        p = check(db2)
        write_table(db2, a.table)
        print("Wrote %s (signal table for Bus Manager set-up)" % a.table)
    if p:
        print("PROBLEMS:\n  " + "\n  ".join(p))
        return 1
    print("All messages encode and decode correctly.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
