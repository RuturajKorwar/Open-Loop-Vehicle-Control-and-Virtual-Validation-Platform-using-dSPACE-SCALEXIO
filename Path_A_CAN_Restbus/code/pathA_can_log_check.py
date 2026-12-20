#!/usr/bin/env python3
"""
pathA_can_log_check.py - check a CAN bus log from the Path A Restbus against the DBC.

After Path A runs, record the vehicle bus with any CAN tool (Bus Manager monitoring export, a Vector
.asc file, Linux candump, or a CSV with time,id,data).  This script decodes every frame with the DBC
and checks, per message: that it is present, that its cycle time matches the DBC (10 ms / 100 ms,
default tolerance 20 %), and the decoded value range of each signal.

  python pathA_can_log_check.py LOG [--dbc ../config/PathA_Restbus.dbc] [--tol 0.2] [--csv out.csv]

Supported log formats (detected automatically):
  candump  : (1700000000.123456) can0 200#0011223344556677
  Vector ASC: 0.010000 1  200             Rx   d 8 00 11 22 33 44 55 66 77
  CSV      : time,id,data      e.g. 0.010,0x200,0011223344556677
Needs: cantools.
"""
import argparse, csv, os, re, sys
from collections import defaultdict

try:
    import cantools
except ImportError:
    sys.exit("cantools is missing: pip install cantools")

HERE = os.path.dirname(os.path.abspath(__file__))
DEF_DBC = os.path.normpath(os.path.join(HERE, "..", "config", "PathA_Restbus.dbc"))
RE_CANDUMP = re.compile(r"^\((\d+\.\d+)\)\s+\S+\s+([0-9A-Fa-f]+)#([0-9A-Fa-f]*)")
RE_ASC = re.compile(r"^\s*(\d+\.\d+)\s+\d+\s+([0-9A-Fa-f]+)x?\s+(Rx|Tx)\s+d\s+(\d+)\s+((?:[0-9A-Fa-f]{2}\s*)*)")


def read_frames(path):
    frames = []
    with open(path, encoding="utf-8", errors="replace") as f:
        first = f.read(4096)
        f.seek(0)
        if "," in first.splitlines()[0] and "time" in first.splitlines()[0].lower():
            for r in csv.DictReader(f):
                fid = int(str(r["id"]), 0) if str(r["id"]).lower().startswith("0x") else int(r["id"], 16)
                frames.append((float(r["time"]), fid, bytes.fromhex(r["data"].replace(" ", ""))))
            return frames
        for line in f:
            m = RE_CANDUMP.match(line)
            if m:
                frames.append((float(m.group(1)), int(m.group(2), 16), bytes.fromhex(m.group(3))))
                continue
            m = RE_ASC.match(line)
            if m:
                n = int(m.group(4))
                data = bytes.fromhex("".join(m.group(5).split())[: 2 * n])
                frames.append((float(m.group(1)), int(m.group(2), 16), data))
    return frames


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("--dbc", default=DEF_DBC)
    ap.add_argument("--tol", type=float, default=0.2, help="allowed relative cycle-time deviation (default 0.2)")
    ap.add_argument("--csv", help="write the per-message summary to this CSV")
    ap.add_argument("--optional", default="VCU_Cmd",
                    help="comma list of messages that may be absent (default VCU_Cmd: sent by the real VCU)")
    a = ap.parse_args(argv)
    if not os.path.isfile(a.log):
        sys.exit("log not found: " + a.log)
    db = cantools.database.load_file(a.dbc)
    frames = read_frames(a.log)
    if not frames:
        sys.exit("no CAN frames recognised in " + a.log)
    frames.sort()
    t0 = frames[0][0]
    times, vals, unknown, errors = defaultdict(list), defaultdict(lambda: defaultdict(list)), defaultdict(int), 0
    for t, fid, data in frames:
        try:
            m = db.get_message_by_frame_id(fid)
        except KeyError:
            unknown[fid] += 1
            continue
        times[m.name].append(t - t0)
        try:
            for k, v in m.decode(data, decode_choices=False).items():
                vals[m.name][k].append(float(v))
        except Exception:
            errors += 1
    print("Log %s: %d frames over %.2f s; DBC %s" % (a.log, len(frames), frames[-1][0] - t0, os.path.basename(a.dbc)))
    fail, rows = 0, []
    for m in db.messages:
        ts = times.get(m.name, [])
        nominal = (m.cycle_time or 0) / 1000.0
        if not ts:
            if m.name in [x.strip() for x in a.optional.split(",") if x.strip()]:
                print("  INFO %-11s 0x%03X  not present (optional: sent by the real VCU)" % (m.name, m.frame_id))
                rows.append([m.name, "0x%03X" % m.frame_id, 0, nominal, "", "", "INFO absent"])
                continue
            print("  FAIL %-11s 0x%03X  not present on the bus" % (m.name, m.frame_id))
            fail += 1
            rows.append([m.name, "0x%03X" % m.frame_id, 0, nominal, "", "", "FAIL missing"])
            continue
        d = [b - a_ for a_, b in zip(ts, ts[1:])] or [0.0]
        mean, worst = sum(d) / len(d), max(d)
        ok = nominal == 0 or (abs(mean - nominal) <= a.tol * nominal and worst <= nominal * (1 + 3 * a.tol))
        fail += 0 if ok else 1
        verdict = "PASS" if ok else "FAIL cycle"
        print("  %-4s %-11s 0x%03X  %5d frames  cycle mean %.1f ms (nominal %.0f), worst %.1f ms"
              % ("PASS" if ok else "FAIL", m.name, m.frame_id, len(ts), mean * 1000, nominal * 1000, worst * 1000))
        for s, v in vals[m.name].items():
            print("         %-12s min %10.3f  max %10.3f %s" % (s, min(v), max(v), m.get_signal_by_name(s).unit or ""))
        rows.append([m.name, "0x%03X" % m.frame_id, len(ts), nominal, round(mean, 5), round(worst, 5), verdict])
    for fid, n in unknown.items():
        print("  INFO unknown id 0x%03X: %d frames (not in the DBC)" % (fid, n))
    if errors:
        print("  WARN %d frames could not be decoded (length or layout mismatch)" % errors)
    if a.csv:
        with open(a.csv, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["message", "id", "frames", "nominal_s", "mean_s", "worst_s", "verdict"])
            w.writerows(rows)
        print("Wrote", a.csv)
    print("Result: %s" % ("PASS" if fail == 0 else "%d message(s) FAIL" % fail))
    return 0 if fail == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
