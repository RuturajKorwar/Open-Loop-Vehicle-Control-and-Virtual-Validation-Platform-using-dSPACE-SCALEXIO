#!/usr/bin/env python3
"""
pathA_conditioning_reference.py - reference implementation of the Path A signal conditioning.

Path A drives the VCU's analog and digital inputs from the ASM model through the DS6101.  The model
signals (pedal %, selector lever, brake pressure in bar) are converted into the voltages and switch
levels the VCU expects.  This script is the reference for that conversion: the Simulink subsystem
HIL_Conditioning (built by pathA_build_conditioning.m) must give the same numbers.

  python pathA_conditioning_reference.py                      # prints the scaling table
  python pathA_conditioning_reference.py --vectors ../config/conditioning_test_vectors.csv
  python pathA_conditioning_reference.py --check measured.csv # compare a ControlDesk CSV export

Scaling (from the project report; NOT verified against a VCU datasheet - check before wiring):
  APP1_V      = 0.5 + 0.04 * Pos_AccPedal[%]          0.5 .. 4.5 V
  APP2_V      = APP1_V / 2                             0.25 .. 2.25 V (redundant track)
  BRK_SW      = 1 above 5 % brake pedal, back to 0 below 3 % (hysteresis)
  GEAR_D      = 1 when SelectorLever == 1  (D)
  GEAR_R      = 1 when SelectorLever == -1 (R)
  BRK_PRESS_V = 0.5 + 0.04 * p_FL_Brake[bar]           0.5 .. 4.5 V for 0 .. 100 bar
All voltages are clipped to 0 .. 5 V.
"""
import argparse, csv, sys

BRK_ON, BRK_OFF = 5.0, 3.0
TOL_V = 0.02


def clip(v, lo=0.0, hi=5.0):
    return max(lo, min(hi, v))


class Conditioner:
    def __init__(self):
        self.brk_sw = 0

    def step(self, acc_pct, brake_pct, selector, p_bar):
        app1 = clip(0.5 + 0.04 * max(0.0, min(100.0, acc_pct)))
        app2 = app1 / 2.0
        if brake_pct > BRK_ON:
            self.brk_sw = 1
        elif brake_pct < BRK_OFF:
            self.brk_sw = 0
        gear_d = 1 if round(selector) == 1 else 0
        gear_r = 1 if round(selector) == -1 else 0
        brk_v = clip(0.5 + 0.04 * max(0.0, min(100.0, p_bar)))
        return dict(APP1_V=app1, APP2_V=app2, BRK_SW=self.brk_sw, GEAR_D=gear_d, GEAR_R=gear_r, BRK_PRESS_V=brk_v)


VECTORS = [  # t, acc %, brake %, selector, p bar
    (0.0, 0, 0, 0, 0), (1.0, 25, 0, 1, 0), (2.0, 50, 0, 1, 0), (3.0, 75, 0, 1, 0), (4.0, 100, 0, 1, 0),
    (5.0, 0, 4, 1, 10), (6.0, 0, 6, 1, 25), (7.0, 0, 4, 1, 25), (8.0, 0, 2, 1, 5), (9.0, 0, 50, 1, 50),
    (10.0, 0, 100, 1, 100), (11.0, 0, 0, -1, 0), (12.0, 0, 0, -2, 0), (13.0, 120, 0, 1, 130),
]


def table():
    c = Conditioner()
    print("%6s %6s %7s %5s %7s | %6s %6s %3s %3s %3s %6s" % ("t", "acc%", "brake%", "sel", "p[bar]",
          "APP1", "APP2", "SW", "D", "R", "BRK_V"))
    rows = []
    for t, a, b, s, p in VECTORS:
        o = c.step(a, b, s, p)
        rows.append((t, a, b, s, p, o))
        print("%6.1f %6.0f %7.0f %5.0f %7.0f | %6.2f %6.3f %3d %3d %3d %6.2f" % (t, a, b, s, p, o["APP1_V"],
              o["APP2_V"], o["BRK_SW"], o["GEAR_D"], o["GEAR_R"], o["BRK_PRESS_V"]))
    return rows


def write_vectors(path):
    rows = table()
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t", "Pos_AccPedal", "Pos_BrakePedal", "SelectorLever", "p_FL_Brake",
                    "APP1_V", "APP2_V", "BRK_SW", "GEAR_D", "GEAR_R", "BRK_PRESS_V"])
        for t, a, b, s, p, o in rows:
            w.writerow([t, a, b, s, p, "%.4f" % o["APP1_V"], "%.4f" % o["APP2_V"], o["BRK_SW"], o["GEAR_D"],
                        o["GEAR_R"], "%.4f" % o["BRK_PRESS_V"]])
    print("Wrote", path)


def check(path):
    """Compare a CSV with input and output columns (same names as the vectors file) against the reference."""
    c, bad, n = Conditioner(), 0, 0
    with open(path, newline="", encoding="utf-8-sig") as f:
        for r in csv.DictReader(f):
            o = c.step(float(r["Pos_AccPedal"]), float(r["Pos_BrakePedal"]), float(r["SelectorLever"]), float(r["p_FL_Brake"]))
            n += 1
            for k, ref in o.items():
                if k in r and r[k] != "":
                    tol = TOL_V if k.endswith("_V") else 0
                    if abs(float(r[k]) - ref) > tol:
                        bad += 1
                        if bad <= 15:
                            print("  row %d %s: measured %s, expected %.3f" % (n, k, r[k], ref))
    print("%d rows, %d mismatches -> %s" % (n, bad, "PASS" if bad == 0 else "CHECK"))
    return 0 if bad == 0 else 1


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--vectors", help="write the test vectors with expected outputs to this CSV")
    ap.add_argument("--check", help="compare a measured CSV against the reference")
    a = ap.parse_args(argv)
    if a.check:
        return check(a.check)
    if a.vectors:
        write_vectors(a.vectors)
    else:
        table()
    return 0


if __name__ == "__main__":
    sys.exit(main())
