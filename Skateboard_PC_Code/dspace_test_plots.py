#!/usr/bin/env python3
"""
dspace_test_plots.py - plots and checks the three ASM test runs recorded in ControlDesk.

Input : the MF4 (or CSV) files recorded by ControlDesk Recorder 1 for
        TC01 steering, TC02 acceleration, TC03 braking.
Output: one PNG per test, summary.csv and summary.md in --out.
It only reads your recordings. It never touches dSPACE software or hardware.

  1. See what the recording contains and how the script maps it:
       python dspace_test_plots.py --list TC01.mf4
  2. Plot and check one or all tests:
       python dspace_test_plots.py --tc1 TC01.mf4 --tc2 TC02.mf4 --tc3 TC03.mf4 --out results

Signals are found by name (normalised, so "v_x_Vehicle_CoG[km|h]" and a ControlDesk
path ending in it both match). If a signal is ambiguous or missing, give the exact
channel in a JSON map:  --map signals.json
   {"speed_kmh": "Model Root/.../v_x_Vehicle_CoG[km|h]",
    "speed_ref_kmh": {"name": "...v_Vehicle_Ref_Maneuver[m|s]", "scale": 3.6}}
Roles: speed_kmh speed_ref_kmh steer_deg yaw_rate_degs a_y a_x acc_pedal
       brake_pedal brake_pressure

The PASS/CHECK verdicts compare the recording with the documented scenario profiles
(report tables 3.3-3.5). They are indicative checks, NOT formal acceptance limits.
"""
import argparse
import csv
import json
import os
import re
import sys
from datetime import datetime

import numpy as np

# role -> (normalised name patterns in order of preference, plot label)
ROLES = {
    "speed_kmh":      (["vxvehiclecog"], "Vehicle speed [km/h]"),
    "speed_ref_kmh":  (["vvehiclerefmaneuver", "vxref"], "Reference speed [km/h]"),
    "steer_deg":      (["anglesteeringwheel"], "Steering wheel angle [deg]"),
    "yaw_rate_degs":  (["yawratevehiclecog"], "Yaw rate [deg/s]"),
    "a_y":            (["ayvehiclecog"], "Lateral acceleration [m/s2]"),
    "a_x":            (["axvehiclecog"], "Longitudinal acceleration [m/s2]"),
    "acc_pedal":      (["posaccpedal"], "Accelerator pedal [%]"),
    "brake_pedal":    (["posbrakepedal"], "Brake pedal [%]"),
    "brake_pressure": (["pflbrake", "pbrake"], "Brake pressure FL [bar]"),
}

TESTS = {
    "TC01": dict(title="TC01 Steering", scenario="Video_traffic_Scenario", road="HandlingTrack_11.rd"),
    "TC02": dict(title="TC02 Acceleration", scenario="Scenario_for_Acceleration", road="Road_for_Accln_&_Brake.rd"),
    "TC03": dict(title="TC03 Braking", scenario="Scenario_for_brake", road="Road_for_Accln_&_Brake.rd"),
}


def norm(s):
    return re.sub(r"[^a-z0-9]", "", s.lower())


def unit_of(name):
    m = re.findall(r"\[([^\]]+)\]", name)
    return m[-1].replace("|", "/") if m else ""


# --------------------------------------------------------------------------
# readers
# --------------------------------------------------------------------------
class Mf4Source:
    def __init__(self, path):
        try:
            from asammdf import MDF
        except ImportError:
            sys.exit("asammdf is required for MF4 files:  pip install asammdf")
        self.mdf = MDF(path)
        self._names = sorted(n for n in self.mdf.channels_db.keys())

    def names(self):
        return self._names

    def get(self, name):
        sig = self.mdf.get(name)
        y = np.asarray(sig.samples)
        if y.dtype.names or y.dtype.kind not in "iuf b".replace(" ", ""):
            return None
        return np.asarray(sig.timestamps, float), y.astype(float)

    def close(self):
        self.mdf.close()


class CsvSource:
    """First column = time in s, other columns = signals."""

    def __init__(self, path):
        with open(path, newline="", encoding="utf-8-sig") as fh:
            rows = list(csv.reader(fh))
        self.head = rows[0]
        data = []
        for r in rows[1:]:
            try:
                data.append([float(x) for x in r])
            except ValueError:
                continue
        self.data = np.array(data, float)

    def names(self):
        return self.head[1:]

    def get(self, name):
        i = self.head.index(name)
        return self.data[:, 0], self.data[:, i]

    def close(self):
        pass


def open_source(path):
    ext = os.path.splitext(path)[1].lower()
    if ext in (".mf4", ".mdf", ".dat"):
        return Mf4Source(path)
    if ext == ".csv":
        return CsvSource(path)
    sys.exit("unsupported file type %s (use .mf4 or .csv)" % ext)


# --------------------------------------------------------------------------
# name resolution
# --------------------------------------------------------------------------
def resolve(src, overrides):
    """role -> dict(name, scale) or None; also returns notes about ambiguity."""
    out, notes = {}, []
    names = src.names()
    nn = [(n, norm(n)) for n in names]
    for role, (pats, _label) in ROLES.items():
        ov = overrides.get(role)
        if ov:
            name = ov["name"] if isinstance(ov, dict) else ov
            scale = ov.get("scale", 1.0) if isinstance(ov, dict) else 1.0
            if name in names:
                out[role] = dict(name=name, scale=scale)
            else:
                out[role] = None
                notes.append("%s: mapped channel %r not found in the file" % (role, name))
            continue
        pick = None
        for pat in pats:
            cands = [n for n, k in nn if pat in k]
            if cands:
                cands.sort(key=lambda n: (len(n), n))
                pick = dict(name=cands[0], scale=1.0, pat=pat)
                if len(cands) > 1:
                    notes.append("%s: %d matches, using %r (others: %s)" %
                                 (role, len(cands), cands[0], ", ".join(cands[1:4])))
                break
        out[role] = pick
    # unit handling for the reference speed (the model has m/s and km/h versions)
    r = out.get("speed_ref_kmh")
    if r and "scale" in r and r["scale"] == 1.0 and unit_of(r["name"]) in ("m/s", "ms"):
        r["scale"] = 3.6
        notes.append("speed_ref_kmh: channel is in m/s, converted with x3.6")
    return out, notes


def load_roles(src, mapping):
    sig = {}
    for role, m in mapping.items():
        if not m:
            continue
        got = src.get(m["name"])
        if got is None:
            continue
        t, y = got
        if len(t) < 2:
            continue
        sig[role] = (np.asarray(t, float), np.asarray(y, float) * m["scale"])
    # common time zero: the first sample of the vehicle speed (or of anything)
    base = sig.get("speed_kmh") or next(iter(sig.values()), None)
    if base is not None:
        t0 = base[0][0]
        sig = {k: (t - t0, y) for k, (t, y) in sig.items()}
    return sig


# --------------------------------------------------------------------------
# helpers for metrics
# --------------------------------------------------------------------------
def at(sig, role, t):
    s = sig.get(role)
    return None if s is None else np.interp(t, s[0], s[1])


def window(sig, role, a, b):
    s = sig.get(role)
    if s is None:
        return None
    m = (s[0] >= a) & (s[0] <= b)
    return s[1][m] if m.any() else None


def signed_peak(y):
    return float(y[np.argmax(np.abs(y))])


def first_time(t, cond):
    idx = np.nonzero(cond)[0]
    return float(t[idx[0]]) if len(idx) else None


class Report:
    def __init__(self):
        self.rows = []

    def add(self, test, metric, value, unit="", verdict="INFO", note=""):
        if isinstance(value, float):
            value = round(value, 3)
        self.rows.append((test, metric, "" if value is None else value, unit, verdict, note))


# --------------------------------------------------------------------------
# per-test analysis + plot
# --------------------------------------------------------------------------
def analyse(tc, sig, rep, tol):
    n = tc
    if "speed_kmh" in sig:
        t, v = sig["speed_kmh"]
        rep.add(n, "recording length", float(t[-1] - t[0]), "s", "PASS" if 55 <= t[-1] - t[0] <= 65 else "CHECK",
                "scenario is 60 s")
        rep.add(n, "max speed", float(v.max()), "km/h")

    if tc == "TC01":
        for k, (a, b, exp) in enumerate([(10, 15, 5.0), (30, 35, -5.0)], 1):
            st = window(sig, "steer_deg", a, b)
            yr = window(sig, "yaw_rate_degs", a, b + 5)
            if st is not None:
                p = signed_peak(st)
                rep.add(n, "pulse %d steering peak" % k, p, "deg", "PASS" if abs(p - exp) <= 0.5 else "CHECK",
                        "documented %+g deg in %d-%d s" % (exp, a, b))
            if yr is not None and st is not None:
                y = signed_peak(yr)
                rep.add(n, "pulse %d yaw-rate peak" % k, y, "deg/s")
                ok = np.sign(y) == np.sign(signed_peak(st)) and abs(y) > 1e-3
                rep.add(n, "pulse %d yaw sign vs steering" % k, "same" if ok else "opposite", "",
                        "PASS" if ok else "CHECK", "positive steering should give positive yaw rate (left turn)")
            ay = window(sig, "a_y", a, b + 5)
            if ay is not None:
                rep.add(n, "pulse %d lateral accel peak" % k, signed_peak(ay), "m/s2")
    elif tc == "TC02":
        if "speed_kmh" in sig:
            t, v = sig["speed_kmh"]
            t60 = first_time(t, v >= 59.0)
            rep.add(n, "time to reach 59 km/h", t60, "s",
                    "PASS" if t60 is not None and abs(t60 - 51.0) <= 5 else "CHECK",
                    "report: final 60 km/h step at about 51 s (+-5 s indicative)")
            if "speed_ref_kmh" in sig:
                ref = np.interp(t, *sig["speed_ref_kmh"])
                e = v - ref
                rep.add(n, "speed error RMS", float(np.sqrt(np.mean(e ** 2))), "km/h")
                rep.add(n, "speed error max |e|", float(np.max(np.abs(e))), "km/h")
        if "a_x" in sig:
            rep.add(n, "peak longitudinal accel", float(sig["a_x"][1].max()), "m/s2")
        if "acc_pedal" in sig:
            rep.add(n, "peak accelerator pedal", float(sig["acc_pedal"][1].max()), "%")
    elif tc == "TC03":
        if "speed_kmh" in sig:
            t, v = sig["speed_kmh"]
            rep.add(n, "speed at 15 s", float(np.interp(15.0, t, v)), "km/h",
                    "PASS" if abs(np.interp(15.0, t, v) - 60) <= 3 else "CHECK", "reference holds 60 km/h from 10 to 20 s")
            ts = first_time(t, (t > 20) & (v < 0.5))
            rep.add(n, "time to stop (<0.5 km/h)", ts, "s",
                    "PASS" if ts is not None and abs(ts - 41.0) <= tol else "CHECK",
                    "report: 0 km/h at about 41 s (+-%g s indicative)" % tol)
            m = (t > 20) & (t < (ts if ts else t[-1]))
            if m.sum() > 5:
                dv = np.gradient(v[m] / 3.6, t[m])
                rep.add(n, "peak deceleration (from speed)", float(-dv.min()), "m/s2")
        if "brake_pressure" in sig:
            rep.add(n, "max brake pressure FL", float(sig["brake_pressure"][1].max()), "bar")
        if "brake_pedal" in sig:
            rep.add(n, "max brake pedal", float(sig["brake_pedal"][1].max()), "%")


PANELS = {
    "TC01": [["steer_deg"], ["yaw_rate_degs"], ["a_y"], ["speed_kmh"]],
    "TC02": [["speed_kmh", "speed_ref_kmh"], ["acc_pedal"], ["a_x"]],
    "TC03": [["speed_kmh", "speed_ref_kmh"], ["brake_pedal"], ["brake_pressure"], ["a_x"]],
}


def plot(tc, sig, path, srcname):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    panels = PANELS[tc]
    fig, axes = plt.subplots(len(panels), 1, figsize=(10, 2.5 * len(panels) + 1), sharex=True)
    axes = np.atleast_1d(axes)
    for ax, roles in zip(axes, panels):
        for r in roles:
            if r in sig:
                ax.plot(sig[r][0], sig[r][1], lw=1.2, label=ROLES[r][1])
        if not ax.lines:
            ax.text(0.5, 0.5, "signal not found: " + ", ".join(roles), transform=ax.transAxes,
                    ha="center", va="center", color="firebrick")
        else:
            ax.legend(loc="upper right", fontsize=8)
        ax.grid(alpha=0.3)
    if tc == "TC01":
        for ax in axes:
            for a, b in ((10, 15), (30, 35)):
                ax.axvspan(a, b, color="orange", alpha=0.12)
    axes[-1].set_xlabel("time [s]")
    info = TESTS[tc]
    fig.suptitle("%s  |  %s  |  %s\nsource: %s" % (info["title"], info["scenario"], info["road"], srcname), fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(path, dpi=150)
    plt.close(fig)


# --------------------------------------------------------------------------
def main(argv=None):
    ap = argparse.ArgumentParser(description="Plot and check the three ASM test recordings.")
    ap.add_argument("--tc1", help="TC01 steering recording (.mf4/.csv)")
    ap.add_argument("--tc2", help="TC02 acceleration recording")
    ap.add_argument("--tc3", help="TC03 braking recording")
    ap.add_argument("--list", metavar="FILE", help="list channels and the automatic signal mapping, then exit")
    ap.add_argument("--map", help="JSON file with exact channel names per role")
    ap.add_argument("--out", default="results")
    ap.add_argument("--tol-stop", type=float, default=3.0, help="TC03 stop-time tolerance in s (default 3)")
    a = ap.parse_args(argv)

    overrides = {}
    if a.map:
        with open(a.map, encoding="utf-8") as fh:
            overrides = json.load(fh)

    if a.list:
        src = open_source(a.list)
        mapping, notes = resolve(src, overrides)
        print("%d channels in %s" % (len(src.names()), a.list))
        print("\nAutomatic signal mapping:")
        for role, m in mapping.items():
            print("  %-15s -> %s" % (role, (m["name"] + ("  (x%g)" % m["scale"] if m["scale"] != 1 else "")) if m else "NOT FOUND"))
        for n in notes:
            print("  note:", n)
        sig = load_roles(src, mapping)
        if sig:
            print("\nContents (time zero = first sample):")
            for role, (t, y) in sig.items():
                print("  %-15s duration %.1f s  min %.3f  max %.3f  samples %d" % (role, t[-1] - t[0], y.min(), y.max(), len(y)))
            hint = []
            if "steer_deg" in sig and np.abs(sig["steer_deg"][1]).max() > 1.0:
                hint.append("TC01 steering (steering angle moves)")
            if "acc_pedal" in sig and sig["acc_pedal"][1].max() > 5.0:
                hint.append("TC02 acceleration (accelerator pedal used)")
            if "brake_pedal" in sig and sig["brake_pedal"][1].max() > 5.0:
                hint.append("TC03 braking (brake pedal above 5 %)")
            print("  looks like: " + ("; ".join(hint) if hint else "no clear test pattern (check the plots)"))
        missing = [r for r, m in mapping.items() if not m and r != "speed_ref_kmh"]
        if missing:
            print("\nNot recorded in this file: " + ", ".join(missing) +
                  "\n  -> add these variables to Recorder 1 in ControlDesk and record again if the plots need them.")
        print("\nAll channels (first 400):")
        for n in src.names()[:400]:
            print("  ", n)
        src.close()
        return 0

    runs = [(k, p) for k, p in (("TC01", a.tc1), ("TC02", a.tc2), ("TC03", a.tc3)) if p]
    if not runs:
        ap.error("give at least one of --tc1/--tc2/--tc3 (or --list FILE)")
    os.makedirs(a.out, exist_ok=True)
    rep = Report()
    code = 0
    for tc, path in runs:
        if not os.path.isfile(path):
            print("%s: file not found: %s" % (tc, path))
            code = 1
            continue
        src = open_source(path)
        mapping, notes = resolve(src, overrides)
        sig = load_roles(src, mapping)
        src.close()
        print("== %s  (%s)" % (tc, os.path.basename(path)))
        needed = [r for panel in PANELS[tc] for r in panel]
        for role in needed:
            m = mapping.get(role)
            print("   %-15s %s" % (role, m["name"] if m and role in sig else "NOT FOUND"))
            if not m or role not in sig:
                if role == "speed_ref_kmh":      # optional comparison signal
                    continue
                rep.add(tc, "signal missing: " + role, "", "", "CHECK", "give it with --map if it is in the file")
        for n in notes:
            print("   note:", n)
        if not sig:
            print("   no usable signals - nothing to plot (use --list to see the channel names)")
            code = 1
            continue
        analyse(tc, sig, rep, a.tol_stop)
        png = os.path.join(a.out, "%s_%s.png" % (tc, TESTS[tc]["title"].split()[1].lower()))
        plot(tc, sig, png, os.path.basename(path))
        print("   plot:", png)

    stamp = datetime.now().strftime("%Y-%m-%d %H:%M")
    with open(os.path.join(a.out, "summary.csv"), "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["test", "metric", "value", "unit", "verdict", "note"])
        w.writerows(rep.rows)
    with open(os.path.join(a.out, "summary.md"), "w", encoding="utf-8") as fh:
        fh.write("# Test summary (%s)\n\nIndicative checks against the documented scenario profiles, "
                 "not formal acceptance limits.\n\n| test | metric | value | unit | verdict | note |\n|---|---|---|---|---|---|\n" % stamp)
        for r in rep.rows:
            fh.write("| " + " | ".join(str(x) for x in r) + " |\n")
    print("\nSummary:")
    for r in rep.rows:
        print("  %-5s %-36s %-10s %-6s %-6s" % (r[0], r[1], r[2], r[3], r[4]))
    print("\nWrote", os.path.join(a.out, "summary.csv"), "and summary.md")
    return code


if __name__ == "__main__":
    sys.exit(main())
