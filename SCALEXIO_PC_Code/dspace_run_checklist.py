#!/usr/bin/env python3
"""
dspace_run_checklist.py - guided run sheet for the three ASM tests (ModelDesk + ControlDesk).
Path B (executed path): ControlDesk loads the existing Application_001.rta + .sdf from its
experiment folder at Go Online (no ConfigurationDesk build in the run); no CAN/Bus Manager mapping is used.  ModelDesk plotting and the ControlDesk
recording run at the same time.

It does NOT control dSPACE.  It prints the exact click sequence for each test, waits for you
to confirm every step, and writes a time-stamped run log (CSV) that doubles as evidence.
Menu/button names are those used in the project's run sheet (ControlDesk/ModelDesk 2026-A).

  python dspace_run_checklist.py                  # interactive, TC03 -> TC02 -> TC01
  python dspace_run_checklist.py --tests TC02     # only one test
  python dspace_run_checklist.py --print          # just print the full procedure
  python dspace_run_checklist.py --log ..\\results\\run_log.csv
"""
import argparse, csv, datetime, os, sys

TESTS = {
    "TC03": dict(title="Braking", road="Road_for_Accln_&_Brake.rd", scenario="Scenario_for_brake",
                 milestones="60 km/h at 10 s, hold to 20 s, 8 km/h at 33 s, 0 km/h at 41 s"),
    "TC02": dict(title="Acceleration", road="Road_for_Accln_&_Brake.rd", scenario="Scenario_for_Accleration.xml",
                 milestones="reference steps up to 60 km/h, last step from 51 s"),
    "TC01": dict(title="Steering", road="HandlingTrack_11.rd", scenario="Video_traffic_Scenario.xml",
                 milestones="steering +5 deg 10-15 s and -5 deg 30-35 s"),
}
DEFAULT_ORDER = ["TC03", "TC02", "TC01"]

START = [
    ("ControlDesk", "Home > Status Control > Go Online (bottom-centre status changes Offline -> Online; "
                    "confirm loading Application_001.rta if asked)"),
    ("ControlDesk", "Home > Status Control > Start Measuring (blue play triangle)"),
]
PER_TEST = [
    ("ModelDesk", "Project tree > expand Pool: set Road = {road} and Scenario = {scenario} "
                  "(skip if already set)"),
    ("ModelDesk", "Home tab > Plotting > Open (Vehicle_Complete.xml)"),
    ("ModelDesk", "Home > Experiment > Download All (wait until the download finishes)"),
    ("PC", "Start screen recording if wanted (Win + Alt + R)"),
    ("ControlDesk", "Home > Recording > Start Immediate (Recorder 1, up to 70 s)"),
    ("ModelDesk", "Home > Plotting > Start"),
    ("ModelDesk", "Home > Maneuver Control > Start; let the 60 s run complete ({milestones})"),
    ("ModelDesk", "Maneuver Control > Stop"),
    ("ModelDesk", "Plotting > Stop > Save Capture; screenshot the Vehicle_Complete.xml curves"),
    ("ModelDesk", "Maneuver Control > Reset"),
    ("ControlDesk", "If Stop Recording is active click it (or wait for the 70 s auto-stop)"),
    ("ControlDesk", "Measurement Data Pool tab: confirm the new .mf4 (e.g. rec1_002.mf4); screenshot it"),
]
END = [
    ("ControlDesk", "Status Control > Stop Measuring"),
    ("ControlDesk", "Status Control > Go Offline"),
]


def steps_for(tc):
    t = TESTS[tc]
    return [(w, s.format(**t)) for w, s in PER_TEST]


def print_all(order):
    print("START (once)")
    for i, (w, s) in enumerate(START, 1):
        print("  %d. [%s] %s" % (i, w, s))
    for tc in order:
        t = TESTS[tc]
        print("\n%s %s  (road %s, scenario %s)" % (tc, t["title"], t["road"], t["scenario"]))
        for i, (w, s) in enumerate(steps_for(tc), 1):
            print("  %d. [%s] %s" % (i, w, s))
    print("\nEND (after all runs)")
    for i, (w, s) in enumerate(END, 1):
        print("  %d. [%s] %s" % (i, w, s))
    print("\nLeave Go Online + Start Measuring active between tests. Rename each MF4 to "
          "TC0x_<name>.mf4 and copy it to the recordings folder.")


def now():
    return datetime.datetime.now().isoformat(timespec="seconds")


def ask(prompt):
    try:
        return input(prompt).strip()
    except EOFError:
        return "q"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tests", nargs="+", choices=sorted(TESTS), help="default: TC03 TC02 TC01")
    ap.add_argument("--print", action="store_true", help="print the procedure and exit")
    ap.add_argument("--log", default="run_log.csv")
    a = ap.parse_args(argv)
    order = a.tests or DEFAULT_ORDER
    if a.print:
        print_all(order)
        return 0
    os.makedirs(os.path.dirname(os.path.abspath(a.log)), exist_ok=True)
    new = not os.path.exists(a.log)
    with open(a.log, "a", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        if new:
            w.writerow(["time", "test", "tool", "step", "result", "note"])

        def run(tc, steps):
            for i, (tool, text) in enumerate(steps, 1):
                print("\n[%s] step %d/%d  (%s)\n  %s" % (tc, i, len(steps), tool, text))
                ans = ask("  Enter = done, s = skip, n = note, q = quit: ").lower()
                note = ""
                if ans == "n":
                    note = ask("  note: ")
                    ans = ""
                if ans == "q":
                    w.writerow([now(), tc, tool, text, "ABORTED", ""]); fh.flush()
                    print("Stopped. Log: " + a.log)
                    return False
                w.writerow([now(), tc, tool, text, "SKIPPED" if ans == "s" else "DONE", note]); fh.flush()
            return True

        print("Run log: %s\nSafety: this guides the simulation only; nothing here touches the vehicle." % os.path.abspath(a.log))
        if not run("START", START):
            return 1
        for tc in order:
            t = TESTS[tc]
            print("\n==== %s %s  road %s  scenario %s ====" % (tc, t["title"], t["road"], t["scenario"]))
            if not run(tc, steps_for(tc)):
                return 1
            f = ask("MF4 file name recorded for %s (e.g. rec1_002.mf4, blank = none): " % tc)
            w.writerow([now(), tc, "ControlDesk", "recorded file", "INFO", f]); fh.flush()
        if not run("END", END):
            return 1
    print("\nAll done. Log: " + os.path.abspath(a.log))
    return 0


if __name__ == "__main__":
    sys.exit(main())
