#!/usr/bin/env python3
"""
demo_preflight.py - read-only checks to run BEFORE the demo (Host PC, Windows).

Checks: Python version and bitness, the libraries the scripts need, the project
scripts being present, whether dSPACE ConfigurationDesk/ControlDesk automation is
registered, and (optionally) that your .sdf / .rta are where ControlDesk accepts them.

  "C:\\Program Files\\Python312\\python.exe" demo_preflight.py
  "C:\\Program Files\\Python312\\python.exe" demo_preflight.py ^
       --sdf "C:\\Builds\\App1\\App1.sdf" --rta "C:\\Builds\\App1\\App1.rta" ^
       --cd-project "C:\\Users\\HP\\Documents\\dSPACE\\ControlDesk\\...\\CD_Vehicle"

It changes nothing, starts no dSPACE program and never touches the SCALEXIO.
Exit code 0 = no blocking problem, 1 = at least one FAIL.
"""
import argparse
import importlib
import os
import platform
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OK, WARN, FAIL = "OK  ", "WARN", "FAIL"
results = []


def rep(level, what, detail=""):
    results.append(level)
    print("[%s] %-34s %s" % (level, what, detail))


def check_python():
    v = sys.version_info
    bits = struct.calcsize("P") * 8
    rep(OK if v >= (3, 9) else FAIL, "Python version", "%d.%d.%d" % v[:3] + ("" if v >= (3, 9) else "  (need 3.9+, 3.12 used in the project)"))
    rep(OK if bits == 64 else FAIL, "Python bitness", "%d-bit%s" % (bits, "" if bits == 64 else "  (dSPACE is 64-bit: use a 64-bit Python)"))
    rep(OK if platform.system() == "Windows" else WARN, "Operating system", platform.platform() +
        ("" if platform.system() == "Windows" else "  (ConfigurationDesk automation needs the Windows host PC)"))


LIBS = [
    # module, pip name, needed for, required on this machine?
    ("numpy", "numpy", "plots", True),
    ("matplotlib", "matplotlib", "plots", True),
    ("asammdf", "asammdf", "reading ControlDesk MF4 files", True),
    ("win32com.client", "pywin32", "ConfigurationDesk COM automation (Windows only)", platform.system() == "Windows"),
    ("clr", "pythonnet", ".NET explorer script only", False),
    ("cantools", "cantools", "checking APM_DBW.dbc only", False),
    ("rclpy", "(ROS2 install)", "skateboard tool, on the SE50 only", False),
]


def check_libs():
    for mod, pip, why, required in LIBS:
        try:
            m = importlib.import_module(mod)
            ver = getattr(m, "__version__", "")
            rep(OK, "library " + mod, "%s  (%s)" % (ver, why))
        except Exception as e:                      # noqa: BLE001 - any import problem counts
            rep(FAIL if required else WARN, "library " + mod,
                ("missing - " + ("pip install %s" % pip if not pip.startswith("(") else "source your ROS2 setup.bash")
                 + "   (%s)" % why) if "No module" in str(e) else "%s (%s)" % (e, why))


SCRIPTS = ["dspace_cfd_discover.py", "dspace_cfd_mapper.py", "dspace_test_plots.py",
           "skateboard_dbw_tool.py", "se50_udp_ros2_gateway.py", "udp_test_sender.py"]


def check_scripts():
    for s in SCRIPTS:
        rep(OK if os.path.isfile(os.path.join(HERE, s)) else WARN, "script " + s,
            "" if os.path.isfile(os.path.join(HERE, s)) else "not in " + HERE)
    # the mapper imports helpers from the discovery script: both must be in one folder
    if os.path.isfile(os.path.join(HERE, "dspace_cfd_mapper.py")) and not os.path.isfile(os.path.join(HERE, "dspace_cfd_discover.py")):
        rep(FAIL, "mapper needs discovery script", "dspace_cfd_discover.py must be in the same folder")


def check_dspace():
    if platform.system() != "Windows":
        rep(WARN, "dSPACE registration", "skipped (not Windows)")
        return
    import winreg
    for label, progid in (("ConfigurationDesk", "ConfigurationDesk.Application"),
                          ("ControlDesk (if automating it)", "ControlDeskNG.Application")):
        found = False
        for view in (winreg.KEY_WOW64_64KEY, winreg.KEY_WOW64_32KEY):
            try:
                with winreg.OpenKey(winreg.HKEY_CLASSES_ROOT, progid + "\\CLSID", 0, winreg.KEY_READ | view):
                    found = True
                    break
            except OSError:
                pass
        rep(OK if found else WARN, "COM ProgID " + label, progid + (" registered" if found else " not registered (only needed for scripted automation)"))
    for cand in (r"C:\Program Files\dSPACE", r"D:\Dspace Release 2026A", r"C:\Program Files (x86)\dSPACE"):
        if os.path.isdir(cand):
            rep(OK, "dSPACE install folder", cand)
            return
    rep(WARN, "dSPACE install folder", "not found in the usual places (the project uses D:\\Dspace Release 2026A)")


def inside(child, parent):
    c, p = os.path.normcase(os.path.abspath(child)), os.path.normcase(os.path.abspath(parent))
    return c == p or c.startswith(p.rstrip("\\/") + os.sep)


def check_files(a):
    for label, path in (("sdf (variable description)", a.sdf), ("rta (real-time application)", a.rta)):
        if not path:
            continue
        rep(OK if os.path.isfile(path) else FAIL, label, path if os.path.isfile(path) else "file not found: " + path)
    if a.sdf and a.rta and os.path.isfile(a.sdf) and os.path.isfile(a.rta):
        import time
        dt = abs(os.path.getmtime(a.sdf) - os.path.getmtime(a.rta))
        rep(OK if dt < 600 else WARN, "sdf and rta from the same build",
            "written %.0f s apart" % dt + ("" if dt < 600 else "  - they should come from the SAME ConfigurationDesk build"))
    if a.sdf and a.cd_project:
        if inside(a.sdf, a.cd_project):
            rep(FAIL, ".sdf location", "the .sdf is INSIDE the ControlDesk project folder - copy it outside, then add it")
        else:
            rep(OK, ".sdf location", "outside the ControlDesk project folder")
    if a.rta and os.path.isfile(a.rta):
        rep(OK if a.rta.lower().endswith(".rta") else WARN, "rta extension", os.path.splitext(a.rta)[1])


def main():
    ap = argparse.ArgumentParser(description="Read-only pre-demo checks.")
    ap.add_argument("--sdf", help="path of the .sdf from the ConfigurationDesk build")
    ap.add_argument("--rta", help="path of the .rta from the same build")
    ap.add_argument("--cd-project", help="ControlDesk project folder (to check the .sdf is outside it)")
    a = ap.parse_args()
    print("demo_preflight - read only\n")
    check_python()
    check_libs()
    check_scripts()
    check_dspace()
    check_files(a)
    f, w = results.count(FAIL), results.count(WARN)
    print("\n%d FAIL, %d WARN. %s" % (f, w, "Fix the FAIL lines before the demo." if f else "No blocking problem found."))
    return 1 if f else 0


if __name__ == "__main__":
    sys.exit(main())
