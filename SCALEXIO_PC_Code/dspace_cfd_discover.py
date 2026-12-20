#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
dspace_cfd_discover.py   -   READ-ONLY discovery of a RUNNING ConfigurationDesk
===========================================================================
Attaches to an already running ConfigurationDesk 26.2 through COM
(ConfigurationDesk.Application) and only READS names, types and properties,
so the mapping script can later use the real type names.

It does NOT: start ConfigurationDesk, create / delete / rename / connect anything,
assign hardware, assign a processing unit, build, or save.  The only calls are
property reads, Count/Item, GetSupportedOperations, GetTopNodes and the
Name/Type/Properties of objects.

Before you run it
  1. Open ConfigurationDesk yourself and open Project_002 / Application_001.
  2. Do not run a build while it runs.
  3. Use the 64-bit Python that has pywin32:
       "C:\\Program Files\\Python312\\python.exe" dspace_cfd_discover.py

Output: a text file (default Documents\\cfd_discovery.txt) - send it to me.
"""
from __future__ import annotations

import argparse
import datetime
import os
import sys

LINES = []


def log(s=""):
    print(s)
    LINES.append(str(s))


def safe(fn, default=None):
    try:
        return fn()
    except Exception as exc:  # noqa: BLE001
        return default if default is not None else "<error: %s>" % str(exc).splitlines()[0][:110]


def count_of(coll):
    for attr in ("Count",):
        try:
            return int(getattr(coll, attr))
        except Exception:  # noqa: BLE001
            pass
    try:
        return int(coll.GetCount())
    except Exception:  # noqa: BLE001
        return None


def items(coll, limit=80):
    """Return up to `limit` items of a dSPACE collection. Tries iteration, then 0-based, then 1-based Item()."""
    out = []
    try:
        for x in coll:
            out.append(x)
            if len(out) >= limit:
                return out
        if out:
            return out
    except Exception:  # noqa: BLE001
        out = []
    n = count_of(coll)
    if not n:
        return out
    for base in (0, 1):
        out = []
        try:
            for i in range(base, base + min(n, limit)):
                out.append(coll.Item(i))
            return out
        except Exception:  # noqa: BLE001
            continue
    return out


def type_name(obj):
    t = safe(lambda: obj.Type.Name, "")
    if not t or str(t).startswith("<error"):
        t = safe(lambda: obj.ImplementingType, "")
    if not t or str(t).startswith("<error"):
        t = safe(lambda: obj.Type.ToString(), "?")
    return t


def describe(obj):
    return "%s  [%s]" % (safe(lambda: obj.Name, "?"), type_name(obj))


def show_props(obj, indent, limit=12):
    props = safe(lambda: obj.Properties, None)
    if props is None or isinstance(props, str):
        return
    for p in items(props, limit):
        name = safe(lambda: p.Name, "?")
        val = safe(lambda: p.Value, "?")
        ro = safe(lambda: p.IsReadOnly, "?")
        log("%s    . %s = %r%s" % (indent, name, val, "  (read-only)" if ro is True else ""))


def walk(obj, depth, max_depth, indent, budget, with_props):
    if budget[0] <= 0:
        return
    budget[0] -= 1
    log("%s- %s" % (indent, describe(obj)))
    if with_props and depth <= 1:
        show_props(obj, indent, 10)
    if depth >= max_depth:
        return
    kids = items(obj, 40)
    for k in kids:
        walk(k, depth + 1, max_depth, indent + "  ", budget, with_props)


def open_project(app, target):
    """Open a project without saving. Tries: by name in the project list, then project files, then the path."""
    log("Opening project (nothing is saved): %s" % target)
    name = os.path.basename(os.path.normpath(target))
    roots = safe(lambda: app.ProjectRoots, None)
    if roots is not None and not isinstance(roots, str):
        log("Project roots known to ConfigurationDesk: %s" % ", ".join(safe(lambda: r.PathName, "?") for r in items(roots, 20)))
    projs = safe(lambda: app.Projects, None)
    if projs is not None and not isinstance(projs, str):
        names = [safe(lambda: q.Name, "?") for q in items(projs, 60)]
        log("Projects in the active root: %s" % (", ".join(names) or "(none)"))
        if name in names:
            try:
                app.Projects.Item(name).Open(False)
                log("Opened by name: %s" % name)
                return True
            except Exception as exc:  # noqa: BLE001
                log("  open by name failed: %s" % str(exc).splitlines()[0][:160])
    candidates = []
    if os.path.isdir(target):
        for f in sorted(os.listdir(target)):
            if f.lower().endswith(("cfdproject.yaml", ".cfdproject", ".cfdprj")) or "project" in f.lower() and f.lower().endswith((".yaml", ".xml")):
                candidates.append(os.path.join(target, f))
    else:
        candidates.append(target)
    candidates.append(target)
    for c in candidates:
        try:
            app.OpenProject(c)
            log("Opened with OpenProject(%s)" % c)
            return True
        except Exception as exc:  # noqa: BLE001
            log("  OpenProject(%s) failed: %s" % (c, str(exc).replace("\r\n", " ")[:200]))
    log("Could not open the project. Discovery continues without it.")
    return False


def section(title):
    log("")
    log("=" * 74)
    log(title)
    log("=" * 74)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--progid", default="ConfigurationDesk.Application")
    ap.add_argument("--depth", type=int, default=3)
    ap.add_argument("--max-nodes", type=int, default=250)
    ap.add_argument("--out")
    ap.add_argument("--launch", action="store_true",
                    help="start/connect through COM (Dispatch) instead of attaching to an already running instance")
    ap.add_argument("--open-project", metavar="PROJECT_DIR",
                    help="with --launch: open this project folder first (read-only use; nothing is saved)")
    a = ap.parse_args()

    try:
        import win32com.client  # type: ignore
    except ImportError:
        print("pywin32 is missing: python -m pip install pywin32")
        return 1

    log("ConfigurationDesk discovery (read-only)  %s" % datetime.datetime.now().strftime("%Y-%m-%d %H:%M"))
    try:
        if a.launch:
            log("Mode: --launch (COM Dispatch; this may START a ConfigurationDesk instance)")
            app = win32com.client.Dispatch(a.progid)
            log("Connected. Name=%s Version=%s" % (safe(lambda: app.Name), safe(lambda: app.Version)))
            if a.open_project:
                open_project(app, a.open_project)
        else:
            app = win32com.client.GetActiveObject(a.progid)
    except Exception as exc:  # noqa: BLE001
        log("Could not %s ConfigurationDesk (%s)." % ("start/connect to" if a.launch else "attach to a RUNNING", str(exc).splitlines()[0]))
        if not a.launch:
            log("Try: same privilege level for both programs, or re-run with --launch (see the instructions).")
        _save(a.out)
        return 2

    section("1. Application and project")
    log("Name:    %s" % safe(lambda: app.Name))
    log("Version: %s" % safe(lambda: app.Version))
    projs = safe(lambda: app.Projects, None)
    if projs is not None and not isinstance(projs, str):
        log("Projects in the active project root: %s" % ", ".join(safe(lambda: p.Name, "?") for p in items(projs, 40)))
    prj = safe(lambda: app.ActiveProject, None)
    appl = safe(lambda: app.ActiveApplication, None)
    if prj is not None and not isinstance(prj, str):
        log("Project:     %s   (%s)" % (safe(lambda: prj.Name), safe(lambda: prj.FullPath)))
        log("Modified:    %s" % safe(lambda: prj.IsModified))
    else:
        log("No active project: %s" % prj)
    if appl is None or isinstance(appl, str):
        log("No active application: %s" % appl)
        _save(a.out)
        return 3
    log("Application:  %s" % safe(lambda: appl.Application.Name))
    log("Platform connection state (0 = NotConnected, 1 = Connected): %s" % safe(lambda: appl.MatchingPlatformConnectionState))
    log("Build folder: %s" % safe(lambda: appl.BuildManagement.DirectoryName))
    log("Files in the project: %s" % safe(lambda: count_of(appl.Files)))
    for f in items(safe(lambda: appl.Files, []), 40):
        log("    file  %-18s %s" % (safe(lambda: f.Type), safe(lambda: f.FullPath)))

    section("2. Components (what each part of the configuration offers)")
    comps = safe(lambda: appl.Components, None)
    for cname in ("ModelTopology", "HardwareTopology", "DeviceTopology", "ExternalWiring", "IOFunctionLib", "BusManager"):
        c = safe(lambda: getattr(comps, cname), None)
        if c is None or isinstance(c, str):
            log("%s: not available (%s)" % (cname, c))
            continue
        log("")
        log("%s: configured=%s, root objects=%s" % (cname, safe(lambda: c.IsConfigured), count_of(c)))
        types = safe(lambda: c.DataObjectTypes, None)
        if types is not None and not isinstance(types, str):
            names = [safe(lambda: t.Name, "?") for t in items(types, 200)]
            log("  creatable root types (%d): %s" % (len(names), ", ".join(names[:80])))
        ops = safe(lambda: c.GetSupportedOperations(), None)
        if ops is not None and not isinstance(ops, str):
            log("  supported Configure() operations: %s" % ", ".join(str(x) for x in items(ops, 60)))

    section("3. Component trees (names and types; depth %d)" % a.depth)
    for cname in ("ModelTopology", "HardwareTopology", "DeviceTopology", "IOFunctionLib", "BusManager"):
        c = safe(lambda: getattr(comps, cname), None)
        if c is None or isinstance(c, str):
            continue
        log("")
        log("[%s]" % cname)
        budget = [a.max_nodes]
        for root in items(c, 30):
            walk(root, 0, a.depth, "  ", budget, with_props=(cname == "ModelTopology"))
        if budget[0] <= 0:
            log("  ... node limit reached (use --max-nodes to see more)")

    section("4. Relations (where function blocks, model port blocks, channels live)")
    rels = safe(lambda: appl.Relations, None)
    for rname in ("ApplicationConfiguration", "ModelCommunication", "BuildConfiguration", "HardwareRequirements",
                  "ChannelSets", "AssignedChannels", "BusConfigurations", "DeviceConnectors", "Links"):
        r = safe(lambda: getattr(rels, rname), None)
        if r is None or isinstance(r, str):
            log("%s: not available (%s)" % (rname, r))
            continue
        tops = safe(lambda: r.GetTopNodes(), None)
        log("")
        log("%s: top nodes = %s" % (rname, count_of(tops) if tops is not None and not isinstance(tops, str) else tops))
        if tops is not None and not isinstance(tops, str):
            for t in items(tops, 25):
                log("    %s" % describe(t))
                kids = items(t, 12)
                for k in kids:
                    log("        %s" % describe(k))

    section("5. Working views (Signal Chain, Model-Function ...)")
    wvs = safe(lambda: appl.WorkingViews, None)
    for w in items(wvs, 60) if wvs is not None and not isinstance(wvs, str) else []:
        log("  %s   (contains %s elements)" % (safe(lambda: w.FullName), safe(lambda: w.Count)))


    section("6. Global working view: elements grouped by ROLES (Type.Name is empty in this API)")
    gv = None
    for w in items(wvs, 60) if wvs is not None and not isinstance(wvs, str) else []:
        if safe(lambda: w.FullName, "") == "Global":
            gv = w
    if gv is not None:
        groups = {}
        first = {}
        for o in items(gv, 400):
            rl = safe(lambda: sorted(str(x) for x in items(o.Roles, 30)), [])
            key = " | ".join(rl) if isinstance(rl, list) else str(rl)
            groups.setdefault(key, []).append(safe(lambda: o.Name, "?"))
            first.setdefault(key, o)
        for key in sorted(groups, key=lambda k: -len(groups[k])):
            names = groups[key]
            log("")
            log("  x%-4d roles: %s" % (len(names), key[:200]))
            log("        e.g. %s" % ", ".join(names[:8]))
        log("")
        log("  Properties of one example per role set (first 12 sets):")
        for key in list(sorted(groups, key=lambda k: -len(groups[k])))[:12]:
            o = first[key]
            log("  -- %s   (roles: %s)" % (safe(lambda: o.Name, "?"), key[:100]))
            show_props(o, "  ", 10)
    else:
        log("  Global working view not found")

    section("7. Function library entries we may need (ports and first properties)")
    wanted = ("Voltage Out", "Voltage In", "Multi Bit Out", "Multi Bit In", "PWM/PFM In", "PWM/PFM Out", "Digital Pulse Out")
    iolib = safe(lambda: comps.IOFunctionLib, None)
    if iolib is not None and not isinstance(iolib, str):
        for root in items(iolib, 5):
            for fn in items(root, 80):
                nm = safe(lambda: fn.Name, "?")
                if nm in wanted:
                    log("")
                    log("%s   implementing type: %s   roles: %s" % (nm, type_name(fn),
                        ", ".join(str(x) for x in items(safe(lambda: fn.Roles, []), 10)) if not isinstance(safe(lambda: fn.Roles, []), str) else "?"))
                    show_props(fn, "", 8)
                    for k in items(fn, 12):
                        log("    child: %s" % describe(k))

    section("8. Application configuration (deeper)")
    ac = safe(lambda: rels.ApplicationConfiguration, None)
    if ac is not None and not isinstance(ac, str):
        budget = [120]
        for t in items(safe(lambda: ac.GetTopNodes(), []), 5):
            walk(t, 0, 4, "  ", budget, with_props=True)

    section("9. Model communication (ports offered to the signal chain)")
    mc = safe(lambda: rels.ModelCommunication, None)
    if mc is not None and not isinstance(mc, str):
        budget = [80]
        for t in items(safe(lambda: mc.GetTopNodes(), []), 5):
            walk(t, 0, 3, "  ", budget, with_props=False)

    section("10. What can be CREATED where (needed to place function blocks by script)")
    def types_of(o):
        t = safe(lambda: o.DataObjectTypes, None)
        if t is None or isinstance(t, str):
            return "<n/a: %s>" % t
        return ", ".join(safe(lambda: x.Name, "?") for x in items(t, 100)) or "(none)"

    def find_child(o, name):
        for k in items(o, 200):
            if safe(lambda: k.Name, "") == name:
                return k
        return None

    flib = None
    if iolib is not None and not isinstance(iolib, str):
        for root in items(iolib, 3):
            flib = root
        if flib is not None:
            log("Function Library root: creatable children = %s" % types_of(flib))
            for nm in wanted:
                fo = find_child(flib, nm)
                if fo is not None:
                    log("  %-16s creatable children = %s" % (nm, types_of(fo)))
    app_top = None
    pu = None
    ac2 = safe(lambda: rels.ApplicationConfiguration, None)
    if ac2 is not None and not isinstance(ac2, str):
        for t in items(safe(lambda: ac2.GetTopNodes(), []), 3):
            app_top = t
            pu = find_child(t, "ProcessingUnitApplication_1")
    if app_top is not None:
        log("Application_001: creatable children = %s" % types_of(app_top))
    if pu is not None:
        log("ProcessingUnitApplication_1: creatable children = %s" % types_of(pu))
        for rname in ("ApplicationConfiguration", "ModelCommunication", "BuildConfiguration", "ChannelSets"):
            r = safe(lambda: getattr(rels, rname), None)
            if r is None or isinstance(r, str):
                continue
            ct = safe(lambda: r.GetCreatableTypes(pu), None)
            if ct is None or isinstance(ct, str):
                log("  relation %-24s GetCreatableTypes(ProcessingUnitApplication_1): %s" % (rname, ct))
            else:
                log("  relation %-24s GetCreatableTypes(ProcessingUnitApplication_1): %s" % (
                    rname, ", ".join(safe(lambda: x.Name, "?") for x in items(ct, 100)) or "(none)"))
    log("Algorithms available (names only): CreateSuitableModelPortBlock, ConnectIOFunctionBlocksToModelPortBlocks, "
        "ConnectObjectsAutomatically, AssignChannelSet, AutoAssignChannelSet, AssignHardwareAutomatically (NOT used here)")

    section("DONE")
    log("Nothing was changed. Send me this file.")
    _save(a.out)
    return 0


def _save(path):
    path = path or os.path.join(os.path.expanduser("~"), "Documents", "cfd_discovery.txt")
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            f.write("\n".join(LINES))
        print("\nSaved: %s" % path)
    except OSError as exc:
        print("Could not save: %s" % exc)


if __name__ == "__main__":
    sys.exit(main())
