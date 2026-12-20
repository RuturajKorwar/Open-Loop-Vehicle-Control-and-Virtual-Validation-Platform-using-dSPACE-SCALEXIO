#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
dspace_cfd_mapper.py  -  offline signal mapping in ConfigurationDesk (function blocks + connections)
===================================================================================================
Keep this file in the SAME folder as dspace_cfd_discover.py (it re-uses its helpers; v5 or newer).
Run it with the 64-bit Python that has pywin32:  "C:\\Program Files\\Python312\\python.exe"

WHAT IT DOES
  DEFAULT = DRY RUN (read-only).  Opens Project_002 by name, reads the model ports, resolves every row of the
  mapping table against the REAL port names, and prints / saves a plan:
        CREATE  (block would be created and connected)      WAIT  (a needed model port does not exist yet)
        REUSE   (block already in the project)               SKIP  (blocked, see reason)
  --apply   makes a COPY of the project (SaveAs, default "Project_002_Mapped"), and only inside that copy:
        creates the function blocks, puts them in the application + Global working view, writes the pin /
        scaling note into each block's Description, connects function port <-> model port, re-reads the
        connections and reports PASS / FAIL per row.  Nothing is saved unless you add --save.

WHAT IT NEVER DOES (hard rules in the code - there is no flag for them)
  * no hardware assignment, no channel-set assignment, no processing-unit assignment
  * no Build, no download / load to the SCALEXIO, no platform connection
  * no change to Project_002 itself; refuses to apply when the platform connection state is not 0
  * does not touch other projects (e.g. VIRYA_AEB_HIL)

IMPORTANT - physical units
  A Voltage Out block outputs VOLTS.  The model ports are in %, bar, deg ...  Connecting Pos_AccPedal[%]
  straight to a Voltage Out would ask for 0..100 V (the block saturates at 10 V).  Therefore every row that
  needs scaling is connected to a *conditioned* port (a Simulink subsystem output in volts / 0-1, planned name in the table).
  If that port is not in the model yet the row is WAIT.  --allow-raw connects the raw port anyway, ONLY to test
  the wiring structure (the log marks it RAW / UNSCALED).  Never download an application built that way.

Examples
  python dspace_cfd_mapper.py --launch --open-project Project_002                      (dry run)
  python dspace_cfd_mapper.py --launch --open-project Project_002 --apply --allow-raw  (copy, structure test)
  python dspace_cfd_mapper.py --launch --open-project Project_002 --apply --save       (copy + keep it)
  python dspace_cfd_mapper.py --dump-table table.json     (write the default table; edit pins; use --table)
"""
from __future__ import annotations

import argparse
import csv
import datetime
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
try:
    import dspace_cfd_discover as d  # noqa: E402
except ImportError:
    print("Put dspace_cfd_discover.py (v5) in the same folder as this script.")
    sys.exit(1)

log, safe, items, section = d.log, d.safe, d.items, d.section

# --------------------------------------------------------------------------------------------------
# MAPPING TABLE.  Port names are the REAL ConfigurationDesk names (from cfd_probe_dry.txt, 2026-12-19).
# src  = [model port block, name prefix]    raw model port (in model units)
# cond = [model port block, name prefix]    conditioned port (volts / bool) that must exist in the model;
#                                            None = the raw port is already usable as it is
# Pins / voltages come from the project report and are UNVERIFIED against the VCU datasheet.
# --------------------------------------------------------------------------------------------------
DEFAULT_TABLE = [
    dict(id="A1a", ftype="Voltage Out", block="APP1_Voltage", src=["Driver", "Pos_AccPedal"],
         cond=["HIL_Conditioning", "APP1_V"], pin="X1-11",
         note="APP1: 0.5..4.5 V for 0..100 % accelerator pedal"),
    dict(id="A1b", ftype="Voltage Out", block="APP2_Voltage", src=["Driver", "Pos_AccPedal"],
         cond=["HIL_Conditioning", "APP2_V"], pin="X1-12",
         note="APP2: redundant track, half scale of APP1"),
    dict(id="A2", ftype="Multi Bit Out", block="BRK_SW", src=["Driver", "Pos_BrakePedal"],
         cond=["HIL_Conditioning", "BRK_SW"], pin="X1-15",
         note="brake switch: 1 when pedal > 5 % (hysteresis in the model)"),
    dict(id="A3a", ftype="Multi Bit Out", block="GEAR_D", src=["Driver", "SelectorLever"],
         cond=["HIL_Conditioning", "GEAR_D"], pin="X2-20", note="1 when SelectorLever == 1 (D)"),
    dict(id="A3b", ftype="Multi Bit Out", block="GEAR_R", src=["Driver", "SelectorLever"],
         cond=["HIL_Conditioning", "GEAR_R"], pin="X2-21", note="1 when SelectorLever == -1 (R)"),
    dict(id="B5", ftype="Voltage Out", block="BRK_PRESS", src=["VehicleDynamics", "p_FL_Brake"],
         cond=["HIL_Conditioning", "BRK_PRESS_V"], pin="X2-16",
         note="V = 0.5 + 0.04 * p[bar], 0..100 bar"),
    # VCU outputs -> model.  Need NEW monitor Inports in Simulink (model change + re-import of the model topology).
    dict(id="V1", ftype="PWM/PFM In", block="BRK_ACT_PWM", src=None,
         cond=["HIL_Monitor", "BRK_ACT_PWM"], pin="X2-07", note="monitor only, do NOT feed back into the plant"),
    dict(id="V2", ftype="PWM/PFM In", block="STEER_ACT_PWM", src=None,
         cond=["HIL_Monitor", "STEER_ACT_PWM"], pin="X2-08", note="monitor only"),
    dict(id="V3", ftype="Multi Bit In", block="STEER_DIR", src=None,
         cond=["HIL_Monitor", "STEER_DIR"], pin="X2-09", note="monitor only"),
]

# Preferred channel set per function type (names from the imported hardware topology, 2026-12-19).
# A row may override it with  "channel_set": "Analog Out 8".  Used only with --assign.
CH_PREF = {"Voltage Out": "Analog Out 6", "Multi Bit Out": "Digital Out 3",
           "PWM/PFM In": "Digital In 3", "Multi Bit In": "Digital In 3"}

# Rows that cannot be created at all right now.
BLOCKED = [
    ("A4", "Angle_SteeringWheel[deg] -> CAN EPS_Status 0x210", "Bus Manager licence expired + no CAN board in the hardware topology + no DBC"),
    ("B1", "v_x_Vehicle_CoG[km|h] -> CAN ESP_Status 0x200", "same as A4"),
    ("B2", "a_x_Vehicle_CoG[m|s2] -> CAN ESP_Status 0x200", "same as A4"),
    ("B3", "a_y_Vehicle_CoG[m|s2] -> CAN ESP_Status 0x200", "same as A4"),
    ("B4", "YawRate_Vehicle_CoG[deg|s] -> CAN ESP_Status 0x200", "same as A4"),
]


# --------------------------------------------------------------------------------------------------
# helpers
# --------------------------------------------------------------------------------------------------
def roles(o):
    r = safe(lambda: [str(x) for x in items(o.Roles, 40)], [])
    return r if isinstance(r, list) else []


def is_role(o, role):
    return safe(lambda: o.IsOfRole(role), False) is True


def walk_all(o, pred, depth=0, max_depth=6, out=None, limit=3000):
    out = [] if out is None else out
    if len(out) >= limit or depth > max_depth:
        return out
    for k in items(o, 400):
        if pred(k):
            out.append(k)
        walk_all(k, pred, depth + 1, max_depth, out, limit)
    return out


def prop(o, name):
    ps = safe(lambda: o.Properties, None)
    if ps is None or isinstance(ps, str):
        return None
    for p in items(ps, 60):
        if safe(lambda: p.Name, "") == name:
            return safe(lambda: p.Value, None)
    return None


def write_tx(appl, description, fn, rollback=True):
    """Run fn() in a write transaction. rollback=False: a failed COSMETIC write only closes the transaction,
    because a Rollback invalidated the objects fetched earlier (seen in the 2026-12-19 run)."""
    tx = None
    try:
        tx = appl.TransactionCreator.CreateWriteTransaction(description, False)
    except Exception:  # noqa: BLE001
        tx = None
    try:
        res = fn()
        if tx is not None:
            tx.Close()
        return res
    except Exception:
        if tx is not None:
            try:
                if rollback:
                    tx.Rollback()
                else:
                    tx.Close()
            except Exception:  # noqa: BLE001
                pass
        raise


def find_ftype(appl, name):
    """Fresh lookup every time - never keep function-type objects across writes."""
    for root in items(appl.Components.IOFunctionLib, 3):
        for k in items(root, 100):
            if safe(lambda: k.Name, "") == name:
                return k
    return None


def find_block(appl, name):
    gv = global_view(appl)
    for o in items(gv, 3000):
        if safe(lambda: o.Name, "") == name and is_role(o, "FunctionBlock"):
            return o
    return None


def set_description(appl, fb, text):
    """Description is a Properties entry (setattr on the COM object does not work)."""
    ps = safe(lambda: fb.Properties, None)
    if ps is None or isinstance(ps, str):
        return False
    for q in items(ps, 60):
        if safe(lambda: q.Name, "") == "Description":
            try:
                write_tx(appl, "describe", lambda: setattr(q, "Value", text), rollback=False)
                return True
            except Exception:  # noqa: BLE001
                return False
    return False


def short(exc):
    return str(exc).replace("\r\n", " ").replace("\n", " ")[:240]


def global_view(appl):
    for w in items(appl.WorkingViews, 20):
        if safe(lambda: w.FullName, "") == "Global":
            return w
    return None


def model_port_blocks(gv):
    return [o for o in items(gv, 2000) if is_role(o, "ModelPortBlock")]


def find_port(mpbs, mpb_name, prefix):
    """Exact name or 'prefix[' match inside the named Model Port Block. Returns (port, warning)."""
    for m in mpbs:
        if safe(lambda: m.Name, "") != mpb_name:
            continue
        hits = walk_all(m, lambda x: is_role(x, "DataPort") and (
            safe(lambda: x.Name, "") == prefix or safe(lambda: x.Name, "").startswith(prefix + "[")))
        if hits:
            warn = "" if len(hits) == 1 else "%d ports match '%s'; first used" % (len(hits), prefix)
            return hits[0], warn
    return None, ""


def function_ports(fb):
    c = walk_all(fb, lambda x: is_role(x, "FunctionPort"), 0, 3)
    return c or walk_all(fb, lambda x: prop(x, "PortType") == 2, 0, 3)


def channel_sets(appl):
    """name -> channel-set object from the ChannelSets relation (imported hardware topology)."""
    rels = safe(lambda: appl.Relations, None)
    rel = safe(lambda: rels.ChannelSets, None)
    tops = safe(lambda: rel.GetTopNodes(), None) if rel is not None and not isinstance(rel, str) else None
    out = {}
    if tops is not None and not isinstance(tops, str):
        for t in items(tops, 100):
            out[safe(lambda: t.Name, "?")] = t
    return out


def electrical_interface(fb):
    for c in items(fb, 40):
        if safe(lambda: c.Name, "") == "Electrical Interface":
            return c
    return None


def assign_channels(appl, fb, wanted, sets):
    """Offline project change only (ICaAlgorithms, not the application object). Returns (status, detail)."""
    ei = electrical_interface(fb)
    if ei is None:
        return "FAILED", "no Electrical Interface child"
    cur = prop(ei, "AssignedChannelSet")
    if cur:
        return "ALREADY", str(cur)
    alg = safe(lambda: appl.Algorithms, None)
    if alg is None or isinstance(alg, str):
        return "FAILED", "appl.Algorithms not available: %s" % alg
    cs = sets.get(wanted)
    errs = []
    if cs is not None:
        for label, item in (("interface", ei), ("block", fb)):
            try:
                write_tx(appl, "assign channel set", lambda: alg.AssignChannelSet(item, cs, True), rollback=False)
            except Exception as exc:  # noqa: BLE001
                errs.append("AssignChannelSet(%s): %s" % (label, short(exc)[:110]))
            if prop(ei, "AssignedChannelSet"):
                break
    else:
        errs.append("channel set '%s' not in the project hardware topology" % wanted)
    if not prop(ei, "AssignedChannelSet"):
        for label, item in (("interface", ei), ("block", fb)):
            try:
                write_tx(appl, "auto assign channel set", lambda: alg.AutoAssignChannelSet((item,)), rollback=False)
            except Exception as exc:  # noqa: BLE001
                errs.append("AutoAssignChannelSet(%s): %s" % (label, short(exc)[:110]))
            if prop(ei, "AssignedChannelSet"):
                break
    cur = prop(ei, "AssignedChannelSet")
    if cur:
        return "ASSIGNED", str(cur)
    return "FAILED", "; ".join(errs) or "nothing assigned"


def connected_names(p):
    co = safe(lambda: p.ConnectedObjects, None)
    if co is None or isinstance(co, str):
        return []
    return [safe(lambda: x.Name, "?") for x in items(co, 20)]


# --------------------------------------------------------------------------------------------------
# resolve one row against the real inventory
# --------------------------------------------------------------------------------------------------
def resolve(row, mpbs, allow_raw):
    r = dict(id=row["id"], ftype=row["ftype"], block=row["block"], pin=row.get("pin", ""),
             source="", plan="", reason="", warn="", target=None)
    raw = cond = None
    warn = ""
    if row.get("cond"):
        cond, w1 = find_port(mpbs, row["cond"][0], row["cond"][1])
        warn = w1 or warn
    if row.get("src"):
        raw, w2 = find_port(mpbs, row["src"][0], row["src"][1])
        warn = w2 or warn
    if cond is not None:
        r["target"], r["source"] = cond, "%s:%s (conditioned)" % tuple(row["cond"])
        r["plan"] = "CONNECT"
    elif not row.get("cond") and raw is not None:
        r["target"], r["source"] = raw, "%s:%s" % tuple(row["src"])
        r["plan"] = "CONNECT"
    elif raw is not None and allow_raw:
        r["target"], r["source"] = raw, "%s:%s (RAW / UNSCALED)" % tuple(row["src"])
        r["plan"] = "CONNECT"
        r["warn"] = "UNSCALED - structure test only; do not build/download"
    elif raw is not None:
        r["plan"] = "WAIT"
        r["reason"] = "conditioned port %s:%s not in the model yet (raw %s exists)" % (row["cond"][0], row["cond"][1], row["src"][1])
    else:
        r["plan"] = "WAIT"
        r["reason"] = "no model port found (%s)" % (
            "%s:%s needs a new Inport/Outport in Simulink + re-import" % tuple(row["cond"]) if row.get("cond") else "check the table")
    if warn:
        r["warn"] = (r["warn"] + "; " + warn).strip("; ")
    return r


# --------------------------------------------------------------------------------------------------
def main(argv=None):
    ap = argparse.ArgumentParser(description="ConfigurationDesk offline signal mapping (dry run by default)")
    ap.add_argument("--progid", default="ConfigurationDesk.Application")
    ap.add_argument("--launch", action="store_true", help="start ConfigurationDesk through COM (needed on your PC)")
    ap.add_argument("--open-project", default="Project_002")
    ap.add_argument("--copy-name", default="Project_002_Mapped")
    ap.add_argument("--table", help="JSON file with your own rows (see --dump-table)")
    ap.add_argument("--dump-table", metavar="FILE", help="write the default table as JSON and exit")
    ap.add_argument("--only", help="comma list of row ids, e.g. A1a,B5")
    ap.add_argument("--allow-raw", action="store_true", help="connect RAW unscaled ports when the conditioned port is missing (structure test only)")
    ap.add_argument("--apply", action="store_true", help="perform the changes in a COPY (default: dry run)")
    ap.add_argument("--assign", action="store_true", help="also assign channel sets (project only; needs the imported hardware topology)")
    ap.add_argument("--allow-connected", action="store_true", help="allow --apply while ConfigurationDesk shows the platform as connected (state 1, e.g. after Import Hardware)")
    ap.add_argument("--yes", action="store_true", help="do not ask for the typed confirmation")
    ap.add_argument("--save", action="store_true", help="save the COPY at the end")
    ap.add_argument("--keep-open", action="store_true")
    ap.add_argument("--out", help="text log path; the CSV result is written next to it")
    a = ap.parse_args(argv)

    if a.dump_table:
        with open(a.dump_table, "w", encoding="utf-8") as f:
            json.dump(DEFAULT_TABLE, f, indent=2)
        print("Default table written to %s" % a.dump_table)
        return 0
    table = DEFAULT_TABLE
    if a.table:
        with open(a.table, encoding="utf-8") as f:
            table = json.load(f)
    if a.only:
        keep = {x.strip() for x in a.only.split(",")}
        table = [r for r in table if r["id"] in keep]

    try:
        import win32com.client  # type: ignore
    except ImportError:
        print("pywin32 missing: use  \"C:\\Program Files\\Python312\\python.exe\"")
        return 1

    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M")
    docs = os.path.join(os.path.expanduser("~"), "Documents")
    out_txt = a.out or os.path.join(docs, "cfd_mapper_%s_%s.txt" % ("apply" if a.apply else "dry", stamp))
    out_csv = os.path.splitext(out_txt)[0] + ".csv"
    log("Mapper  mode=%s%s" % ("APPLY (in a copy)" if a.apply else "DRY RUN (read-only)", "  +allow-raw" if a.allow_raw else ""))

    try:
        app = win32com.client.Dispatch(a.progid) if a.launch else win32com.client.GetActiveObject(a.progid)
    except Exception as exc:  # noqa: BLE001
        log("Cannot reach ConfigurationDesk: %s" % short(exc))
        d._save(out_txt)
        return 2
    if a.open_project:
        d.open_project(app, a.open_project)
    prj = safe(lambda: app.ActiveProject, None)
    if prj is None or isinstance(prj, str):
        log("No active project.")
        return _finish(app, a, out_txt, 3)
    appl = app.ActiveApplication
    state = safe(lambda: appl.MatchingPlatformConnectionState, "?")
    log("Active project: %s | platform connection state: %s" % (safe(lambda: prj.Name), state))
    gv = global_view(appl)
    if gv is None:
        log("Global working view not found.")
        return _finish(app, a, out_txt, 4)
    mpbs = model_port_blocks(gv)
    log("Model Port Blocks: %s" % ", ".join(safe(lambda: m.Name, "?") for m in mpbs))

    # ---- plan -------------------------------------------------------------------------------
    section("Plan (resolved against the real port names)")
    plans = [resolve(row, mpbs, a.allow_raw) for row in table]
    rows_by_id = {row["id"]: row for row in table}
    for p in plans:
        log("%-4s %-13s %-14s <- %-48s %s%s" % (p["id"], p["ftype"], p["block"], p["source"] or "-", p["plan"],
                                                  ("  | " + p["reason"]) if p["reason"] else ""))
        if p["warn"]:
            log("       ! %s" % p["warn"])
    log("")
    for bid, what, why in BLOCKED:
        log("%-4s SKIP  %-52s %s" % (bid, what, why))
    n_conn = sum(1 for p in plans if p["plan"] == "CONNECT")
    log("")
    log("%d row(s) can be created+connected, %d wait for model ports, %d CAN rows are blocked." % (
        n_conn, sum(1 for p in plans if p["plan"] == "WAIT"), len(BLOCKED)))

    sets = channel_sets(appl)
    real_sets = [n for n in sets if n.startswith(("Analog", "Digital", "Flexible", "CAN", "Resistance", "Power"))]
    log("Channel sets in the project hardware topology: %s" % (", ".join(sorted(real_sets)) or "none (import the hardware first)"))
    if a.assign:
        for row in table:
            want = row.get("channel_set") or CH_PREF.get(row["ftype"])
            log("  %-4s %-14s -> channel set %s %s" % (row["id"], row["block"], want, "" if want in sets else "  (NOT FOUND)"))

    results = []
    for p in plans:
        results.append(dict(id=p["id"], ftype=p["ftype"], block=p["block"], pin=p["pin"], source=p["source"],
                            plan=p["plan"], created="", connected="", verify="", channels="", note=p["reason"] or p["warn"]))

    if not a.apply:
        log("")
        log("DRY RUN finished - nothing was changed. Re-run with --apply to do it in a copy.")
        _write_csv(out_csv, results)
        return _finish(app, a, out_txt, 0)

    # ---- apply gates ------------------------------------------------------------------------
    if str(state) not in ("0", "NotConnected"):
        if not a.allow_connected:
            log("STOP: platform connection state is %s (not 0). ConfigurationDesk can see the platform (normal after Import Hardware)." % state)
            log("       The mapper only edits the project, but re-run with --allow-connected to confirm you know that.")
            return _finish(app, a, out_txt, 5)
        log("NOTE: platform state is %s (connected). The mapper edits only the project copy; it never loads or starts anything." % state)
    if n_conn == 0:
        log("Nothing to connect (all rows WAIT/SKIP). Add the conditioning ports to the model or use --allow-raw.")
        return _finish(app, a, out_txt, 6)
    if not a.yes:
        ans = input("\nCreate %d block(s) in a COPY of '%s' (no hardware, no build)? Type YES: " % (n_conn, safe(lambda: prj.Name)))
        if ans.strip() != "YES":
            log("Cancelled by user. Nothing changed.")
            return _finish(app, a, out_txt, 0)

    section("APPLY (in the copy)")
    copy = a.copy_name
    if safe(lambda: app.Projects.Contains(copy), False) is True:
        for i in range(2, 40):
            cand = "%s_%d" % (a.copy_name, i)
            if safe(lambda: app.Projects.Contains(cand), False) is not True:
                log("Copy '%s' exists; using '%s'." % (a.copy_name, cand))
                copy = cand
                break
        else:
            log("Too many old copies; delete some %s* projects first." % a.copy_name)
            return _finish(app, a, out_txt, 7)
    try:
        prj.SaveAs(copy)
    except Exception as exc:  # noqa: BLE001
        log("SaveAs failed: %s" % short(exc))
        return _finish(app, a, out_txt, 8)
    prj = app.ActiveProject
    appl = app.ActiveApplication
    if safe(lambda: prj.Name, "") != copy:
        log("STOP: the active project is not the copy (%s). Nothing created." % safe(lambda: prj.Name))
        return _finish(app, a, out_txt, 9)
    log("Working in copy: %s (original untouched)" % copy)
    gv = global_view(appl)
    mpbs = model_port_blocks(gv)
    plans = [resolve(row, mpbs, a.allow_raw) for row in table]   # re-resolve: objects belong to the copy now

    res_by_id = {r["id"]: r for r in results}
    for p in plans:
        res = res_by_id[p["id"]]
        res["source"], res["plan"] = p["source"], p["plan"]
        if p["plan"] != "CONNECT":
            res["created"], res["connected"], res["verify"] = "-", "-", "-"
            continue
        row = rows_by_id[p["id"]]
        log("")
        log("[%s] %s '%s'  <-  %s" % (p["id"], p["ftype"], p["block"], p["source"]))
        gv = global_view(appl)                     # fresh objects for every row
        fb = find_block(appl, p["block"])
        if fb is not None:
            res["created"] = "REUSED"
            log("  block exists - reused")
        else:
            ft = find_ftype(appl, p["ftype"])
            if ft is None:
                res["created"], res["note"] = "FAILED", "function type not in library"
                log("  function type '%s' not found" % p["ftype"])
                continue
            ctypes = items(ft.DataObjectTypes, 10)
            if not ctypes:
                res["created"], res["note"] = "FAILED", "no creatable type under '%s'" % p["ftype"]
                log("  %s" % res["note"])
                continue
            try:
                fb = write_tx(appl, "map " + p["id"], lambda: ft.CreateChild(ctypes[0], p["block"]))
            except Exception as exc:  # noqa: BLE001
                res["created"], res["note"] = "FAILED", short(exc)
                log("  CREATE FAILED: %s" % short(exc))
                continue
            if fb is None or isinstance(fb, str):
                fb = find_block(appl, p["block"])
            if fb is None:
                res["created"], res["note"] = "FAILED", "CreateChild returned nothing"
                log("  %s" % res["note"])
                continue
            if safe(lambda: fb.IsInApplication, None) is False:
                try:
                    write_tx(appl, "in app", lambda: setattr(fb, "IsInApplication", True), rollback=False)
                except Exception as exc:  # noqa: BLE001
                    log("  (IsInApplication not set: %s)" % short(exc)[:100])
            try:
                gv = global_view(appl)
                write_tx(appl, "add view", lambda: gv.Add(fb), rollback=False)
            except Exception as exc:  # noqa: BLE001
                log("  (add to Global view failed: %s)" % short(exc)[:100])
            fb = find_block(appl, p["block"]) or fb
            res["created"] = "CREATED"
            log("  created")
        desc = "%s | pin %s | %s | source %s" % (p["id"], row.get("pin", "?"), row.get("note", ""), p["source"])
        if not set_description(appl, fb, desc):
            log("  (Description not written - cosmetic only)")
        fb = find_block(appl, p["block"]) or fb

        fps = function_ports(fb)
        names = [safe(lambda: c.Name, "?") for c in fps]
        if len(fps) != 1:
            res["connected"] = "SKIPPED"
            res["note"] = "function ports found: %s - need exactly one, send me this log" % (", ".join(names) or "none")
            log("  not connecting: %s" % res["note"])
            for c in walk_all(fb, lambda x: True, 0, 3)[:30]:
                log("    child %-22s roles: %s  PortType=%s" % (safe(lambda: c.Name, "?"), ", ".join(roles(c))[:90], prop(c, "PortType")))
            continue
        fp, target = fps[0], p["target"]
        if safe(lambda: target.Name, "") in connected_names(fp):
            res["connected"] = "ALREADY"
        else:
            try:
                write_tx(appl, "connect " + p["id"], lambda: appl.ConnectObjects(fp, target))
                res["connected"] = "LINKED"
            except Exception as exc:  # noqa: BLE001
                res["connected"] = "FAILED"
                res["note"] = short(exc)
                log("  CONNECT FAILED: %s" % short(exc))
                continue
        ok = safe(lambda: target.Name, "") in connected_names(fp) and safe(lambda: fp.Name, "") in connected_names(target)
        res["verify"] = "PASS" if ok else "FAIL"
        log("  %s -> %s : %s  (%s)" % (names[0], safe(lambda: target.Name), res["connected"], res["verify"]))
        if p["warn"]:
            res["note"] = p["warn"]

    if a.assign:
        section("Channel assignment (project only)")
        sets = channel_sets(appl)
        for p in plans:
            res = res_by_id[p["id"]]
            if p["plan"] != "CONNECT" or res["created"] in ("FAILED", ""):
                continue
            row = rows_by_id[p["id"]]
            want = row.get("channel_set") or CH_PREF.get(row["ftype"])
            fb = find_block(appl, p["block"])
            if fb is None or want is None:
                res["channels"] = "SKIPPED"
                continue
            st, det = assign_channels(appl, fb, want, sets)
            res["channels"] = "%s %s" % (st, det)
            log("%-4s %-14s -> %s : %s %s" % (p["id"], p["block"], want, st, det))

    section("Result")
    for r in results:
        log("%-4s %-14s plan=%-8s created=%-8s connected=%-8s verify=%-5s ch=%-28s %s" % (
            r["id"], r["block"], r["plan"], r["created"], r["connected"], r["verify"], r["channels"][:28], r["note"][:60]))
    log("platform connection state: before=%s after=%s   (must be unchanged)" % (state, safe(lambda: appl.MatchingPlatformConnectionState)))
    if a.save:
        try:
            prj.Save()
            log("Copy '%s' saved. Open it in ConfigurationDesk and look at the Signal Chain." % copy)
        except Exception as exc:  # noqa: BLE001
            log("Save failed: %s" % short(exc))
    else:
        log("Copy NOT saved (add --save to keep it).")
    _write_csv(out_csv, results)
    return _finish(app, a, out_txt, 0)


def _write_csv(path, rows):
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w", newline="", encoding="utf-8-sig") as f:
            w = csv.DictWriter(f, fieldnames=["id", "ftype", "block", "pin", "source", "plan", "created", "connected", "verify", "channels", "note"])
            w.writeheader()
            w.writerows(rows)
        print("CSV saved: %s" % path)
    except OSError as exc:
        print("Could not save CSV: %s" % exc)


def _finish(app, a, out_txt, code):
    if a.launch and not a.keep_open:
        try:
            app.Quit(False)
            log("ConfigurationDesk closed (nothing saved unless --save was given).")
        except Exception as exc:  # noqa: BLE001
            log("Could not close ConfigurationDesk: %s" % short(exc)[:100])
    d._save(out_txt)
    return code


if __name__ == "__main__":
    sys.exit(main())
