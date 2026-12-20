#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
dSPACE Open-Loop Vehicle project - automatic progress checker
==============================================================

What it does
  1. Pops up a window to select your ModelDesk project folder.
  2. Pops up a window to select your ConfigurationDesk project folder.
  3. Pops up a window to select your Simulink model (ASM_VehicleDynamics.slx).
  4. Checks the three folders/files against the project facts configured below
     (test-case scenario + road names, model port blocks, build outputs, ...).
  5. Writes a progress report (HTML + JSON) and opens it in your browser.

Run:   python dspace_progress_report.py
       (Python 3.8+, standard library only - no pip install needed)

Optional (skip the pop-ups):
       python dspace_progress_report.py --modeldesk "C:\\...\\ModelDesk" ^
              --configdesk "C:\\...\\ConfigurationDesk" --model "C:\\...\\ASM_VehicleDynamics.slx"

IMPORTANT - how to read the results
  * The checks are FILE-BASED. They look for your exact names in file names and
    file contents. "NOT FOUND" means "not found in the files", not necessarily
    "not done" (ModelDesk/ConfigurationDesk keep parts of a project in binary
    files).
  * Items a script cannot know (hardware availability, licences, ModelDesk
    "Consistency Valid", ControlDesk state) are in MANUAL_STATUS below. Edit
    them as your project moves on, or pass --manual my_status.json.
  * The script only READS files. It never modifies or connects to anything.
"""
from __future__ import annotations

import argparse
import datetime as dt
import html
import json
import re
import sys
import webbrowser
import zipfile
import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path

# =============================================================================
# CONFIGURATION  -  edit this section if your names change
# =============================================================================
PROJECT_INFO = {
    "title": "Open-Loop Vehicle Control and Virtual Validation Platform (dSPACE SCALEXIO)",
    "modeldesk_project": "MOD_Vehicle_Final",
    "modeldesk_artifact": "VehicleDynamics_006",
    "controldesk_project": "CD_Vehicle",
    "configdesk_project": "Project_002",
    "configdesk_application": "Application_001",
    "model_name": "ASM_VehicleDynamics",
}

# Exact scenario / road names taken from the project documentation (28 Nov 2026).
# "maneuvers": add the exact ModelDesk maneuver names here if they differ from
# the scenario names (e.g. ["Velocity_Maneuver_TC01"]); they will be searched too.
TEST_CASES = [
    {
        "id": "TC01", "title": "Steering",
        "scenario": "Video_traffic_Scenario",
        "road": "HandlingTrack_11.rd",
        "maneuvers": [],
        "note": "60 s relative-velocity maneuver; steering 0 deg 0-9 s, +5 deg 10-15 s, "
                "0 deg 16-29 s, -5 deg 30-35 s, 0 deg 36-60 s (TC01_Steering_Angle_Table.xlsx)",
    },
    {
        "id": "TC02", "title": "Acceleration",
        "scenario": "Scenario_for_Acceleration",
        "road": "Road_for_Accln_&_Brake.rd",
        "scenario_alt": ["Scenario_for_Accleration"],   # spelling used in the ModelDesk pool / run sheet
        "maneuvers": [],
        "note": "60 s velocity profile reaching 60 km/h",
    },
    {
        "id": "TC03", "title": "Braking",
        "scenario": "Scenario_for_brake",
        "road": "Road_for_Accln_&_Brake.rd",
        "maneuvers": [],
        "note": "0->60 km/h in 10 s, hold to 20 s, decelerate to 8 km/h at 33 s, 0 at 41 s, hold to 60 s",
    },
]

MODEL_PORT_BLOCKS = ["StartSystem", "TorqueManager", "Driver", "VehicleDynamics"]
EXPECTED_TOP_SUBSYSTEMS = ["DomainControl", "Driver", "VehicleDynamics", "AnimationInterface"]
DRIVER_OUTPUTS = [
    "Pos_AccPedal[%]", "Pos_BrakePedal[%]", "Pos_ClutchPedal[%]", "Gear[]",
    "SelectorLever[-3T,-2P,-1R,0N,1D]", "Angle_SteeringWheel[deg]",
    "v_x_Ref[km/h]", "a_x_Ref[m/s2]", "a_y_Ref[m/s2]",
]
BRAKE_PATH_BLOCKS = [
    "GEAR_SHIFTER", "Filter_And_General_Calculations", "Control_ManualTransmission",
    "Accelerator_And_Brake_Pedals", "Pedals_Scaling_and_Final", "Pedals_Scaling",
    "Sat_Brake[0_100]", "SPEED_PROFILER",
]
EXPECTED_PERIODIC_TASK = "Periodic Task 1"

# Items a script cannot detect. Status values:
#   DONE | PARTIAL | IN PROGRESS | NOT STARTED | BLOCKED
MANUAL_STATUS = [
    {"area": "Planning", "item": "Scope, objectives and architecture defined",
     "status": "DONE", "detail": "Scope document + project documentation Rev 1.1"},
    {"area": "ASM / MATLAB", "item": "Variant initialisation (go) and offline Simulink run",
     "status": "DONE", "detail": "go('simmode','PC','VehicleDynamics','MidSizeCarBrkHydBasic') + sim() OK"},
    {"area": "ASM / MATLAB", "item": "Offline plots: reference vs actual speed vs brake pedal (TC01-TC03)",
     "status": "PARTIAL", "detail": "Reference/actual mismatch still to be explained (driver speed controller?)"},
    {"area": "ModelDesk", "item": "Scenario consistency check = Valid (TC01-TC03)",
     "status": "DONE", "detail": "Confirmed in project documentation"},
    {"area": "ConfigurationDesk", "item": "Processing unit (SCALEXIO) assigned to application",
     "status": "NOT STARTED", "detail": "Hardware reported available on 12 Dec 2026 - assign only the free unit"},
    {"area": "ConfigurationDesk", "item": "Signal Chain / external device mapping",
     "status": "NOT STARTED", "detail": "Needs device topology (VIRYA) and compatible OUT->IN port pairs"},
    {"area": "Licensing", "item": "Bus Manager licence valid (CAN / CAN FD Restbus)",
     "status": "BLOCKED", "detail": "Licence reported expired; request renewal for release 2026-A"},
    {"area": "ControlDesk", "item": "Platform added, matching .sdf imported, .rta loaded",
     "status": "IN PROGRESS", "detail": ".sdf must come from the same ConfigurationDesk build as the .rta, "
                                         "imported from OUTSIDE the ControlDesk project folder"},
    {"area": "ControlDesk", "item": "MF4 recording of measured signals on hardware",
     "status": "NOT STARTED", "detail": "Recorder 1 prepared offline (1 ms, MF4 4.1)"},
    {"area": "Integration", "item": "VIRYA DBW / ROS2 gateway and safe low-speed test (<= 1.39 m/s)",
     "status": "NOT STARTED", "detail": "Architecture only; never send 60 km/h scenarios to the vehicle"},
]

SCORE = {"DONE": 1.0, "PARTIAL": 0.5, "IN PROGRESS": 0.5}
SKIP_EXT = {".png", ".jpg", ".jpeg", ".gif", ".bmp", ".mp4", ".avi", ".mov", ".exe", ".dll",
            ".pdf", ".zip", ".7z", ".mf4", ".mat"}


# =============================================================================
# helpers
# =============================================================================
def row(area, item, status, detail="", source="auto"):
    return {"area": area, "item": item, "status": status, "detail": detail, "source": source}


def variants(name: str):
    """Spelling variants to search for (with/without extension, XML-escaped &)."""
    stem = re.sub(r"\.[A-Za-z0-9]{1,5}$", "", name)
    out = {name, name.replace("&", "&amp;"), stem, stem.replace("&", "&amp;")}
    return sorted((v for v in out if v), key=len, reverse=True)


class FolderIndex:
    """Index of one project folder with a single-pass name + content search."""

    def __init__(self, root: Path, max_bytes: int = 40_000_000):
        self.root = Path(root)
        self.max_bytes = max_bytes
        entries = list(self.root.rglob("*"))
        self.files = [p for p in entries if p.is_file()]
        self.dirs = [p for p in entries if p.is_dir()]

    def scan(self, groups: dict):
        """groups: {key: [variants]} -> {key: {'names': [...], 'content': [...]}}"""
        res = {k: {"names": [], "content": []} for k in groups}
        low = {k: [v.lower() for v in vs] for k, vs in groups.items()}
        enc = {k: [(v.encode("utf-8"), v.encode("utf-16le")) for v in vs] for k, vs in low.items()}
        for d in self.dirs:  # folder names count as name matches too
            rel_l = str(d.relative_to(self.root)).lower()
            for k, vs in low.items():
                if len(res[k]["names"]) < 5 and any(v in rel_l for v in vs):
                    res[k]["names"].append(str(d.relative_to(self.root)))
        for p in self.files:
            rel = str(p.relative_to(self.root))
            rel_l = rel.lower()
            for k, vs in low.items():
                if len(res[k]["names"]) < 5 and any(v in rel_l for v in vs):
                    res[k]["names"].append(rel)
            if p.suffix.lower() in SKIP_EXT:
                continue
            try:
                if p.stat().st_size > self.max_bytes:
                    continue
                data = p.read_bytes().lower()
            except OSError:
                continue
            for k, pairs in enc.items():
                if len(res[k]["content"]) < 5 and any(a in data or b in data for a, b in pairs):
                    res[k]["content"].append(rel)
        return res

    def by_ext(self, *exts):
        exts = {e.lower() for e in exts}
        return [p for p in self.files if p.suffix.lower() in exts]


def found(r):
    return bool(r["names"] or r["content"])


def where(r):
    hits = r["names"] + [c for c in r["content"] if c not in r["names"]]
    return "; ".join(hits[:3]) + (" ..." if len(hits) > 3 else "")


def fmt_time(p: Path):
    return dt.datetime.fromtimestamp(p.stat().st_mtime).strftime("%d %b %Y %H:%M")


# =============================================================================
# 1) ModelDesk folder
# =============================================================================
def check_modeldesk(root: Path):
    rows, extra = [], {}
    idx = FolderIndex(root)
    groups = {
        "project": variants(PROJECT_INFO["modeldesk_project"]),
        "artifact": variants(PROJECT_INFO["modeldesk_artifact"]),
        "instr": ["Instrumentation"],
        "cdproj": variants(PROJECT_INFO["controldesk_project"]),
    }
    for tc in TEST_CASES:
        groups[tc["id"] + "_scn"] = variants(tc["scenario"])
        groups[tc["id"] + "_road"] = variants(tc["road"])
        for i, a in enumerate(tc.get("scenario_alt", [])):
            groups[f'{tc["id"]}_scnalt{i}'] = variants(a)
        for i, a in enumerate(tc.get("road_alt", [])):
            groups[f'{tc["id"]}_roadalt{i}'] = variants(a)
        for i, m in enumerate(tc.get("maneuvers", [])):
            groups[f'{tc["id"]}_man{i}'] = variants(m)
    res = idx.scan(groups)

    extra["modeldesk_files"] = len(idx.files)
    extra["road_files"] = [str(p.relative_to(idx.root)) for p in idx.by_ext(".rd")][:30]
    A = "ModelDesk"
    rows.append(row(A, f'Project "{PROJECT_INFO["modeldesk_project"]}" present',
                    "DONE" if found(res["project"]) else "NOT FOUND", where(res["project"])))
    rows.append(row(A, f'Artifact "{PROJECT_INFO["modeldesk_artifact"]}" present',
                    "DONE" if found(res["artifact"]) else "NOT FOUND", where(res["artifact"])))
    rows.append(row(A, "ControlDesk instrumentation generated inside ModelDesk project",
                    "DONE" if found(res["instr"]) and found(res["cdproj"]) else
                    ("PARTIAL" if found(res["instr"]) or found(res["cdproj"]) else "NOT FOUND"),
                    where(res["instr"]) or where(res["cdproj"])))
    for tc in TEST_CASES:
        s, r = res[tc["id"] + "_scn"], res[tc["id"] + "_road"]
        for i in range(len(tc.get("scenario_alt", []))):
            if not found(s) and found(res[f'{tc["id"]}_scnalt{i}']):
                s = res[f'{tc["id"]}_scnalt{i}']
        for i in range(len(tc.get("road_alt", []))):
            if not found(r) and found(res[f'{tc["id"]}_roadalt{i}']):
                r = res[f'{tc["id"]}_roadalt{i}']
        man_ok = [found(res[f'{tc["id"]}_man{i}']) for i in range(len(tc.get("maneuvers", [])))]
        parts = [found(s), found(r)] + man_ok
        status = "DONE" if all(parts) else ("PARTIAL" if any(parts) else "NOT FOUND")
        detail = (f'scenario "{tc["scenario"]}": {"found" if found(s) else "NOT found"}; '
                  f'road "{tc["road"]}": {"found" if found(r) else "NOT found"}')
        for i, m in enumerate(tc.get("maneuvers", [])):
            detail += f'; maneuver "{m}": {"found" if man_ok[i] else "NOT found"}'
        rows.append(row(A, f'{tc["id"]} {tc["title"]} - scenario + road present', status, detail))
    return rows, extra


# =============================================================================
# 2) ConfigurationDesk folder
# =============================================================================
def check_configdesk(root: Path):
    rows, extra = [], {}
    idx = FolderIndex(root)
    groups = {
        "project": variants(PROJECT_INFO["configdesk_project"]),
        "app": variants(PROJECT_INFO["configdesk_application"]),
        "model": variants(PROJECT_INFO["model_name"]),
        "task": [EXPECTED_PERIODIC_TASK],
        "noproc": ["No processing unit assigned"],
        "lic": ["Bus Manager"],
    }
    for b in MODEL_PORT_BLOCKS:
        groups["mpb_" + b] = [b]
    res = idx.scan(groups)

    A = "ConfigurationDesk"
    extra["configdesk_files"] = len(idx.files)
    rows.append(row(A, f'Project "{PROJECT_INFO["configdesk_project"]}" present',
                    "DONE" if found(res["project"]) else "NOT FOUND", where(res["project"])))
    rows.append(row(A, f'Application "{PROJECT_INFO["configdesk_application"]}" present',
                    "DONE" if found(res["app"]) else "NOT FOUND", where(res["app"])))
    rows.append(row(A, f'Model "{PROJECT_INFO["model_name"]}" imported (topology)',
                    "DONE" if found(res["model"]) else "NOT FOUND", where(res["model"])))
    hits = {b: found(res["mpb_" + b]) for b in MODEL_PORT_BLOCKS}
    n = sum(hits.values())
    rows.append(row(A, "Model Port Blocks: " + ", ".join(MODEL_PORT_BLOCKS),
                    "DONE" if n == len(hits) else ("PARTIAL" if n else "NOT FOUND"),
                    ", ".join(f'{b}={"yes" if h else "no"}' for b, h in hits.items())
                    + "  (name match only - confirm in the Model-Function view)"))
    rows.append(row(A, f'{EXPECTED_PERIODIC_TASK} (1 ms) configured',
                    "DONE" if found(res["task"]) else "NOT FOUND", where(res["task"])))

    # build artifacts
    arts = {e: idx.by_ext(e) for e in (".rta", ".sdf", ".osa", ".map", ".trc")}
    pairs = [(r, r.with_suffix(".sdf")) for r in arts[".rta"] if r.with_suffix(".sdf").exists()]
    veos = [(o, o.with_suffix(".sdf")) for o in arts[".osa"] if o.with_suffix(".sdf").exists()]
    extra["build_artifacts"] = {e: [str(p.relative_to(idx.root)) + "  (" + fmt_time(p) + ")" for p in v][:10]
                                for e, v in arts.items()}
    if pairs:
        newest = max(pairs, key=lambda t: t[0].stat().st_mtime)
        rows.append(row(A, "Build output: matching .rta + .sdf pair (real-time application)", "DONE",
                        f'{newest[0].name} + {newest[1].name}, built {fmt_time(newest[0])}'))
    elif veos:
        newest = max(veos, key=lambda t: t[0].stat().st_mtime)
        rows.append(row(A, "Build output: offline (.osa + .sdf) application", "PARTIAL",
                        f'{newest[0].name}, built {fmt_time(newest[0])} - not a SCALEXIO .rta'))
    elif arts[".rta"] or arts[".sdf"]:
        rows.append(row(A, "Build output: matching .rta + .sdf pair", "PARTIAL",
                        "Only one of the two files found - rebuild so both come from the same build"))
    else:
        rows.append(row(A, "Build output: matching .rta + .sdf pair", "NOT FOUND",
                        "No .rta/.sdf in this folder - build not completed yet"))
    rows.append(row(A, 'Old blocker text "No processing unit assigned" in logs',
                    "BLOCKED" if found(res["noproc"]) else "DONE",
                    (where(res["noproc"]) + "  (may be an old log - check its date)")
                    if found(res["noproc"]) else "not present in this folder"))
    return rows, extra


# =============================================================================
# 3) Simulink model (.slx)
# =============================================================================
def analyze_slx(path: Path):
    rows, info = [], {"path": str(path)}
    A = "Simulink model"
    try:
        z = zipfile.ZipFile(path)
    except (zipfile.BadZipFile, OSError) as e:
        rows.append(row(A, "Open model archive", "NOT FOUND", f"Cannot open as .slx: {e}"))
        return rows, info

    names = z.namelist()
    sys_files = sorted(n for n in names if n.startswith("simulink/systems/") and n.endswith(".xml"))
    btypes, top_subs, top_blocks = Counter(), [], 0
    n_blocks = n_sub = n_links = n_modelref = 0

    needles = {}
    for lab in DRIVER_OUTPUTS:
        stem = lab.split("[")[0]
        needles["drv:" + lab] = [lab.lower()] + ([stem.lower()] if stem != "Gear" else [])
    for b in BRAKE_PATH_BLOCKS:
        needles["brk:" + b] = [b.lower()]
    for b in EXPECTED_TOP_SUBSYSTEMS:
        needles["top:" + b] = [b.lower()]
    seen = set()

    for n in sys_files:
        try:
            data = z.read(n)
        except Exception:
            continue
        low = data.lower()
        for k, vs in needles.items():
            if k not in seen and any(v.encode("utf-8") in low or v.replace("&", "&amp;").encode("utf-8") in low
                                     for v in vs):
                seen.add(k)
        try:
            root = ET.fromstring(data)
        except ET.ParseError:
            continue
        is_root = n.endswith("system_root.xml")
        for blk in root.iter("Block"):
            bt = blk.get("BlockType", "?")
            btypes[bt] += 1
            n_blocks += 1
            if bt == "SubSystem":
                n_sub += 1
            if bt == "ModelReference":
                n_modelref += 1
            if any(p.get("Name") == "SourceBlock" for p in blk.findall("P")):
                n_links += 1
            if is_root:
                top_blocks += 1
                if bt == "SubSystem":
                    top_subs.append(blk.get("Name", "?").replace("\n", " "))

    info.update(blocks=n_blocks, subsystems=n_sub, library_links=n_links, model_refs=n_modelref,
                top_subsystems=top_subs, top_level_blocks=top_blocks,
                block_types=btypes.most_common(12), system_files=len(sys_files))

    rows.append(row(A, "Model archive readable", "DONE",
                    f"{path.name}: {n_blocks} blocks, {n_sub} subsystems, {len(sys_files)} system files"))
    exp_ok = [s for s in EXPECTED_TOP_SUBSYSTEMS if s in top_subs or ("top:" + s) in seen]
    rows.append(row(A, "Top-level subsystems: " + ", ".join(EXPECTED_TOP_SUBSYSTEMS),
                    "DONE" if len(exp_ok) == len(EXPECTED_TOP_SUBSYSTEMS) else
                    ("PARTIAL" if exp_ok else "NOT FOUND"),
                    "top-level subsystems found: " + (", ".join(top_subs[:12]) or "none")))
    drv_ok = [lab for lab in DRIVER_OUTPUTS if ("drv:" + lab) in seen]
    rows.append(row(A, f"Driver outputs present ({len(DRIVER_OUTPUTS)} expected)",
                    "DONE" if len(drv_ok) == len(DRIVER_OUTPUTS) else ("PARTIAL" if drv_ok else "NOT FOUND"),
                    f"{len(drv_ok)}/{len(DRIVER_OUTPUTS)} found; missing: "
                    + (", ".join(l for l in DRIVER_OUTPUTS if l not in drv_ok) or "none")))
    brk_ok = [b for b in BRAKE_PATH_BLOCKS if ("brk:" + b) in seen]
    rows.append(row(A, "Brake-pedal processing path blocks",
                    "DONE" if len(brk_ok) == len(BRAKE_PATH_BLOCKS) else ("PARTIAL" if brk_ok else "NOT FOUND"),
                    f"{len(brk_ok)}/{len(BRAKE_PATH_BLOCKS)} found; missing: "
                    + (", ".join(b for b in BRAKE_PATH_BLOCKS if b not in brk_ok) or "none")))

    # solver settings
    solver = {}
    for n in (x for x in names if re.search(r"configSet\d*\.xml$", x)):
        try:
            for p in ET.fromstring(z.read(n)).iter("P"):
                if p.get("Name") in ("SolverType", "Solver", "FixedStep", "StartTime", "StopTime") \
                        and p.get("Name") not in solver:
                    solver[p.get("Name")] = (p.text or "").strip()
        except ET.ParseError:
            pass
    info["solver"] = solver
    if solver:
        ok = solver.get("SolverType", "").lower().startswith("fixed") and solver.get("Solver", "") == "ode1"
        rows.append(row(A, "Solver: fixed-step ode1, 60 s run",
                        "DONE" if ok else "PARTIAL",
                        ", ".join(f"{k}={v}" for k, v in solver.items())))
    else:
        rows.append(row(A, "Solver settings readable", "NOT FOUND", "configSet xml not found in archive"))

    # MATLAB release
    rel = ""
    for n in (x for x in names if x.startswith("metadata/")):
        m = re.search(rb"R20\d\d[ab]", z.read(n))
        if m:
            rel = m.group(0).decode()
            break
    info["saved_with"] = rel
    rows.append(row(A, "Saved with MATLAB R2026a", "DONE" if rel == "R2026a" else ("PARTIAL" if rel else "INFO"),
                    f"release found in file: {rel or 'unknown'}"))
    return rows, info


# =============================================================================
# report
# =============================================================================
def score(rows):
    scored = [r for r in rows if r["status"] != "INFO"]
    if not scored:
        return 0.0
    return 100.0 * sum(SCORE.get(r["status"], 0.0) for r in scored) / len(scored)


def next_actions(rows):
    out = []
    order = {"BLOCKED": 0, "NOT FOUND": 1, "PARTIAL": 2, "IN PROGRESS": 3, "NOT STARTED": 4}
    for r in sorted((r for r in rows if r["status"] in order), key=lambda r: order[r["status"]]):
        out.append(f'[{r["status"]}] {r["area"]}: {r["item"]}' + (f' - {r["detail"]}' if r["detail"] else ""))
    return out


CSS = """
:root{--bg:#f6f8fb;--card:#fff;--text:#16212e;--muted:#5b6b7d;--line:#dbe3ec;--accent:#1f4e79;
--done:#1b7f4b;--part:#b7791f;--bad:#c0392b;--block:#8e2b2b;--info:#52606d}
@media(prefers-color-scheme:dark){:root{--bg:#10171f;--card:#18222d;--text:#e6edf5;--muted:#9fb0c3;--line:#2b3a4a;
--accent:#6fb1ea;--done:#4cc38a;--part:#e0b04a;--bad:#ef7b6e;--block:#ff8f8f;--info:#9fb0c3}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--text);
font:15px/1.5 -apple-system,Segoe UI,Roboto,Helvetica,Arial,sans-serif}
main{max-width:1000px;margin:0 auto;padding:24px 16px 60px}
h1{font-size:1.5rem;margin:0 0 4px}h2{font-size:1.15rem;margin:28px 0 10px;color:var(--accent)}
.sub{color:var(--muted);margin:0 0 18px}.card{background:var(--card);border:1px solid var(--line);
border-radius:10px;padding:16px;margin-bottom:14px}
.big{font-size:2.4rem;font-weight:700;color:var(--accent)}
.bar{height:10px;background:var(--line);border-radius:6px;overflow:hidden}
.bar>i{display:block;height:100%;background:var(--accent)}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(210px,1fr));gap:10px}
table{width:100%;border-collapse:collapse}th,td{text-align:left;padding:7px 8px;border-bottom:1px solid var(--line);
vertical-align:top;font-size:.9rem}th{color:var(--muted);font-weight:600}
.b{display:inline-block;padding:1px 8px;border-radius:10px;font-size:.75rem;font-weight:700;color:#fff;white-space:nowrap}
.DONE{background:var(--done)}.PARTIAL,.IN-PROGRESS{background:var(--part)}
.NOT-FOUND,.NOT-STARTED{background:var(--bad)}.BLOCKED{background:var(--block)}.INFO{background:var(--info)}
.note{color:var(--muted);font-size:.85rem}.tag{font-size:.7rem;color:var(--muted)}
code{background:var(--line);padding:0 4px;border-radius:4px}ul{margin:6px 0;padding-left:20px}
@media(max-width:600px){th:nth-child(4),td:nth-child(4){display:none}}
"""


def badge(s):
    return f'<span class="b {s.replace(" ", "-")}">{html.escape(s)}</span>'


def build_html(meta, sections, all_rows, extras):
    e = html.escape
    overall = score(all_rows)
    areas = []
    for r in all_rows:
        if r["area"] not in areas:
            areas.append(r["area"])
    parts = [f"<!doctype html><html lang='en'><head><meta charset='utf-8'>"
             f"<meta name='viewport' content='width=device-width,initial-scale=1'>"
             f"<title>Project Progress Report</title><style>{CSS}</style></head><body><main>",
             f"<h1>{e(PROJECT_INFO['title'])}</h1>",
             f"<p class='sub'>Progress report generated {e(meta['when'])}</p>",
             "<div class='card'><div class='grid'>"
             f"<div><div class='note'>Overall progress</div><div class='big'>{overall:.0f}%</div>"
             f"<div class='bar'><i style='width:{overall:.0f}%'></i></div></div>"]
    for a in areas:
        rs = [r for r in all_rows if r["area"] == a]
        sc = score(rs)
        parts.append(f"<div><div class='note'>{e(a)} ({len(rs)} checks)</div><b>{sc:.0f}%</b>"
                     f"<div class='bar'><i style='width:{sc:.0f}%'></i></div></div>")
    parts.append("</div></div>")

    parts.append("<div class='card note'><b>Inputs analysed</b><ul>"
                 + "".join(f"<li>{e(k)}: <code>{e(v)}</code></li>" for k, v in meta["inputs"].items())
                 + "</ul>File-based checks only: <i>NOT FOUND</i> means not found in the files, not necessarily "
                   "not done. Items marked <span class='tag'>manual</span> come from the MANUAL_STATUS list in the "
                   "script.</div>")

    parts.append("<h2>Test cases (exact names searched)</h2><div class='card'><table><tr><th>ID</th><th>Test</th>"
                 "<th>Scenario</th><th>Road</th></tr>")
    for tc in TEST_CASES:
        parts.append(f"<tr><td>{tc['id']}</td><td>{e(tc['title'])}<div class='note'>{e(tc['note'])}</div></td>"
                     f"<td><code>{e(tc['scenario'])}</code></td><td><code>{e(tc['road'])}</code></td></tr>")
    parts.append("</table></div>")

    for title, rs in sections:
        if not rs:
            continue
        parts.append(f"<h2>{e(title)}</h2><div class='card'><table><tr><th>Check</th><th>Status</th>"
                     "<th>Evidence / detail</th><th>Src</th></tr>")
        for r in rs:
            parts.append(f"<tr><td>{e(r['item'])}</td><td>{badge(r['status'])}</td><td>{e(r['detail'])}</td>"
                         f"<td class='tag'>{e(r['source'])}</td></tr>")
        parts.append("</table></div>")

    sim = extras.get("simulink")
    if sim and "blocks" in sim:
        parts.append("<h2>Simulink model details</h2><div class='card'>"
                     f"<p>{sim['blocks']} blocks, {sim['subsystems']} subsystems, {sim['library_links']} "
                     f"library-linked blocks, {sim['model_refs']} model references.</p>"
                     f"<p>Top-level subsystems: {e(', '.join(sim['top_subsystems']) or 'none')}</p>"
                     "<p>Most common block types: "
                     + e(", ".join(f"{k} ({v})" for k, v in sim["block_types"])) + "</p></div>")
    for key, label in (("modeldesk", "ModelDesk folder"), ("configdesk", "ConfigurationDesk folder")):
        d = extras.get(key)
        if d:
            lines = []
            for k, v in d.items():
                if isinstance(v, dict):
                    for kk, vv in v.items():
                        if vv:
                            lines.append(f"<li><b>{e(kk)}</b>: {e('; '.join(vv))}</li>")
                elif isinstance(v, list):
                    if v:
                        lines.append(f"<li><b>{e(k)}</b>: {e('; '.join(v))}</li>")
                else:
                    lines.append(f"<li><b>{e(k)}</b>: {e(str(v))}</li>")
            parts.append(f"<h2>{label} - extra info</h2><div class='card'><ul>{''.join(lines)}</ul></div>")

    acts = next_actions(all_rows)
    parts.append("<h2>Open items / suggested next actions</h2><div class='card'><ul>"
                 + ("".join(f"<li>{e(a)}</li>" for a in acts) or "<li>Nothing outstanding.</li>")
                 + "</ul></div>")
    parts.append("<div class='card note'><b>Safety reminder:</b> the ModelDesk scenarios use a 60 km/h reference. "
                 "Never send them to the physical VIRYA vehicle (manual maximum 1.39 m/s). Before loading an "
                 "application on a shared SCALEXIO, confirm no other team's application is running.</div>")
    parts.append("</main></body></html>")
    return "".join(parts)


# =============================================================================
# pop-up windows
# =============================================================================
class Picker:
    def __init__(self):
        self.tk = None
        try:
            import tkinter as tk
            from tkinter import filedialog, messagebox
            self.tk = tk.Tk()
            self.tk.withdraw()
            self.tk.attributes("-topmost", True)
            self.fd, self.mb = filedialog, messagebox
        except Exception:
            self.tk = None

    def folder(self, step, text):
        if self.tk:
            self.mb.showinfo(step, text, parent=self.tk)
            p = self.fd.askdirectory(title=f"{step}: {text}", parent=self.tk)
        else:
            p = input(f"{step}: {text}\n  path (blank = skip): ").strip().strip('"')
        return Path(p) if p else None

    def file(self, step, text):
        if self.tk:
            self.mb.showinfo(step, text, parent=self.tk)
            p = self.fd.askopenfilename(title=f"{step}: {text}", parent=self.tk,
                                        filetypes=[("Simulink model", "*.slx"), ("All files", "*.*")])
        else:
            p = input(f"{step}: {text}\n  path (blank = skip): ").strip().strip('"')
        return Path(p) if p else None

    def close(self):
        if self.tk:
            self.tk.destroy()


# =============================================================================
# main
# =============================================================================
def main():
    ap = argparse.ArgumentParser(description="dSPACE project progress report")
    ap.add_argument("--modeldesk", help="ModelDesk project folder")
    ap.add_argument("--configdesk", help="ConfigurationDesk project folder")
    ap.add_argument("--model", help="Simulink model (.slx)")
    ap.add_argument("--manual", help="JSON file replacing MANUAL_STATUS")
    ap.add_argument("--out", help="output folder for the report")
    ap.add_argument("--no-open", action="store_true", help="do not open the report in the browser")
    a = ap.parse_args()

    manual = MANUAL_STATUS
    if a.manual:
        manual = json.loads(Path(a.manual).read_text(encoding="utf-8"))

    pk = Picker() if not (a.modeldesk and a.configdesk and a.model) else None
    md = Path(a.modeldesk) if a.modeldesk else (pk.folder("Step 1 of 3", "Select your ModelDesk project folder") if pk else None)
    cd = Path(a.configdesk) if a.configdesk else (pk.folder("Step 2 of 3", "Select your ConfigurationDesk project folder") if pk else None)
    sl = Path(a.model) if a.model else (pk.file("Step 3 of 3", "Select your Simulink model (ASM_VehicleDynamics.slx)") if pk else None)
    if pk:
        pk.close()

    inputs, sections, extras = {}, [], {}
    if md and md.is_dir():
        print("Analysing ModelDesk folder ...")
        rs, ex = check_modeldesk(md)
        sections.append(("ModelDesk (auto-checked)", rs)); extras["modeldesk"] = ex
        inputs["ModelDesk folder"] = str(md)
    else:
        print("ModelDesk folder skipped.")
    if cd and cd.is_dir():
        print("Analysing ConfigurationDesk folder ...")
        rs, ex = check_configdesk(cd)
        sections.append(("ConfigurationDesk (auto-checked)", rs)); extras["configdesk"] = ex
        inputs["ConfigurationDesk folder"] = str(cd)
    else:
        print("ConfigurationDesk folder skipped.")
    if sl and sl.is_file():
        print("Analysing Simulink model ...")
        rs, ex = analyze_slx(sl)
        sections.append(("Simulink model (auto-checked)", rs)); extras["simulink"] = ex
        inputs["Simulink model"] = str(sl)
    else:
        print("Simulink model skipped.")

    man_rows = [row(m["area"], m["item"], m["status"], m.get("detail", ""), "manual") for m in manual]
    sections.append(("Items that cannot be auto-detected (manual status)", man_rows))
    all_rows = [r for _, rs in sections for r in rs]

    now = dt.datetime.now()
    meta = {"when": now.strftime("%d %B %Y, %H:%M"), "inputs": inputs or {"(none selected)": "-"}}
    out_dir = Path(a.out) if a.out else Path.home() / "Documents" / "dSPACE_Progress_Reports"
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = now.strftime("%Y%m%d_%H%M")
    html_path = out_dir / f"progress_report_{stamp}.html"
    json_path = out_dir / f"progress_report_{stamp}.json"
    html_path.write_text(build_html(meta, sections, all_rows, extras), encoding="utf-8")
    json_path.write_text(json.dumps({"generated": meta["when"], "overall_percent": round(score(all_rows), 1),
                                     "inputs": inputs, "rows": all_rows}, indent=2), encoding="utf-8")
    print(f"\nOverall progress: {score(all_rows):.0f}%")
    print(f"Report: {html_path}\nData:   {json_path}")
    if not a.no_open:
        webbrowser.open(html_path.as_uri())


if __name__ == "__main__":
    sys.exit(main())
