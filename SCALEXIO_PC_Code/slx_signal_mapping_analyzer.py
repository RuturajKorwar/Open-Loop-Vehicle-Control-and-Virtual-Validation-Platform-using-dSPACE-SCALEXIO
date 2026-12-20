#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
slx_signal_mapping_analyzer.py
==============================
In-depth, READ-ONLY analysis of a Simulink .slx model (built for the dSPACE ASM
vehicle-dynamics model) to prepare:

  1. ConfigurationDesk signal mapping  (which model ports exist, which ones need
     hardware I/O, which function block family, which VCU pin / CAN message,
     scaling, status and blockers)
  2. ControlDesk data logging           (which signals to record for TC01-TC03,
     where they live in the model, whether they are visible to the .sdf)
  3. Real-time readiness of the model   (solver, sample times, blocks that do not
     belong on a SCALEXIO, S-functions, Goto/From, library links, parameters)

Nothing is written into your dSPACE projects.  Only the .slx (a zip of XML files)
and, optionally, a .sdf file and a ConfigurationDesk folder are READ.

Standard library only (Python 3.8+).  tkinter is used for the pop-up pickers and
is optional (the script falls back to the console).

Typical use (Windows):
    python slx_signal_mapping_analyzer.py
        -> pop-ups: pick the .slx, then (optional) the .sdf, then (optional) the
           ConfigurationDesk project folder.  A report opens in the browser.

Command line:
    python slx_signal_mapping_analyzer.py --slx ASM_VehicleDynamics.slx
        [--sdf path\\to\\build\\ASM_VehicleDynamics.sdf]
        [--configdesk "C:\\...\\ConfigurationDesk\\2026-A (26.2)\\Project_002"]
        [--out C:\\Temp\\slx_analysis] [--depth 3] [--max-rows 1500]
        [--no-gui] [--no-open]

Outputs (folder <out>\\<model>_<timestamp>):
    analysis_report.html      main report (open in a browser)
    signal_catalog.csv        every interface signal found, with bucket
    mapping_plan.csv          ConfigurationDesk mapping plan (open in Excel)
    logging_plan.csv          ControlDesk signals to record per test case
    function_bom.csv          function blocks you will need (bill of materials)
    port_inventory.csv        every Inport/Outport block in the whole model
    hierarchy.csv / .dot      subsystem tree (Graphviz optional)
    issues.csv                findings with severity
    analysis.json             everything, machine readable
    post_process_mf4_template.py   template to evaluate the MF4 recordings

IMPORTANT HONESTY NOTES
  * An .slx stores only NON-default values.  A port without data type / width /
    sample time in the file is "inherit" - the compiled value (usually Float64,
    width 1, 1 ms) is only known to Simulink / ConfigurationDesk.
  * ConfigurationDesk builds its Model Port Blocks from the model interface; this
    script finds *candidates* by name and structure.  Always confirm against the
    Model-Function view in ConfigurationDesk.
  * Mapping rules (pins, scaling, CAN IDs) come from the project report
    (SDP_CIM_11_Report) and are marked "verify against the VCU datasheet / DBC".
  * Whether a signal is visible in ControlDesk depends on the build's variable
    description (.sdf).  Pass --sdf to check this for real.
"""
from __future__ import annotations

import argparse
import collections
import csv
import datetime as dt
import html
import json
import os
import re
import sys
import time
import webbrowser
import zipfile
import xml.etree.ElementTree as ET
from pathlib import Path

# =============================================================================
# 0. PROJECT CONFIGURATION  (edit freely)
# =============================================================================
PROJECT = {
    "title": "Open-Loop Vehicle Control and Virtual Validation Platform (dSPACE SCALEXIO)",
    "modeldesk_project": "MOD_Vehicle_Final",
    "modeldesk_artifact": "VehicleDynamics_006",
    "controldesk_project": "CD_Vehicle",
    "configdesk_project": "Project_002",
    "configdesk_application": "Application_001",
    "model_name": "ASM_VehicleDynamics",
    "release": "dSPACE 2026-A, MATLAB R2026a",
}

# Model Port Blocks shown in ConfigurationDesk (Project_002 / Application_001)
MODEL_PORT_BLOCKS = ["StartSystem", "TorqueManager", "Driver", "VehicleDynamics"]

# Hardware as documented in the project report (Table 2.2)
HARDWARE = {
    "can_board": "DS6342", "can_slot": 15, "can_channel": "CAN1, channel 1",
    "io_board": "DS6101", "io_slot": 16,
    "task": "Periodic Task 1 - 1 ms, priority 40, 0 accepted overruns",
}

# Status switches that change the status column of the mapping plan.
BUS_MANAGER_LICENCE_OK = False        # licence reported expired for release 2026-A
PROCESSING_UNIT_ASSIGNED = False      # set True after you assign the free SCALEXIO unit
TASK_RATE_S = 0.001                   # 1 ms task

# Test cases: exact names from the project (ModelDesk).  "maneuver": M1 (report Fig 3.3-3.5)
TEST_CASES = [
    {"id": "TC01", "title": "Steering", "scenario": "Video_traffic_Scenario",
     "scenario_alias": ["Scenario_for_Steering"],
     "road": "HandlingTrack_11.rd", "maneuver": "M1", "file_tag": "TC01_Steering",
     "purpose": "Response to +5 deg (10-16 s) and -5 deg (30-36 s) steering pulses, 60 s",
     "roles": ["steer", "yaw", "ay", "vx", "slip", "wheel"]},
    {"id": "TC02", "title": "Acceleration", "scenario": "Scenario_for_Acceleration",
     "scenario_alias": ["Scenario_for_Accleration"],
     "road": "Road_for_Accln_&_Brake.rd", "maneuver": "M1", "file_tag": "TC02_Acceleration",
     "purpose": "Stepped speed reference up to 60 km/h within 60 s (final step ~51 s)",
     "roles": ["vref", "vx", "acc", "ax", "gear", "engine"]},
    {"id": "TC03", "title": "Braking", "scenario": "Scenario_for_brake", "scenario_alias": [],
     "road": "Road_for_Accln_&_Brake.rd", "maneuver": "M1", "file_tag": "TC03_Braking",
     "purpose": "0->60 km/h in 10 s, hold to 20 s, brake to 0 km/h at ~41 s, hold to 60 s",
     "roles": ["vref", "vx", "brk", "pbrk", "ax", "wheel"]},
]

# Signal roles -> regular expressions (matched against the signal name, case-sensitive
# first, then case-insensitive).  Negative look-aheads keep "_Ref" signals apart.
ROLE_LABEL = {
    "steer": "Steering wheel angle", "yaw": "Yaw rate", "ay": "Lateral acceleration",
    "ax": "Longitudinal acceleration", "vx": "Vehicle speed (actual)",
    "vref": "Reference speed (driver)", "acc": "Accelerator pedal position",
    "brk": "Brake pedal position", "pbrk": "Brake pressure", "gear": "Gear / selector lever",
    "wheel": "Wheel speeds", "slip": "Tire slip", "engine": "Engine speed",
}
ROLE_PATTERNS = {
    "steer": [r"^Angle_SteeringWheel"],
    "yaw": [r"^YawRate_Vehicle_CoG", r"^YawRate", r"^Yaw_?Rate", r"^omega_z", r"^dPsi"],
    "ay": [r"^a_y_Vehicle_CoG", r"^a_y(?!.*Ref)"],
    "ax": [r"^a_x_Vehicle_CoG", r"^a_x(?!.*Ref)"],
    "vx": [r"^v_x_Vehicle_CoG", r"^v_x(?!.*Ref)", r"^v_Vehicle", r"^v_Veh"],
    "vref": [r"^v_x_Ref"],
    "acc": [r"^Pos_AccPedal"],
    "brk": [r"^Pos_BrakePedal"],
    "pbrk": [r"^p_FL_Brake", r"^p_(FR|RL|RR)_Brake"],
    "gear": [r"^Gear(\[|$)", r"^SelectorLever"],
    "wheel": [r"^omega_Wheel"],
    "slip": [r"[Ss]lip"],
    "engine": [r"^n_Engine", r"^omega_Engine", r"^EngineSpeed", r"^n_Eng"],
}

# Signals the project report says are mapped (Table 2.4 / 3.6) - used for a
# report-vs-model consistency check.
DOCUMENTED_SIGNALS = [
    ("Pos_AccPedal[%]", r"^Pos_AccPedal"),
    ("Pos_BrakePedal[%]", r"^Pos_BrakePedal"),
    ("SelectorLever", r"^SelectorLever"),
    ("Angle_SteeringWheel[deg]", r"^Angle_SteeringWheel"),
    ("v_x (vehicle speed)", r"^v_x(?!.*Ref)|^v_Vehicle"),
    ("a_x", r"^a_x(?!.*Ref)"),
    ("a_y", r"^a_y(?!.*Ref)"),
    ("YawRate", r"^YawRate|^Yaw_?Rate"),
    ("p_FL_Brake[bar]", r"^p_FL_Brake"),
]

# Blocks that should not remain in a model that runs on SCALEXIO
NON_REALTIME_BLOCKS = {
    "ToWorkspace": "writes to the MATLAB workspace - ignored/unsupported in real time",
    "ToFile": "file access is not available on the real-time target",
    "FromWorkspace": "reads the MATLAB workspace - not available on the target",
    "FromFile": "file access is not available on the real-time target",
    "Scope": "Scope is ignored by the code generator (use ControlDesk instead)",
    "Display": "Display is ignored by the code generator",
    "XYGraph": "graphical block - not for real time",
    "Assertion": "assertions are removed in generated code",
    "StopSimulation": "stops the simulation - dangerous on a real-time target",
    "MATLABFcn": "Interpreted MATLAB Fcn is not supported in generated code",
    "SignalBuilder": "uses MATLAB data - replace with constants / lookup tables",
    "SignalEditor": "uses MATLAB data - replace with constants / lookup tables",
    "FloatingScope": "graphical block - not for real time",
}
# Blocks that make a signal path "pass through" while tracing buses
PASS_THROUGH = {"SignalConversion", "RateTransition", "UnitDelay", "Memory", "ZeroOrderHold",
                "Delay", "DataTypeConversion", "Merge", "BusAssignment", "Reshape",
                "SignalSpecification", "Probe"}
PARAM_PROPS = ("Value", "Gain", "Bias", "UpperLimit", "LowerLimit", "InitialCondition",
               "InitialOutput", "X0", "Numerator", "Denominator", "Table", "Threshold",
               "BreakpointsForDimension1", "BreakpointsForDimension2", "OutMin", "OutMax",
               "Before", "After", "Time", "Const", "SampleTime", "Ts", "Period")
ID_STOPWORDS = {"on", "off", "auto", "inf", "nan", "pi", "eps", "true", "false", "double", "single",
                "boolean", "int8", "int16", "int32", "uint8", "uint16", "uint32", "inherit",
                "none", "sin", "cos", "tan", "exp", "log", "sqrt", "abs", "min", "max", "ones",
                "zeros", "eye", "rand", "floor", "ceil", "round", "sign", "atan", "atan2",
                "asin", "acos", "sum", "prod", "length", "size", "numel", "diag", "linspace",
                "fixdt", "uint", "int", "real", "imag", "mod", "rem", "power", "bool"}

# =============================================================================
# 1. SMALL UTILITIES
# =============================================================================
# names that look like a signal but are limits / maneuver references / derivatives, never the real value
NOISE_RE = re.compile(r"(Maneuver|_dt(\[|$)|Preview|Desired|_Des(\[|$)|_Max(\[|$)|_Min(\[|$)|_Meas|_Ctrl|_Sens)")
UNIT_RE = re.compile(r"^(?P<base>.*?)\[(?P<unit>[^\[\]]*)\]\s*$")
BRACKET_RE = re.compile(r"\[([^\[\]]*)\]")
PORT_REF = re.compile(r"^(\d+)#(out|in):(\d+)$")


class Raw(str):
    """Marks a string as already-safe HTML."""


def esc(s) -> str:
    return html.escape(str(s), quote=True)


def clean(s) -> str:
    return (s or "").replace("\r", " ").replace("\n", " ").strip()


def safe_int(v, default=0) -> int:
    try:
        return int(str(v).strip())
    except Exception:
        try:
            return int(float(str(v).strip()))
        except Exception:
            return default


def split_unit(name: str):
    """'omega_Wheel[FL;FR;RL;RR][rad/s]' -> ('omega_Wheel[FL;FR;RL;RR]', 'rad/s')."""
    m = UNIT_RE.match(name or "")
    if m:
        return m.group("base"), m.group("unit").replace("|", "/")
    return name or "", ""


def width_hint(name: str) -> int:
    """ASM encodes vector width in the name: [FL;FR;RL;RR] -> 4.  Comma lists are enums."""
    for grp in BRACKET_RE.findall(name or ""):
        if ";" in grp:
            return len([x for x in grp.split(";") if x.strip() != ""])
        # comma lists of wheel/axis tokens (FL,FR,RL,RR) are vectors, not enums
        if "," in grp and re.fullmatch(r"\s*(FL|FR|RL|RR|F|R|x|y|z|L|Rt)(\s*,\s*(FL|FR|RL|RR|F|R|x|y|z|L|Rt))+\s*", grp):
            return len([x for x in grp.split(",") if x.strip()])
    return 1


def norm_dtype(v: str) -> str:
    v = (v or "").strip()
    if not v or v.lower().startswith("inherit"):
        return "inherit"
    if v == "double":
        return "double"
    return v


def norm_dims(v: str) -> str:
    v = (v or "").strip()
    return "inherit" if v in ("", "-1") else v


def short(s, n=90) -> str:
    s = clean(str(s))
    return s if len(s) <= n else s[: n - 1] + "…"


# =============================================================================
# 2. SLX READER
# =============================================================================
class Block:
    __slots__ = ("sid", "name", "btype", "props", "subref", "mask", "portprops", "sysd")

    def __init__(self, sid, name, btype, props):
        self.sid = sid
        self.name = name
        self.btype = btype
        self.props = props
        self.subref = None
        self.mask = ""
        self.portprops = {}
        self.sysd = None


class Line:
    __slots__ = ("src", "name", "dsts")

    def __init__(self, src, name, dsts):
        self.src = src
        self.name = name
        self.dsts = dsts


class SysData:
    def __init__(self, ref):
        self.ref = ref
        self.blocks = {}
        self.lines = []
        self.dst_idx = {}
        self.src_idx = collections.defaultdict(list)
        self.path = ""
        self.depth = 0
        self.parent = None          # (SysData, Block)
        self.children = []          # [(Block, SysData)]
        self.inports = []           # Block objects
        self.outports = []

    def index(self):
        for ln in self.lines:
            if ln.src:
                self.src_idx[ln.src].append(ln)
            for d in ln.dsts:
                self.dst_idx[d] = ln


def _parse_ref(txt):
    m = PORT_REF.match((txt or "").strip())
    if not m:
        return None
    return (m.group(1), safe_int(m.group(3), 1)), m.group(2)


def parse_block(el) -> Block:
    props = {}
    for p in el.findall("P"):
        props[p.get("Name")] = (p.text or "")[:400]
    inst = el.find("InstanceData")
    if inst is not None:
        for p in inst.findall("P"):
            props.setdefault(p.get("Name"), (p.text or "")[:400])
    b = Block(el.get("SID") or "", clean(el.get("Name")), el.get("BlockType") or "", props)
    se = el.find("System")
    if se is not None and se.get("Ref"):
        b.subref = se.get("Ref")
    mk = el.find("Mask")
    if mk is not None:
        b.mask = clean(mk.findtext("Type") or "mask")
    pp = el.find("PortProperties")
    if pp is not None:
        for port in pp.findall("Port"):
            d = {q.get("Name"): (q.text or "") for q in port.findall("P")}
            b.portprops[safe_int(d.get("PortNumber"), 1)] = d
    return b


def parse_line(el):
    name = ""
    src_txt = ""
    for p in el.findall("P"):
        if p.get("Name") == "Name":
            name = clean(p.text)
        elif p.get("Name") == "Src":
            src_txt = p.text or ""
    dsts = []
    for p in el.iter("P"):
        if p.get("Name") == "Dst":
            r = _parse_ref(p.text)
            if r and r[1] == "in":
                dsts.append(r[0])
    src = None
    r = _parse_ref(src_txt)
    if r and r[1] == "out":
        src = r[0]
    return Line(src, name, dsts)


def parse_system(root_el, ref) -> SysData:
    sd = SysData(ref)
    for el in root_el:
        if el.tag == "Block":
            b = parse_block(el)
            b.sysd = sd
            sd.blocks[b.sid] = b
            if b.btype == "Inport":
                sd.inports.append(b)
            elif b.btype == "Outport":
                sd.outports.append(b)
        elif el.tag == "Line":
            sd.lines.append(parse_line(el))
    sd.index()
    return sd


CONFIG_KEYS = ("SolverType", "Solver", "FixedStep", "StartTime", "StopTime", "MaxStep",
               "RelTol", "AbsTol", "SampleTimeConstraint", "ConcurrentTasks", "SaveTime",
               "TimeSaveName", "SaveOutput", "OutputSaveName", "SaveState", "SignalLogging",
               "SignalLoggingName", "ReturnWorkspaceOutputs", "LimitDataPoints", "Decimation",
               "SystemTargetFile", "ProdHWDeviceType", "DefaultParameterBehavior",
               "OptimizeBlockIOStorage", "BlockReduction", "ConditionallyExecuteInputs",
               "ZeroCrossControl", "AlgebraicLoopMsg", "DataLogging", "InlineParams",
               "DataDictionary", "SaveFormat", "MultiTaskRateTransMsg", "SingleTaskRateTransMsg")


class Model:
    def __init__(self, path):
        self.path = str(path)
        self.name = Path(path).stem
        self.size = os.path.getsize(path)
        self.systems = {}
        self.root = None
        self.errors = []
        self.release = ""
        self.config = {}
        self.callbacks = {}
        self.meta = {}
        self.orphans = []
        self.block_types = collections.Counter()
        self.n_blocks = 0
        self.n_lines = 0
        self.zip_entries = 0

    # ------------------------------------------------------------------
    def load(self, log=print):
        t0 = time.time()
        with zipfile.ZipFile(self.path) as zf:
            names = zf.namelist()
            self.zip_entries = len(names)
            sysfiles = {}
            for n in names:
                m = re.match(r"^simulink/systems/(system_[^/]+)\.xml$", n)
                if m:
                    sysfiles[m.group(1)] = n
            if "system_root" not in sysfiles:
                raise ValueError(
                    "This .slx has no simulink/systems/system_root.xml (very old format or not a "
                    "Simulink model). Re-save it with a current MATLAB release and retry.")
            log("  reading %d system files ..." % len(sysfiles))
            for i, (ref, n) in enumerate(sorted(sysfiles.items())):
                try:
                    root = ET.fromstring(zf.read(n))
                    self.systems[ref] = parse_system(root, ref)
                except ET.ParseError as e:
                    self.errors.append("%s: XML parse error: %s" % (n, e))
            self._read_meta(zf, names)
        self.root = self.systems["system_root"]
        self._build_hierarchy()
        for sd in self.systems.values():
            self.n_blocks += len(sd.blocks)
            self.n_lines += len(sd.lines)
            for b in sd.blocks.values():
                self.block_types[b.btype] += 1
        log("  parsed %d blocks, %d lines in %.1f s" % (self.n_blocks, self.n_lines, time.time() - t0))

    # ------------------------------------------------------------------
    def _build_hierarchy(self):
        root = self.root
        root.path = self.name
        root.depth = 0
        seen = {"system_root"}
        q = collections.deque([root])
        while q:
            sd = q.popleft()
            for b in sd.blocks.values():
                if b.subref and b.subref in self.systems and b.subref not in seen:
                    child = self.systems[b.subref]
                    seen.add(b.subref)
                    child.parent = (sd, b)
                    child.depth = sd.depth + 1
                    child.path = sd.path + "/" + b.name.replace("/", "//")
                    sd.children.append((b, child))
                    q.append(child)
        self.orphans = [r for r in self.systems if r not in seen]

    def reachable(self):
        return [sd for sd in self.systems.values() if sd.path]

    # ------------------------------------------------------------------
    def _read_meta(self, zf, names):
        for n in names:
            if n.startswith("metadata/") or n == "simulink/blockdiagram.xml":
                try:
                    txt = zf.read(n)[:400000].decode("utf-8", "ignore")
                except Exception:
                    continue
                m = re.search(r"R20\d\d[ab]", txt)
                if m and not self.release:
                    self.release = m.group(0)
        if "simulink/blockdiagram.xml" in names:
            txt = zf.read("simulink/blockdiagram.xml").decode("utf-8", "ignore")
            for key in ("PreLoadFcn", "PostLoadFcn", "InitFcn", "StartFcn", "StopFcn",
                        "CloseFcn", "PreSaveFcn", "PostSaveFcn"):
                m = re.search(r'<P Name="%s">(.*?)</P>' % key, txt, re.S)
                if m and m.group(1).strip():
                    self.callbacks[key] = html.unescape(m.group(1)).strip()
            for key in ("DataDictionary", "ModelVersion", "Description", "Creator", "LastModifiedBy"):
                m = re.search(r'<P Name="%s">(.*?)</P>' % key, txt, re.S)
                if m and m.group(1).strip():
                    self.meta[key] = html.unescape(m.group(1)).strip()[:300]
        cfgs = sorted(n for n in names if re.match(r"^simulink/configSet\d*\.xml$", n))
        for n in cfgs[:1]:
            try:
                root = ET.fromstring(zf.read(n))
            except ET.ParseError:
                continue
            for p in root.iter("P"):
                k = p.get("Name")
                if k in CONFIG_KEYS and k not in self.config:
                    self.config[k] = clean(p.text)


# =============================================================================
# 3. MODEL ANALYSIS (structure, ports, buses, Goto/From, parameters, RT flags)
# =============================================================================
def split_signals(s: str):
    """Split a BusSelector OutputSignals string on commas that are not inside [...]."""
    out, cur, depth = [], [], 0
    for ch in s or "":
        if ch == "[":
            depth += 1
        elif ch == "]":
            depth = max(0, depth - 1)
        if ch == "," and depth == 0:
            out.append("".join(cur).strip())
            cur = []
        else:
            cur.append(ch)
    t = "".join(cur).strip()
    if t:
        out.append(t)
    return [x for x in out if x]


def leaf_name(sig: str) -> str:
    """'Bus.Sub.Pos_AccPedal[%]' -> 'Pos_AccPedal[%]' (dots inside [] are ignored)."""
    depth, cut = 0, -1
    for i, ch in enumerate(sig):
        if ch == "[":
            depth += 1
        elif ch == "]":
            depth = max(0, depth - 1)
        elif ch == "." and depth == 0:
            cut = i
    return sig[cut + 1:] if cut >= 0 else sig


def block_port_number(b: Block) -> int:
    return safe_int(b.props.get("Port"), 1) or 1


def flatten_tree(node, prefix=()):
    """Bus tree -> list of (bus_path_tuple, leaf_name, source_block_type)."""
    res = []
    nm = node.get("name") or ""
    if node.get("kind") == "bus":
        pre = prefix + ((nm,) if nm else ())
        for ch in node.get("children", []):
            res.extend(flatten_tree(ch, pre))
    else:
        res.append((prefix, nm, node.get("src", "")))
    return res


class Analyzer:
    MAX_DEPTH = 40
    MAX_NODES = 400000

    def __init__(self, model: Model, depth_html=3):
        self.m = model
        self.depth_html = depth_html
        self._maps = {}
        self._budget = self.MAX_NODES
        self.goto_by_tag = collections.defaultdict(list)
        self.from_by_tag = collections.defaultdict(list)

    # ------------------------------------------------------------------ helpers
    def _port_map(self, sd: SysData, kind: str):
        key = (sd.ref, kind)
        if key not in self._maps:
            blocks = sd.inports if kind == "in" else sd.outports
            self._maps[key] = {block_port_number(b): b for b in blocks}
        return self._maps[key]

    def src_label(self, sd: SysData, ln: Line) -> str:
        """Best human name for the signal carried by line ln (inside system sd)."""
        if ln.name:
            return ln.name
        if not ln.src:
            return ""
        sid, port = ln.src
        blk = sd.blocks.get(sid)
        if blk is None:
            return ""
        pn = clean(blk.portprops.get(port, {}).get("Name"))
        if pn:
            return pn
        if blk.btype == "BusSelector":
            sigs = split_signals(blk.props.get("OutputSignals", ""))
            if 0 < port <= len(sigs):
                return leaf_name(sigs[port - 1])
        if blk.btype == "From":
            return "From:" + blk.props.get("GotoTag", "?")
        if blk.btype == "SubSystem" and blk.subref in self.m.systems:
            ob = self._port_map(self.m.systems[blk.subref], "out").get(port)
            if ob:
                return ob.name
        return blk.name

    def label_for_dst(self, sd: SysData, sid: str, port: int) -> str:
        ln = sd.dst_idx.get((sid, port))
        return self.src_label(sd, ln) if ln else ""

    # ------------------------------------------------------------------ bus tracing
    def trace_bus(self, sd, sid, port, depth=0, seen=None):
        """Follow input (sid,port) upstream; returns a tree node {name,kind,children,src}."""
        if seen is None:
            seen = frozenset()
        key = (sd.ref, sid, port)
        self._budget -= 1
        if depth > self.MAX_DEPTH or key in seen or self._budget <= 0:
            return {"name": "(trace limit)", "kind": "signal", "children": [], "src": "limit"}
        seen = seen | {key}
        ln = sd.dst_idx.get((sid, port))
        if ln is None or ln.src is None:
            return {"name": "(unconnected)", "kind": "signal", "children": [], "src": "unconnected"}
        ssid, sport = ln.src
        blk = sd.blocks.get(ssid)
        lname = ln.name
        if blk is None:
            return {"name": lname, "kind": "signal", "children": [], "src": "?"}
        bt = blk.btype
        if bt == "BusCreator":
            n = max(1, safe_int(blk.props.get("Inputs"), 2))
            kids = [self.trace_bus(sd, ssid, i, depth + 1, seen) for i in range(1, n + 1)]
            return {"name": lname, "kind": "bus", "children": kids, "src": bt}
        if bt == "SubSystem" and blk.subref in self.m.systems:
            child = self.m.systems[blk.subref]
            ob = self._port_map(child, "out").get(sport)
            if ob:
                res = self.trace_bus(child, ob.sid, 1, depth + 1, seen)
                if lname:
                    res = dict(res)
                    res["name"] = lname
                elif not res.get("name"):
                    res = dict(res)
                    res["name"] = ob.name
                return res
        if bt == "Inport":
            if sd.parent:
                psd, pblk = sd.parent
                res = self.trace_bus(psd, pblk.sid, block_port_number(blk), depth + 1, seen)
                if res.get("kind") == "bus" or res.get("src") in ("Constant", "Ground"):
                    if not res.get("name"):
                        res = dict(res)
                        res["name"] = lname or blk.name
                    return res
                res = dict(res)
                res["name"] = lname or res.get("name") or blk.name
                return res
            return {"name": lname or blk.name, "kind": "signal", "children": [], "src": "Root Inport"}
        if bt == "BusSelector":
            sigs = split_signals(blk.props.get("OutputSignals", ""))
            nm = lname or (leaf_name(sigs[sport - 1]) if 0 < sport <= len(sigs) else blk.name)
            return {"name": nm, "kind": "signal", "children": [], "src": bt}
        if bt == "From":
            tag = blk.props.get("GotoTag", "")
            cands = self.goto_by_tag.get(tag, [])
            pick = next((c for c in cands if c[0] is sd), cands[0] if cands else None)
            if pick:
                gsd, gb = pick
                res = dict(self.trace_bus(gsd, gb.sid, 1, depth + 1, seen))
                res["name"] = lname or res.get("name") or tag
                return res
            return {"name": lname or ("From:" + tag), "kind": "signal", "children": [], "src": "From(no Goto)"}
        if bt in PASS_THROUGH:
            res = dict(self.trace_bus(sd, ssid, 1, depth + 1, seen))
            res["name"] = lname or res.get("name") or blk.name
            return res
        return {"name": lname or self.src_label(sd, ln) or blk.name, "kind": "signal",
                "children": [], "src": bt, "named": bool(lname or clean(blk.portprops.get(sport, {}).get("Name")))}

    def trace_consumers(self, sd, sid, port, depth=0, seen=None):
        """Follow output (sid,port) downstream; returns list of {name,sink,block}."""
        out = []
        if seen is None:
            seen = frozenset()
        key = (sd.ref, sid, port)
        self._budget -= 1
        if depth > self.MAX_DEPTH or key in seen or self._budget <= 0:
            return out
        seen = seen | {key}
        for ln in sd.src_idx.get((sid, port), []):
            for dsid, dport in ln.dsts:
                blk = sd.blocks.get(dsid)
                if blk is None:
                    continue
                bt = blk.btype
                if bt == "BusSelector":
                    for s in split_signals(blk.props.get("OutputSignals", "")):
                        out.append({"name": leaf_name(s), "sink": "BusSelector", "block": blk.name})
                elif bt == "SubSystem" and blk.subref in self.m.systems:
                    child = self.m.systems[blk.subref]
                    ib = self._port_map(child, "in").get(dport)
                    if ib:
                        out.extend(self.trace_consumers(child, ib.sid, 1, depth + 1, seen))
                elif bt == "Outport":
                    if sd.parent:
                        psd, pblk = sd.parent
                        out.extend(self.trace_consumers(psd, pblk.sid, block_port_number(blk), depth + 1, seen))
                    else:
                        out.append({"name": ln.name or blk.name, "sink": "Root Outport", "block": blk.name})
                elif bt == "Goto":
                    for fsd, fb in self.from_by_tag.get(blk.props.get("GotoTag", ""), []):
                        out.extend(self.trace_consumers(fsd, fb.sid, 1, depth + 1, seen))
                elif bt == "Terminator":
                    out.append({"name": self.src_label(sd, ln), "sink": "Terminator", "block": blk.name})
                elif bt in PASS_THROUGH:
                    out.extend(self.trace_consumers(sd, dsid, 1, depth + 1, seen))
                else:
                    out.append({"name": self.src_label(sd, ln) or blk.name, "sink": bt, "block": blk.name})
        return out

    # ------------------------------------------------------------------ full scan
    def scan_all(self):
        m = self.m
        self.port_recs = []
        self.rt_flags = collections.defaultdict(list)
        self.sfunctions = collections.defaultdict(list)
        self.charts = 0
        self.variants = []
        self.modelrefs = []
        self.libs = collections.Counter()
        self.lib_examples = {}
        self.continuous = collections.Counter()
        self.sample_times = collections.Counter()
        self.sample_examples = {}
        self.param_roots = collections.defaultdict(lambda: {"count": 0, "fields": collections.Counter(), "ex": ""})
        self.simple_params = collections.Counter()
        self.all_names = {}                       # name -> [first_path, count]
        self.logged = collections.defaultdict(set)  # name -> {'log','testpoint'}
        self.datastores = collections.Counter()
        self.masks = collections.Counter()
        self.grounds = 0
        self.terminators = 0
        self.sys_stats = {}
        dotted = re.compile(r"\b[A-Za-z_]\w*(?:\.\w+)+\b")
        simple = re.compile(r"^[A-Za-z_]\w*$")
        for sd in m.reachable():
            for b in sd.blocks.values():
                if b.btype == "Goto":
                    self.goto_by_tag[b.props.get("GotoTag", "")].append((sd, b))
                elif b.btype == "From":
                    self.from_by_tag[b.props.get("GotoTag", "")].append((sd, b))
        for sd in m.reachable():
            st = {"blocks": len(sd.blocks), "subs": len(sd.children), "in": len(sd.inports),
                  "out": len(sd.outports), "libs": 0}
            for b in sd.blocks.values():
                bt = b.btype
                bpath = sd.path + "/" + b.name.replace("/", "//")
                if bt in NON_REALTIME_BLOCKS:
                    self.rt_flags[bt].append(bpath)
                if bt in ("S-Function", "M-S-Function"):
                    self.sfunctions[b.props.get("FunctionName", "?")].append(bpath)
                if b.props.get("SFBlockType") == "Chart" or bt == "Stateflow":
                    self.charts += 1
                if bt == "ModelReference":
                    self.modelrefs.append((bpath, b.props.get("ModelName", b.props.get("ModelNameDialog", "?"))))
                if bt == "SubSystem" and b.props.get("Variant") == "on":
                    self.variants.append(bpath)
                if bt in ("DataStoreMemory", "DataStoreRead", "DataStoreWrite"):
                    self.datastores[b.props.get("DataStoreName", "?")] += 1
                if bt == "Ground":
                    self.grounds += 1
                if bt == "Terminator":
                    self.terminators += 1
                if bt in ("Integrator", "TransferFcn", "StateSpace", "ZeroPole", "Derivative",
                          "Backlash", "TransportDelay", "VariableTransportDelay"):
                    self.continuous[bt] += 1
                src = b.props.get("SourceBlock")
                if src or bt == "Reference":
                    lib = (src or "?").split("/")[0]
                    self.libs[lib] += 1
                    self.lib_examples.setdefault(lib, bpath)
                    st["libs"] += 1
                if b.mask:
                    self.masks[b.mask] += 1
                for key in ("SampleTime", "SystemSampleTime"):
                    v = b.props.get(key)
                    if v is not None and v.strip() not in ("-1", ""):
                        self.sample_times[v.strip()] += 1
                        self.sample_examples.setdefault(v.strip(), bpath)
                for key in PARAM_PROPS:
                    v = b.props.get(key)
                    if not v:
                        continue
                    for tok in dotted.findall(v):
                        root, _, rest = tok.partition(".")
                        if root.lower() in ID_STOPWORDS:
                            continue
                        rec = self.param_roots[root]
                        rec["count"] += 1
                        rec["fields"][rest] += 1
                        rec["ex"] = rec["ex"] or bpath
                    vs = v.strip()
                    if simple.match(vs) and vs.lower() not in ID_STOPWORDS:
                        self.simple_params[vs] += 1
                for pn, d in b.portprops.items():
                    nm = clean(d.get("Name"))
                    if d.get("DataLogging") == "on" and nm:
                        self.logged[nm].add("log")
                    if d.get("TestPoint") == "on" and nm:
                        self.logged[nm].add("testpoint")
                if bt == "BusSelector":
                    for s in split_signals(b.props.get("OutputSignals", "")):
                        self._note_name(leaf_name(s), bpath)
                if bt in ("Inport", "Outport"):
                    self.port_recs.append(self._port_rec(sd, b, bt))
            for ln in sd.lines:
                if ln.name:
                    self._note_name(ln.name, sd.path)
                    # line-level logging flags are stored on the source block port; handled above
            self.sys_stats[sd.path] = st

    def _note_name(self, name, path):
        rec = self.all_names.get(name)
        if rec is None:
            self.all_names[name] = [path, 1]
        else:
            rec[1] += 1

    def _port_rec(self, sd: SysData, b: Block, kind: str) -> dict:
        num = block_port_number(b)
        base, unit = split_unit(b.name)
        ext = ""
        if sd.parent:
            psd, pblk = sd.parent
            if kind == "Inport":
                ext = self.src_label(psd, psd.dst_idx[(pblk.sid, num)]) if (pblk.sid, num) in psd.dst_idx else ""
            else:
                lns = psd.src_idx.get((pblk.sid, num), [])
                ext = lns[0].name if lns and lns[0].name else ""
        return {
            "path": sd.path, "block_path": sd.path + "/" + b.name.replace("/", "//"),
            "depth": sd.depth, "kind": kind, "number": num, "name": b.name, "base": base,
            "unit": unit or clean(b.props.get("Unit")), "dtype": norm_dtype(b.props.get("OutDataTypeStr")),
            "dims": norm_dims(b.props.get("PortDimensions")),
            "ts": clean(b.props.get("SampleTime")) or "inherit",
            "min": clean(b.props.get("OutMin")), "max": clean(b.props.get("OutMax")),
            "width_hint": width_hint(b.name), "outside": ext, "parent_block": sd.parent[1].name if sd.parent else "",
        }

    # ------------------------------------------------------------------ interfaces
    def find_mpbs(self):
        found = collections.defaultdict(list)
        for sd in self.m.reachable():
            if sd.parent and sd.parent[1].name in MODEL_PORT_BLOCKS:
                found[sd.parent[1].name].append(sd)
        # also blocks of any type with that name (e.g. masked / library blocks without a System)
        loose = collections.defaultdict(list)
        for sd in self.m.reachable():
            for b in sd.blocks.values():
                if b.name in MODEL_PORT_BLOCKS and not (b.subref and b.subref in self.m.systems):
                    loose[b.name].append(sd.path + "/" + b.name + " (" + b.btype + ")")
        return found, loose

    def build_interface(self, sd: SysData, label: str, role: str) -> dict:
        ins, outs = [], []
        for ib in sorted(sd.inports, key=block_port_number):
            num = block_port_number(ib)
            cons = []
            self._budget = self.MAX_NODES
            try:
                cons = self.trace_consumers(sd, ib.sid, 1)
            except RecursionError:
                pass
            names = []
            seen = set()
            for c in cons:
                if c["name"] not in seen:
                    seen.add(c["name"])
                    names.append(c)
            base, unit = split_unit(ib.name)
            psd = sd.parent[0] if sd.parent else None
            pblk = sd.parent[1] if sd.parent else None
            ins.append({
                "number": num, "name": ib.name, "unit": unit, "dtype": norm_dtype(ib.props.get("OutDataTypeStr")),
                "dims": norm_dims(ib.props.get("PortDimensions")),
                "outside": (self.label_for_dst(psd, pblk.sid, num) if psd else ""),
                "consumers": names, "n_terminated": sum(1 for c in cons if c["sink"] == "Terminator"),
            })
        for ob in sorted(sd.outports, key=block_port_number):
            num = block_port_number(ob)
            self._budget = self.MAX_NODES
            try:
                tree = self.trace_bus(sd, ob.sid, 1)
            except RecursionError:
                tree = {"name": "(recursion limit)", "kind": "signal", "children": [], "src": "limit"}
            if tree.get("kind") == "signal" and tree.get("named") is False and ob.name.lower() not in ("out", "out1", "output"):
                tree = dict(tree)
                tree["name"] = ob.name
            leaves = flatten_tree(tree)
            base, unit = split_unit(ob.name)
            outs.append({
                "number": num, "name": ob.name, "unit": unit, "dtype": norm_dtype(ob.props.get("OutDataTypeStr")),
                "dims": norm_dims(ob.props.get("PortDimensions")), "tree": tree,
                "leaves": [{"bus": list(bp), "name": nm, "src": src} for bp, nm, src in leaves],
            })
        return {"label": label, "role": role, "path": sd.path, "depth": sd.depth,
                "inports": ins, "outports": outs,
                "n_in_leaves": sum(len(i["consumers"]) for i in ins),
                "n_out_leaves": sum(len(o["leaves"]) for o in outs),
                "tied_off": sum(1 for o in outs for l in o["leaves"] if l["src"] in ("Constant", "Ground", "unconnected")),
                "trace_limited": sum(1 for o in outs for l in o["leaves"] if l["src"] == "limit"),
                "terminated": sum(i["n_terminated"] for i in ins)}

    # ------------------------------------------------------------------ run
    def run(self, log=print) -> dict:
        m = self.m
        log("  scanning blocks, parameters, Goto/From, logging flags ...")
        self.scan_all()
        log("  tracing interface buses ...")
        found, loose = self.find_mpbs()
        interfaces = []
        done_paths = set()
        # root level ports
        if m.root.inports or m.root.outports:
            interfaces.append(self.build_interface(m.root, "(model root)", "root"))
            done_paths.add(m.root.path)
        # primary (shallowest) model-port-block candidates first
        primary = {}
        for nm, lst in found.items():
            lst = sorted(lst, key=lambda s: (s.depth, s.path))
            primary[nm] = lst[0]
        for nm in MODEL_PORT_BLOCKS:
            if nm in primary and primary[nm].path not in done_paths:
                interfaces.append(self.build_interface(primary[nm], nm, "model-port-block candidate"))
                done_paths.add(primary[nm].path)
        for b, child in m.root.children:
            if child.path not in done_paths:
                interfaces.append(self.build_interface(child, b.name, "top-level subsystem"))
                done_paths.add(child.path)
        log("  building port inventory & signal catalog ...")
        catalog = self.build_catalog(interfaces)
        hierarchy = []
        iface_paths = {i["path"] for i in interfaces}
        for sd in m.reachable():
            st = self.sys_stats.get(sd.path, {})
            hierarchy.append({"path": sd.path, "depth": sd.depth, "blocks": st.get("blocks", 0),
                              "subsystems": st.get("subs", 0), "inports": st.get("in", 0),
                              "outports": st.get("out", 0), "library_links": st.get("libs", 0),
                              "interface": sd.path in iface_paths})
        # Goto / From report
        gotos = {t: v for t, v in self.goto_by_tag.items()}
        no_goto = sorted(t for t in self.from_by_tag if t not in gotos)
        no_from = sorted(t for t in gotos if t not in self.from_by_tag)
        glob_tags = sorted({t for t, v in gotos.items() if any(b.props.get("TagVisibility") == "global" for _, b in v)})
        # parameter table
        params = []
        for root, rec in sorted(self.param_roots.items(), key=lambda kv: -kv[1]["count"]):
            params.append({"root": root, "refs": rec["count"], "distinct_fields": len(rec["fields"]),
                           "top_fields": [f for f, _ in rec["fields"].most_common(6)], "example": rec["ex"]})
        R = {
            "model": {
                "name": m.name, "file": m.path, "size_mb": round(m.size / 1048576.0, 2), "release": m.release,
                "blocks": m.n_blocks, "lines": m.n_lines, "systems": len(m.systems),
                "reachable_systems": len(m.reachable()), "orphan_systems": len(m.orphans),
                "subsystems": m.block_types.get("SubSystem", 0), "library_links": sum(self.libs.values()),
                "model_references": len(self.modelrefs), "stateflow_charts": self.charts,
                "variant_subsystems": len(self.variants), "errors": m.errors,
                "zip_entries": m.zip_entries,
            },
            "config": m.config, "callbacks": m.callbacks, "meta": m.meta,
            "block_types": m.block_types.most_common(30),
            "libraries": [{"library": k, "links": v, "example": self.lib_examples.get(k, "")} for k, v in self.libs.most_common(30)],
            "masks": self.masks.most_common(20),
            "continuous": dict(self.continuous),
            "sample_times": [{"value": k, "blocks": v, "example": self.sample_examples.get(k, "")} for k, v in self.sample_times.most_common(15)],
            "rt_flags": {k: {"count": len(v), "examples": v[:5], "why": NON_REALTIME_BLOCKS[k]} for k, v in self.rt_flags.items()},
            "sfunctions": {k: {"count": len(v), "examples": v[:3]} for k, v in self.sfunctions.items()},
            "model_refs": self.modelrefs[:20], "variants": self.variants[:20],
            "datastores": dict(self.datastores), "ground": self.grounds, "terminators": self.terminators,
            "goto": {"gotos": sum(len(v) for v in gotos.values()), "froms": sum(len(v) for v in self.from_by_tag.values()),
                     "tags": len(gotos), "from_without_goto": no_goto[:40], "goto_without_from": no_from[:40],
                     "global_tags": glob_tags[:40]},
            "params": params[:60], "simple_params": self.simple_params.most_common(40),
            "logged_flags": {k: sorted(v) for k, v in list(self.logged.items())[:500]},
            "mpb": {"expected": MODEL_PORT_BLOCKS,
                    "found": {nm: [{"path": s.path, "depth": s.depth, "in": len(s.inports), "out": len(s.outports)}
                                   for s in sorted(found.get(nm, []), key=lambda s: (s.depth, s.path))[:6]]
                              for nm in MODEL_PORT_BLOCKS},
                    "loose": {k: v[:5] for k, v in loose.items()}},
            "interfaces": interfaces, "catalog": catalog, "port_inventory": self.port_recs,
            "hierarchy": hierarchy,
            "all_names_count": len(self.all_names),
        }
        R["_all_names"] = self.all_names
        return R

    # ------------------------------------------------------------------ catalog
    def build_catalog(self, interfaces):
        """Rows = signals at the model interface (bus leaves) + ASM-style named port blocks."""
        rows = {}

        def add(row):
            key = (row["iface"], row["dir"], row["name"])
            old = rows.get(key)
            if old is None or row["rel_depth"] < old["rel_depth"]:
                rows[key] = row

        for it in interfaces:
            for ob in it["outports"]:
                for lf in ob["leaves"]:
                    nm = lf["name"]
                    if not nm or nm.startswith("("):
                        continue
                    base, unit = split_unit(nm)
                    add({"iface": it["label"], "iface_path": it["path"], "dir": "out", "port_no": ob["number"],
                         "port": ob["name"], "name": nm, "base": base, "unit": unit,
                         "width": width_hint(nm), "dtype": ob["dtype"], "via": "bus leaf",
                         "bus_path": "/".join(lf["bus"]), "sim_path": it["path"] + "/" + ob["name"],
                         "rel_depth": 0, "source": lf["src"]})
            for ib in it["inports"]:
                for c in ib["consumers"]:
                    nm = c["name"]
                    if not nm:
                        continue
                    base, unit = split_unit(nm)
                    add({"iface": it["label"], "iface_path": it["path"], "dir": "in", "port_no": ib["number"],
                         "port": ib["name"], "name": nm, "base": base, "unit": unit,
                         "width": width_hint(nm), "dtype": ib["dtype"], "via": "bus consumer (%s)" % c["sink"],
                         "bus_path": "", "sim_path": it["path"] + "/" + ib["name"], "rel_depth": 0, "source": c["sink"]})
        # ASM-style named port blocks below each interface
        want = [re.compile(p) for pats in ROLE_PATTERNS.values() for p in pats]
        want += [re.compile(p) for r in MAPPING_RULES for p in r["patterns"] if p != "."]
        for it in interfaces:
            if it["role"] == "root":
                continue
            pre = it["path"] + "/"
            for pr in self.port_recs:
                if pr["path"] != it["path"] and not pr["path"].startswith(pre):
                    continue
                nm = pr["name"]
                if "[" not in nm and not any(w.search(nm) for w in want):
                    continue
                rel = pr["depth"] - it["depth"]
                if rel < 1:       # the interface's own ports were covered above
                    continue
                add({"iface": it["label"], "iface_path": it["path"],
                     "dir": "out" if pr["kind"] == "Outport" else "in", "port_no": pr["number"],
                     "port": pr["parent_block"], "name": nm, "base": pr["base"], "unit": pr["unit"],
                     "width": max(pr["width_hint"], 1), "dtype": pr["dtype"], "via": "port block (%s)" % pr["kind"],
                     "bus_path": "", "sim_path": pr["block_path"], "rel_depth": rel, "source": pr["kind"]})
        out = list(rows.values())
        out.sort(key=lambda r: (r["iface"], r["dir"], r["name"]))
        return out


# =============================================================================
# 4. MAPPING RULES  (source: project report SDP_CIM_11, Tables 2.4 / 2.5 / 3.6, Fig 3.6, 3.7)
#    Pins / CAN IDs / scaling are COPIED from the report - verify against the VCU
#    datasheet and the DBC before wiring anything.
# =============================================================================
# bucket: A = driver command -> VCU      B = simulated sensor -> VCU
#         C = VCU/actuator -> model      D = internal / log in ControlDesk only
MAPPING_RULES = [
    {"id": "A1", "label": "Accelerator pedal", "patterns": [r"^Pos_AccPedal"], "dir": "out", "prefer": ["Driver"],
     "bucket": "A", "hw": "Analog output", "fam": "Analog Out", "count": 2,
     "function": "Analog Out (DS6101 DAC channel) x 2 - one block per APP track",
     "target": "VCU APP1 X1-11 (0.5-4.5 V) and APP2 X1-12 (half scale)",
     "conv": "V_APP1 = 0.5 + 0.04 x pedal[%];  V_APP2 = V_APP1 / 2", "needs": ["DS6101"],
     "notes": "Two redundant tracks: both fed from the same model port.", "src": "Table 2.4/3.6, Fig 3.6"},
    {"id": "A2", "label": "Brake pedal -> brake switch", "patterns": [r"^Pos_BrakePedal"], "dir": "out",
     "prefer": ["Driver"], "bucket": "A", "hw": "Digital output", "fam": "Digital Out", "count": 1,
     "function": "Digital Out (DS6101)", "target": "VCU BRK_SW X1-15 (0/12 V)",
     "conv": "switch = ON when pedal > 5 % (with hysteresis; hysteresis band not specified in the report)",
     "needs": ["DS6101"], "notes": "Threshold/hysteresis must be done model-side or in the function block - report does not say where.",
     "src": "Table 2.4/3.6"},
    {"id": "A3", "label": "Selector lever -> GEAR_D / GEAR_R", "patterns": [r"^SelectorLever"], "dir": "out",
     "prefer": ["Driver"], "bucket": "A", "hw": "Digital output", "fam": "Digital Out", "count": 2,
     "function": "Digital Out (DS6101) x 2", "target": "VCU GEAR_D X2-20 and GEAR_R X2-21",
     "conv": "GEAR_D = (lever == 1); GEAR_R = (lever == -1)   [-3T,-2P,-1R,0N,1D]", "needs": ["DS6101"],
     "notes": "Decode the enumerated lever value into two booleans.", "src": "Table 2.4/3.6"},
    {"id": "A4", "label": "Steering wheel angle -> EPS_Status", "patterns": [r"^Angle_SteeringWheel"], "dir": "out",
     "prefer": ["Driver"], "bucket": "A", "hw": "CAN", "fam": "CAN signal (Bus Manager)", "count": 1,
     "function": "Bus Manager: Bus Configuration, simulated node EPS_ECU, message EPS_Status",
     "target": "CAN1 (X2-03/04), EPS_Status 0x210, steering angle", "conv": "raw = deg / 0.1 (DBC factor 0.1)",
     "needs": ["DS6342", "BusManager"], "notes": "Model port is connected to the Bus Configuration, not to an I/O function.",
     "src": "Table 2.3/2.4/3.6, Fig 3.7"},
    {"id": "B1", "label": "Vehicle speed -> ESP_Status", "patterns": [r"^v_x_Vehicle_CoG", r"^v_x(?!.*Ref)", r"^v_Vehicle", r"^v_Veh"], "dir": "out",
     "prefer": ["VehicleDynamics"], "bucket": "B", "hw": "CAN", "fam": "CAN signal (Bus Manager)", "count": 1,
     "function": "Bus Manager: simulated node ESP_ECU, message ESP_Status", "target": "CAN1, ESP_Status 0x200 (speed)",
     "conv": "per DBC (check unit: model m/s or km/h vs DBC km/h)", "needs": ["DS6342", "BusManager"],
     "notes": "Pick the CoG speed in the unit your DBC expects.", "src": "Table 2.3/2.4/2.5"},
    {"id": "B2", "label": "Longitudinal acceleration -> ESP_Status", "patterns": [r"^a_x_Vehicle_CoG", r"^a_x(?!.*Ref)"], "dir": "out",
     "prefer": ["VehicleDynamics"], "bucket": "B", "hw": "CAN", "fam": "CAN signal (Bus Manager)", "count": 1,
     "function": "Bus Manager: ESP_ECU / ESP_Status", "target": "CAN1, ESP_Status 0x200 (a_x)",
     "conv": "per DBC", "needs": ["DS6342", "BusManager"], "notes": "", "src": "Table 2.4"},
    {"id": "B3", "label": "Lateral acceleration -> ESP_Status", "patterns": [r"^a_y_Vehicle_CoG", r"^a_y(?!.*Ref)"], "dir": "out",
     "prefer": ["VehicleDynamics"], "bucket": "B", "hw": "CAN", "fam": "CAN signal (Bus Manager)", "count": 1,
     "function": "Bus Manager: ESP_ECU / ESP_Status", "target": "CAN1, ESP_Status 0x200 (a_y)",
     "conv": "per DBC", "needs": ["DS6342", "BusManager"], "notes": "", "src": "Table 2.4"},
    {"id": "B4", "label": "Yaw rate -> ESP_Status", "patterns": [r"^YawRate_Vehicle_CoG", r"^YawRate", r"^Yaw_?Rate", r"^omega_z"], "dir": "out",
     "prefer": ["VehicleDynamics"], "bucket": "B", "hw": "CAN", "fam": "CAN signal (Bus Manager)", "count": 1,
     "function": "Bus Manager: ESP_ECU / ESP_Status", "target": "CAN1, ESP_Status 0x200 (yaw rate)",
     "conv": "per DBC (model deg/s vs rad/s)", "needs": ["DS6342", "BusManager"], "notes": "", "src": "Table 2.4"},
    {"id": "B5", "label": "Front-left brake pressure", "patterns": [r"^p_FL_Brake", r"^p_Brake\[FL[;,]", r"^p_Brake(\[|$)"], "dir": "out",
     "prefer": ["VehicleDynamics"], "bucket": "B", "hw": "Analog output", "fam": "Analog Out", "count": 1,
     "function": "Analog Out (DS6101 DAC channel)", "target": "VCU BRK_PRESS X2-16 (0.5-4.5 V)",
     "conv": "V = 0.5 + 0.04 x p[bar]   (0..100 bar -> 0.5..4.5 V)", "needs": ["DS6101"],
     "notes": "ConfigurationDesk's VehicleDynamics Model Port Block (group Pressure) exposes the scalar p_FL_Brake[bar] directly (verified 2026-12-19), so use that port; no Selector is needed. The vector p_Brake[FL;FR;RL;RR] is only a fallback. Clamp to 0..100 bar before scaling.", "src": "Table 2.4/3.6"},
    {"id": "C1", "label": "External ECU / plant inputs (closed-loop only)", "patterns": [r"^External(ECU|Plant)_"],
     "dir": "in", "prefer": ["VehicleDynamics"], "bucket": "C", "hw": "-", "fam": "", "count": 0,
     "function": "NOT used in the open-loop setup", "target": "-", "conv": "-", "needs": [],
     "notes": "These inports substitute an ESP/EPS/dyno model. Connecting VCU outputs here would CLOSE the loop - the report keeps the system open-loop.",
     "src": "Project documentation Rev 1.1"},
    {"id": "D1", "label": "Documented as NOT mapped (log only)",
     "patterns": [r"^Pos_ClutchPedal", r"^Gear(\[|$)", r"^v_x_Ref", r"^a_x_Ref", r"^a_y_Ref"], "dir": "out",
     "prefer": ["Driver"], "bucket": "D", "hw": "-", "fam": "", "count": 0, "function": "none (monitor in ControlDesk)",
     "target": "-", "conv": "-", "needs": [], "notes": "Report p.25: clutch pedal, gear array and reference signals are not mapped to a VCU pin or CAN message.",
     "src": "Report p.25"},
    {"id": "D2", "label": "StartSystem / TorqueManager ports (log only)", "iface": r"^(StartSystem|TorqueManager)$",
     "patterns": [r"."], "dir": None, "prefer": [], "bucket": "D", "hw": "-", "fam": "", "count": 0,
     "function": "none (monitor in ControlDesk)", "target": "-", "conv": "-", "needs": [],
     "notes": "Documented as not mapped. TorqueManager is a possible entry point for a VCU torque request - a hypothesis to verify, not confirmed.",
     "src": "Report p.25; project doc"},
    {"id": "D3", "label": "Vehicle internals (tire / suspension / aero / chassis)",
     "patterns": [r"(?i)tire|tyre|suspension|damper|aerodyn|chassis|wheelcarrier|slip"], "dir": None, "prefer": [],
     "bucket": "D", "hw": "-", "fam": "", "count": 0, "function": "none (monitor in ControlDesk)", "target": "-",
     "conv": "-", "needs": [], "notes": "Stays inside the simulation; record for analysis.", "src": "design"},
]

# Pins that the VCU documentation lists but that no model signal drives (report Fig 3.6)
VCU_PIN_TABLE = [
    ("X1-01 / X1-02", "+12 V BATT / GND", "Supply 12 V", "lab power supply (not SCALEXIO) - verify", "-"),
    ("X1-05", "KL15_IGN", "Digital 0/12 V", "DS6101 digital out - ignition, no model signal (verify source)", "OUT of SCALEXIO"),
    ("X1-11", "APP1", "Analog 0.5-4.5 V", "DS6101 DAC", "<- Pos_AccPedal[%]"),
    ("X1-12", "APP2", "Analog 0.25-2.25 V (half)", "DS6101 DAC", "<- Pos_AccPedal[%] / 2"),
    ("X1-15", "BRK_SW", "Digital 0/12 V", "DS6101 digital out", "<- Pos_BrakePedal[%] > 5 %"),
    ("X2-16", "BRK_PRESS", "Analog 0.5-4.5 V", "DS6101 DAC", "<- p_FL_Brake[bar]"),
    ("X2-20 / X2-21", "GEAR_D / GEAR_R", "Digital 0/12 V", "DS6101 digital out", "<- SelectorLever[...]"),
    ("X2-03 / X2-04", "CAN1_H / CAN1_L", "CAN 500 kbit/s", "DS6342 slot 15, CAN1 ch.1", "Bus Manager (ESP_Status 0x200, EPS_Status 0x210)"),
    ("X2-07", "BRK_ACT_PWM", "PWM 0-100 %", "VCU OUTPUT -> DS6101 PWM/digital input", "monitor only"),
    ("X2-08", "STEER_ACT_PWM", "PWM 0-100 %", "VCU OUTPUT -> DS6101 PWM/digital input", "monitor only"),
    ("X2-09", "STEER_DIR", "Digital 0/12 V", "VCU OUTPUT -> DS6101 digital input", "monitor only"),
]

# VCU outputs: not in the ASM model, therefore need a landing port to be seen in ControlDesk
VIRTUAL_ROWS = [
    {"id": "V1", "label": "Brake actuator command", "target": "VCU BRK_ACT_PWM X2-07", "fam": "PWM In", "function": "PWM In (DS6101) - duty cycle",
     "conv": "duty 0..100 %"},
    {"id": "V2", "label": "Steering actuator command", "target": "VCU STEER_ACT_PWM X2-08", "fam": "PWM In", "function": "PWM In (DS6101) - duty cycle",
     "conv": "duty 0..100 %"},
    {"id": "V3", "label": "Steering direction", "target": "VCU STEER_DIR X2-09", "fam": "Digital In", "function": "Digital In (DS6101)",
     "conv": "0 / 1"},
]

CAN_MESSAGES = [
    {"name": "ESP_Status", "id": "0x200", "node": "ESP_ECU (simulated)", "content": "vehicle speed, longitudinal accel, lateral accel, yaw rate"},
    {"name": "EPS_Status", "id": "0x210", "node": "EPS_ECU (simulated)", "content": "steering angle (DBC scaling 0.1)"},
    {"name": "BMS_Status", "id": "-", "node": "BMS_ECU (simulated)", "content": "battery status (see DBC)"},
    {"name": "GATEWAY", "id": "-", "node": "GATEWAY (simulated)", "content": "gateway node (see DBC)"},
    {"name": "VCU_Cmd", "id": "-", "node": "VCU (real node)", "content": "inspected only, not simulated"},
]


def compile_rules():
    out = []
    for r in MAPPING_RULES:
        rr = dict(r)
        rr["_pats"] = [re.compile(p) for p in r["patterns"]]
        rr["_iface"] = re.compile(r["iface"]) if r.get("iface") else None
        rr["_excl"] = NOISE_RE if r["bucket"] in ("A", "B") else None
        out.append(rr)
    return out


def match_role(name: str, pats) -> bool:
    return any(re.search(p, name) for p in pats)


# =============================================================================
# 5. MAPPING PLAN, LOGGING PLAN, CROSS-CHECKS
# =============================================================================
def assign_buckets(R: dict):
    rules = compile_rules()
    for row in R["catalog"]:
        row["bucket"], row["rule"], row["reason"] = "D", "", "no mapping rule - internal / ControlDesk log only"
        for r in rules:
            if r["dir"] and r["dir"] != row["dir"]:
                continue
            if r["_iface"] and not r["_iface"].search(row["iface"]):
                continue
            if r["_excl"] and r["_excl"].search(row["name"]):
                continue
            if any(p.search(row["name"]) for p in r["_pats"]):
                row["bucket"], row["rule"], row["reason"] = r["bucket"], r["id"], r["label"]
                break
    R["bucket_counts"] = dict(collections.Counter(r["bucket"] for r in R["catalog"]))


def _status(rule, found_kind):
    if found_kind == "none":
        if rule["bucket"] in ("C", "D"):
            return "not present in this model", "info"
        return "NOT FOUND IN MODEL", "bad"
    if "BusManager" in rule["needs"] and not BUS_MANAGER_LICENCE_OK:
        return "BLOCKED - Bus Manager licence", "block"
    if found_kind == "deep":
        if rule["bucket"] in ("C", "D"):
            return "present inside the model (not at an interface)", "info"
        return "FOUND DEEP - route to a Model Port Block", "warn"
    if rule["bucket"] == "D":
        return "log only", "info"
    if rule["bucket"] == "C" and not rule["needs"]:
        return "do not connect (open loop)", "info"
    if not PROCESSING_UNIT_ASSIGNED:
        return "READY offline - hardware assignment pending", "ok"
    return "READY", "ok"


def build_mapping(R: dict) -> dict:
    rules = compile_rules()
    names = R["_all_names"]
    rows = []
    for r in rules:
        cands = [c for c in R["catalog"] if c["rule"] == r["id"]]
        pref = r.get("prefer") or []
        def _rank(c, r=r):
            for i, p in enumerate(r["_pats"]):
                if p.search(c["name"]):
                    return i
            return 99
        cands.sort(key=lambda c: (0 if c["iface"] in pref else 1, 0 if c["rel_depth"] == 0 else 1, 1 if c["width"] > 1 else 0, _rank(c), c["rel_depth"], c["name"]))
        pick = cands[0] if cands else None
        kind = "interface" if pick else "none"
        deep = None
        if not pick:
            for nm, (pth, cnt) in names.items():
                if any(p.search(nm) for p in r["_pats"]) and r["_iface"] is None and not (r["_excl"] and r["_excl"].search(nm)):
                    deep = (nm, pth)
                    break
            if deep:
                kind = "deep"
        status, skind = _status(r, kind)
        warn = []
        if pick:
            if pick["width"] > 1:
                warn.append("vector signal, width %d - map element-wise or split first" % pick["width"])
            if pick["dtype"] not in ("inherit", "double"):
                warn.append("data type %s (function blocks expect Float64)" % pick["dtype"])
        rows.append({
            "id": r["id"], "role": r["label"], "bucket": r["bucket"], "dir": r["dir"] or "any",
            "model_signal": pick["name"] if pick else (deep[0] if deep else "(not found)"),
            "unit": pick["unit"] if pick else "", "iface": pick["iface"] if pick else "",
            "sim_path": pick["sim_path"] if pick else (deep[1] if deep else ""),
            "alternatives": [c["iface"] + ": " + c["name"] for c in cands[1:6]],
            "n_candidates": len(cands), "hw": r["hw"], "fam": r["fam"], "count": r["count"],
            "function": r["function"], "target": r["target"], "conv": r["conv"],
            "needs": r["needs"], "status": status, "status_kind": skind,
            "notes": " ".join([r["notes"]] + warn).strip(), "src": r["src"], "kind": "model signal",
        })
    for v in VIRTUAL_ROWS:
        rows.append({
            "id": v["id"], "role": v["label"], "bucket": "C", "dir": "in (new)", "model_signal": "(new landing Inport needed)",
            "unit": "", "iface": "NEW: e.g. VCU_Monitor", "sim_path": "", "alternatives": [], "n_candidates": 0,
            "hw": "PWM / digital input", "fam": v["fam"], "count": 1, "function": v["function"], "target": v["target"],
            "conv": v["conv"], "needs": ["DS6101"],
            "status": "MODEL CHANGE needed - add monitor Inport", "status_kind": "warn",
            "notes": "No existing port is meant to receive this: add terminated monitor Inports (not ExternalECU_/ExternalPlant_ - that closes the loop), rebuild, re-import. See Phase 3b.",
            "src": "Table 3.6, Fig 3.6", "kind": "VCU output (monitor)",
        })
    bom = collections.OrderedDict()
    for r in rows:
        if not r["fam"] or r["bucket"] == "D":
            continue
        e = bom.setdefault(r["fam"], {"fam": r["fam"], "count": 0, "items": [], "needs": set(), "blocked": False})
        e["count"] += r["count"]
        e["items"].append("%s -> %s" % (r["role"], r["target"]))
        e["needs"].update(r["needs"])
        if r["status_kind"] == "block":
            e["blocked"] = True
    bom_list = []
    for e in bom.values():
        bom_list.append({"fam": e["fam"], "count": e["count"], "items": e["items"],
                         "needs": sorted(e["needs"]), "blocked": e["blocked"]})
    lut = []
    for p in (0, 10, 25, 50, 75, 100):
        v1 = 0.5 + 0.04 * p
        lut.append({"x": p, "app1": round(v1, 3), "app2": round(v1 / 2.0, 3), "brk_press": round(v1, 3)})
    return {"rows": rows, "bom": bom_list, "lut": lut}


def find_matches(R: dict, pats, limit=6):
    """Find signals for a role: interface rows first, then anywhere in the model."""
    res, seen = [], set()
    cat = [c for c in R["catalog"] if match_role(c["name"], pats)]
    def _prank(nm):
        for i, p in enumerate(pats):
            if re.search(p, nm):
                return i
        return 99
    cat.sort(key=lambda c: (1 if NOISE_RE.search(c["name"]) else 0, 1 if c["width"] > 1 else 0, _prank(c["name"]),
                            c["rel_depth"], 0 if c["dir"] == "out" else 1, c["iface"], c["name"]))
    for c in cat:
        if c["name"] in seen:
            continue
        seen.add(c["name"])
        res.append({"name": c["name"], "where": "interface", "iface": c["iface"], "path": c["sim_path"],
                    "dir": c["dir"], "unit": c["unit"], "width": c["width"]})
        if len(res) >= limit:
            return res
    for nm, (pth, cnt) in R["_all_names"].items():
        if nm in seen or not match_role(nm, pats) or NOISE_RE.search(nm):
            continue
        seen.add(nm)
        base, unit = split_unit(nm)
        res.append({"name": nm, "where": "internal", "iface": "", "path": pth, "dir": "?", "unit": unit,
                    "width": width_hint(nm)})
        if len(res) >= limit:
            break
    return res


def build_logging(R: dict) -> dict:
    rows = []
    flags = R.get("logged_flags", {})
    for tc in TEST_CASES:
        for role in tc["roles"]:
            matches = find_matches(R, ROLE_PATTERNS[role], limit=2 if role in ("wheel",) else 5)
            if not matches:
                rows.append({"tc": tc["id"], "role": ROLE_LABEL[role], "signal": "(not found)", "unit": "",
                             "where": "-", "path": "", "flag": "", "advice": "No signal matched %s - check the name in ControlDesk's variable browser."
                             % ", ".join(ROLE_PATTERNS[role]), "sdf": ""})
                continue
            for mt in matches:
                fl = ",".join(flags.get(mt["name"], []))
                if mt["where"] == "interface":
                    adv = "At a model interface - normally available as a variable; confirm in the .sdf."
                else:
                    adv = ("Internal signal - only in the .sdf if marked as test point / logged / given a storage class; "
                           "otherwise route it out through a Model Port Block.")
                rows.append({"tc": tc["id"], "role": ROLE_LABEL[role], "signal": mt["name"], "unit": mt["unit"],
                             "where": mt["where"], "path": mt["path"], "flag": fl or "-", "advice": adv, "sdf": ""})
    uniq = []
    seen = set()
    for r in rows:
        if r["signal"] not in seen and r["signal"] != "(not found)":
            seen.add(r["signal"])
            uniq.append(r["signal"])
    return {"rows": rows, "unique_signals": uniq}


def doc_consistency(R: dict) -> list:
    out = []
    for label, pat in DOCUMENTED_SIGNALS:
        rx = re.compile(pat)
        at_if = [c for c in R["catalog"] if rx.search(c["name"])]
        if at_if:
            at_if.sort(key=lambda c: (c["rel_depth"], c["iface"]))
            c = at_if[0]
            out.append({"documented": label, "status": "FOUND at interface", "kind": "ok",
                        "model_name": c["name"], "where": c["iface"] + " (" + c["via"] + ")", "path": c["sim_path"]})
            continue
        hit = next(((nm, v[0]) for nm, v in R["_all_names"].items() if rx.search(nm)), None)
        if hit:
            out.append({"documented": label, "status": "FOUND inside model only", "kind": "warn",
                        "model_name": hit[0], "where": "internal", "path": hit[1]})
        else:
            out.append({"documented": label, "status": "NOT FOUND", "kind": "bad", "model_name": "", "where": "", "path": ""})
    return out


# ------------------------------------------------------------------ optional inputs
def _read_loose(path: str, limit=300 * 1048576):
    with open(path, "rb") as f:
        data = f.read(limit)
    if data[:2] in (b"\xff\xfe", b"\xfe\xff") or data[:200].count(b"\x00") > 40:
        return data.decode("utf-16", "ignore"), "utf-16"
    return data.decode("latin-1", "ignore"), "latin-1"


def check_sdf(R: dict, path: str, names) -> dict:
    txt, enc = _read_loose(path)
    tokens = set(re.findall(r"(?:[^\s\"'<>=;|\\/\[\]]|\[[^\]]*\])+", txt))
    stems = {t.split("[")[0] for t in tokens}
    res = {}
    for nm in names:
        if nm in tokens:
            res[nm] = "exact"
        elif nm.split("[")[0] in stems:
            res[nm] = "stem only"
        else:
            res[nm] = "missing"
    head = [l.strip()[:140] for l in txt.splitlines()[:8]]
    return {"path": path, "size_mb": round(os.path.getsize(path) / 1048576.0, 2), "encoding": enc,
            "tokens": len(tokens), "results": res, "head": head}


TEXT_EXT = (".yaml", ".yml", ".xml", ".json", ".txt", ".log", ".cfdwif", ".cfd", ".ini", ".csv", ".cfdproject")


def scan_configdesk(folder: str, names) -> dict:
    info = {"folder": folder, "files": 0, "scanned": 0, "rta": [], "sdf": [], "mpb_hits": {}, "name_hits": {},
            "no_pu_msgs": 0, "pu_mentions": 0, "task_hits": 0, "bus_mentions": 0, "largest": []}
    mpb_counts = collections.Counter()
    name_counts = collections.Counter()
    sizes = []
    for root, _d, files in os.walk(folder):
        for fn in files:
            p = os.path.join(root, fn)
            info["files"] += 1
            try:
                sz = os.path.getsize(p)
            except OSError:
                continue
            sizes.append((sz, os.path.relpath(p, folder)))
            low = fn.lower()
            if low.endswith(".rta"):
                info["rta"].append(os.path.relpath(p, folder))
            if low.endswith(".sdf"):
                info["sdf"].append(os.path.relpath(p, folder))
            if low.endswith(TEXT_EXT) and sz < 25 * 1048576:
                try:
                    with open(p, "r", encoding="utf-8", errors="ignore") as f:
                        t = f.read()
                except OSError:
                    continue
                info["scanned"] += 1
                for nm in MODEL_PORT_BLOCKS:
                    mpb_counts[nm] += t.count(nm)
                for nm in names:
                    c = t.count(nm)
                    if c:
                        name_counts[nm] += c
                info["no_pu_msgs"] += t.lower().count("no processing unit")
                info["pu_mentions"] += t.count("ProcessingUnit")
                info["task_hits"] += t.count("Periodic Task")
                info["bus_mentions"] += t.count("BusConfiguration") + t.count("Bus Configuration")
    info["mpb_hits"] = dict(mpb_counts)
    info["name_hits"] = dict(name_counts.most_common(60))
    info["largest"] = [{"file": f, "mb": round(s / 1048576.0, 2)} for s, f in sorted(sizes, reverse=True)[:5]]
    return info


# =============================================================================
# 6. ISSUES
# =============================================================================
def build_issues(R: dict, mapping: dict, sdf=None, cfd=None) -> list:
    iss = []

    def add(sev, area, title, detail, action=""):
        iss.append({"sev": sev, "area": area, "title": title, "detail": detail, "action": action})

    cfg = R["config"]
    st = cfg.get("SolverType", "")
    if st and st.lower() != "fixed-step":
        add("high", "Real time", "Solver type is '%s'" % st, "SCALEXIO needs a fixed-step solver.", "Set fixed-step (ode1 for ASM).")
    fs = cfg.get("FixedStep", "")
    if fs:
        try:
            v = float(fs)
            if abs(v - TASK_RATE_S) > 1e-9:
                add("high", "Real time", "Fixed step %s s differs from the %s s task" % (fs, TASK_RATE_S),
                    "Task period and solver step must agree.", "Use 0.001 s or change the task period.")
        except ValueError:
            add("info", "Real time", "Fixed step is the workspace variable '%s'" % fs,
                "Value is resolved when MATLAB initialises the ASM workspace (go / initialisation script).",
                "Initialise the model first, then check that the step is 0.001 s before importing into ConfigurationDesk.")
    if cfg.get("Solver") and cfg["Solver"] != "ode1":
        add("info", "Real time", "Solver is '%s' (ASM default for HIL is ode1)" % cfg["Solver"], "", "Confirm this is intended.")
    for k, v in R["rt_flags"].items():
        sev = "high" if k == "StopSimulation" else ("medium" if k in ("ToWorkspace", "ToFile", "FromWorkspace", "FromFile", "MATLABFcn") else "low")
        add(sev, "Real time", "%d x %s block" % (v["count"], k), v["why"] + ". Example: " + v["examples"][0], "Remove or comment out before the real-time build." if sev != "low" else "Harmless; ignored by code generation.")
    for k, v in R["sfunctions"].items():
        add("medium", "Real time", "S-function '%s' (%d blocks)" % (k, v["count"]),
            "S-functions need a compiled implementation for the SCALEXIO target. Example: " + v["examples"][0],
            "Confirm the dSPACE/ASM library provides it for SCALEXIO.")
    if R["model"]["model_references"]:
        add("info", "Structure", "%d Model Reference block(s)" % R["model"]["model_references"],
            "Referenced models are not inside this .slx and are not analysed here.", "Analyse each referenced model too.")
    if R["model"]["orphan_systems"]:
        add("info", "Structure", "%d system file(s) not reachable from the root" % R["model"]["orphan_systems"],
            "Usually library/chart content.", "")
    for nm in MODEL_PORT_BLOCKS:
        if not R["mpb"]["found"].get(nm):
            alt = R["mpb"]["loose"].get(nm)
            add("medium", "ConfigurationDesk", "Model Port Block '%s' not found as a subsystem" % nm,
                ("A block with that name exists but is not a subsystem: %s" % alt[0]) if alt else
                "No subsystem with this exact name. ConfigurationDesk may derive it from another structure.",
                "Open the Model-Function view and note which Simulink path it points to.")
    for it in R["interfaces"]:
        if it.get("trace_limited"):
            add("medium", "Analysis", "Bus trace of '%s' stopped early (%d branch(es))" % (it["label"], it["trace_limited"]),
                "The signal list for this interface may be incomplete.", "Re-run after raising Analyzer.MAX_NODES / MAX_DEPTH or send signal_catalog.csv for review.")
    g = R["goto"]
    if g["from_without_goto"]:
        add("medium", "Structure", "%d From tag(s) without a Goto" % len(g["from_without_goto"]),
            ", ".join(g["from_without_goto"][:8]), "Resolve or remove - unresolved tags break the build.")
    if g["global_tags"]:
        add("info", "Structure", "%d global Goto tag(s)" % len(g["global_tags"]),
            "Global tags hide signal flow across subsystems - traced here but easy to miss on the canvas.", "")
    for r in mapping["rows"]:
        if r["status_kind"] == "bad":
            add("high", "Mapping", "%s: '%s' not found" % (r["id"], r["role"]), "No signal matched the expected name pattern.",
                "Check the exact port name in ConfigurationDesk's Model-Function view and edit MAPPING_RULES.")
        elif r["status_kind"] == "warn" and r["kind"] == "model signal":
            add("medium", "Mapping", "%s: '%s' is internal only" % (r["id"], r["role"]), r["model_signal"] + " at " + r["sim_path"],
                "Expose it through a Model Port Block before mapping.")
    blocked = [r for r in mapping["rows"] if r["status_kind"] == "block"]
    if blocked:
        add("high", "Licence", "%d CAN mapping(s) blocked by the Bus Manager licence" % len(blocked),
            ", ".join(r["id"] for r in blocked), "Renew the Bus Manager licence for release 2026-A, or start with the analog/digital signals.")
    wide = [c for c in R["catalog"] if c["width"] > 1 and c["dir"] == "out" and c["rel_depth"] == 0]
    if wide:
        add("info", "Mapping", "%d vector signal(s) at interfaces" % len(wide),
            ", ".join(sorted({c["name"] for c in wide})[:4]), "Function blocks take scalars - map elements individually.")
    nondbl = [c for c in R["catalog"] if c["rel_depth"] == 0 and c["dtype"] not in ("inherit", "double")]
    if nondbl:
        add("medium", "Mapping", "%d interface port(s) with explicit non-double type" % len(nondbl),
            ", ".join(sorted({c["port"] + ":" + c["dtype"] for c in nondbl})[:5]), "Check against the function block data types.")
    if not R["logged_flags"]:
        add("info", "Logging", "No signal is flagged for logging / test point in the model",
            "ControlDesk can read model-port variables, but internal signals need test points or a storage class to appear in the .sdf.",
            "Mark the internal signals you need (see logging plan).")
    if R["callbacks"]:
        add("info", "Workflow", "Model callbacks present: %s" % ", ".join(R["callbacks"]),
            short(" | ".join("%s: %s" % kv for kv in R["callbacks"].items()), 200),
            "Run them (ASM 'go' initialisation) before building or importing - the model depends on workspace data.")
    ext = [c for c in R["catalog"] if c["rule"] == "C1" and c["rel_depth"] == 0]
    if ext:
        add("info", "Mapping", "%d External* inport(s) present" % len(ext),
            "They substitute an external ECU/plant. Leave unconnected in the open-loop configuration.", "")
    if sdf:
        miss = [n for n, s in sdf["results"].items() if s == "missing"]
        if miss:
            add("high", "ControlDesk", "%d requested signal(s) are missing in the .sdf" % len(miss), ", ".join(miss[:8]),
                "Add test points / route through a Model Port Block, rebuild, import the new .sdf.")
    if cfd:
        if not cfd["rta"] or not cfd["sdf"]:
            add("medium", "ConfigurationDesk", "No .rta / .sdf found in the ConfigurationDesk folder",
                "%d files scanned (%d text files)." % (cfd["files"], cfd["scanned"]), "Build the application first.")
        if cfd["no_pu_msgs"]:
            add("high", "ConfigurationDesk", "'No processing unit' message still present in logs", "%d occurrence(s)" % cfd["no_pu_msgs"],
                "Assign the free SCALEXIO processing unit (never another team's).")
    order = {"high": 0, "medium": 1, "low": 2, "info": 3}
    iss.sort(key=lambda i: (order.get(i["sev"], 9), i["area"]))
    return iss


# =============================================================================
# 7. REPORT WRITERS  (HTML, CSV, JSON, DOT, MF4 template)
# =============================================================================
KIND_OF_SEV = {"high": "bad", "medium": "warn", "low": "info", "info": "info"}


def badge(text, kind="info"):
    return Raw('<span class="b %s">%s</span>' % (kind, esc(text)))


def code(text):
    return Raw("<code>%s</code>" % esc(text))


def md(s: str) -> Raw:
    """Escape, then turn `x` into <code>x</code>."""
    return Raw(re.sub(r"`([^`]+)`", r"<code>\1</code>", esc(s)))


def cell(x):
    return x if isinstance(x, Raw) else esc(x)


def table(headers, rows, tid=None, filt=False, extra_cls=""):
    out = []
    if filt and tid:
        out.append('<input class="flt" data-t="%s" placeholder="filter rows..." aria-label="filter table">' % tid)
    out.append('<div class="tw"><table%s class="%s"><thead><tr>%s</tr></thead><tbody>' % (
        (' id="%s"' % tid) if tid else "", extra_cls, "".join("<th>%s</th>" % esc(h) for h in headers)))
    for r in rows:
        out.append("<tr>%s</tr>" % "".join("<td>%s</td>" % cell(c) for c in r))
    out.append("</tbody></table></div>")
    return "".join(out)


def kv_table(pairs):
    return '<div class="tw"><table class="kv">%s</table></div>' % "".join(
        "<tr><th>%s</th><td>%s</td></tr>" % (esc(k), cell(v)) for k, v in pairs)


def section(sid, title, body, note=""):
    return '<section id="%s"><h2>%s</h2>%s%s</section>' % (sid, esc(title), ('<p class="note">%s</p>' % note) if note else "", body)


def split_path(p: str):
    return [x for x in re.split(r"(?<!/)/(?!/)", p)]


def tree_text(node, indent=0, lines=None, limit=70):
    if lines is None:
        lines = []
    if len(lines) >= limit:
        return lines
    nm = node.get("name") or ""
    if node.get("kind") == "bus":
        lines.append("%s[bus] %s  (%d elements)" % ("  " * indent, nm or "(unnamed)", len(node.get("children", []))))
        for ch in node.get("children", []):
            tree_text(ch, indent + 1, lines, limit)
            if len(lines) >= limit:
                lines.append("%s..." % ("  " * (indent + 1)))
                break
    else:
        lines.append("%s%s%s" % ("  " * indent, nm or "(unnamed)", "   <- %s" % node.get("src") if node.get("src") in ("Constant", "Ground", "unconnected") else ""))
    return lines


# ------------------------------------------------------------------ hierarchy html
def hierarchy_html(R, depth_html, max_nodes=700):
    rows = R["hierarchy"]
    iface_paths = {r["path"] for r in rows if r["interface"]}
    keep_prefix = set()
    for p in iface_paths:
        parts = split_path(p)
        for i in range(1, len(parts) + 1):
            keep_prefix.add("/".join(parts[:i]))
    tree = {}
    info = {}
    for r in rows:
        parts = tuple(split_path(r["path"]))
        info[parts] = r
        node = tree
        for pt in parts:
            node = node.setdefault(pt, {})
    count = [0]

    def render(node, parts):
        out = []
        for name in sorted(node.keys(), key=lambda s: (-len(node[s]) > 0, s)):
            p = parts + (name,)
            r = info.get(p)
            if r is None:
                continue
            show = r["depth"] <= depth_html or "/".join(p) in keep_prefix
            if not show:
                continue
            count[0] += 1
            if count[0] > max_nodes:
                out.append("<li class='note'>... (tree truncated - see hierarchy.csv)</li>")
                return "".join(out)
            kids = render(node[name], p)
            bad = badge("interface", "ok") if r["interface"] else ""
            label = "%s <span class='note'>blocks %d · subsystems %d · in %d / out %d%s</span> %s" % (
                esc(name), r["blocks"], r["subsystems"], r["inports"], r["outports"],
                (" · lib links %d" % r["library_links"]) if r["library_links"] else "", bad)
            if kids:
                out.append("<li><details%s><summary>%s</summary><ul>%s</ul></details></li>" % (
                    " open" if r["depth"] < 1 else "", label, kids))
            else:
                out.append("<li>%s</li>" % label)
        return "".join(out)

    return "<ul class='tree'>%s</ul>" % render(tree, ())


# ------------------------------------------------------------------ ConfigurationDesk / ControlDesk steps
def build_steps(R, mapping, logging):
    nA = sum(1 for r in mapping["rows"] if r["bucket"] == "A")
    nB = sum(1 for r in mapping["rows"] if r["bucket"] == "B")
    bom = {b["fam"]: b for b in mapping["bom"]}

    def n(f):
        return bom.get(f, {}).get("count", 0)

    mpb_txt = ", ".join(MODEL_PORT_BLOCKS)
    steps = [
        ("Phase 0 - Before you start (safety and prerequisites)", [
            "Confirm nobody else's application is running on the SCALEXIO. Never assign, unload or overwrite another team's application or processing unit - only use the unit that is free for you.",
            "Work only inside `%s` / `%s`. Do not use Import Hardware / Assign / Build / Start on shared hardware until you have checked the point above." % (PROJECT["configdesk_project"], PROJECT["configdesk_application"]),
            "Initialise the ASM model in MATLAB first (your offline run used `go('simmode','PC',...)`; check the ASM documentation for the simmode that applies to a real-time build). The model uses workspace data (e.g. `SIM.StepSize.v`), so it must be initialised before it is imported.",
            "Solver must be fixed-step with a 1 ms step to match `%s`." % HARDWARE["task"],
            "Bus Manager licence for release 2026-A is %s - CAN rows in the mapping plan are %s." % (
                "valid" if BUS_MANAGER_LICENCE_OK else "EXPIRED", "available" if BUS_MANAGER_LICENCE_OK else "blocked until it is renewed"),
        ]),
        ("Phase 1 - Verify the imported model topology", [
            "Open the **Model-Function** view and expand the Model Port Blocks (%s). This report found them as: %s." % (
                mpb_txt, "; ".join("%s=%s" % (k, ("%s (in %d / out %d)" % (v[0]["path"].split("/", 1)[-1], v[0]["in"], v[0]["out"])) if v else "NOT FOUND")
                                   for k, v in R["mpb"]["found"].items())),
            "Compare the port names in ConfigurationDesk with the **interface tables** in this report. If a name or count differs, trust ConfigurationDesk and edit `MAPPING_RULES` in the script.",
            "If you add the monitor ports (see Phase 3b) or change the model, update/re-import the model topology afterwards so the new ports appear.",
        ]),
        ("Phase 2 - External device (the VCU) and hardware topology", [
            "In the **External Devices** browser create (or import, if your release offers it) a device `VCU` and add the pins from the *VCU pin table* in the mapping section: %s." % ", ".join(
                p[1] for p in VCU_PIN_TABLE[:9]),
            "Offline (shared hardware busy): you can prepare the device and the function blocks without assigning hardware channels.",
            "On free hardware only: import / reference the hardware topology (DS6101 in slot %d, DS6342 in slot %d) and assign the processing unit to `ProcessingUnitApplication_1`. The earlier build error 'No processing unit assigned' disappears only after this." % (
                HARDWARE["io_slot"], HARDWARE["can_slot"]),
        ]),
        ("Phase 3 - Place the function blocks (bill of materials)", [
            "Open the **Functions** browser and drag the blocks into the **Signal Chain**: Analog Out x %d, Digital Out x %d (DS6101 family); CAN signals x %d through Bus Manager; PWM In x %d and Digital In x %d for the VCU outputs." % (
                n("Analog Out"), n("Digital Out"), n("CAN signal (Bus Manager)"), n("PWM In"), n("Digital In")),
            "Phase 3b - VCU outputs need a landing port: add a small subsystem to the Simulink model with terminated Inports (e.g. `VCU_Monitor/BRK_ACT_PWM`, `STEER_ACT_PWM`, `STEER_DIR`), regenerate, re-import the topology. Do not use the `ExternalECU_*` / `ExternalPlant_*` inports - that would close the loop.",
            "Set each function block's properties: voltage range / scaling (see the conversion table), digital levels (0/12 V), PWM frequency. Take values from the VCU datasheet, not from this report.",
            "System-section blocks (FuSa, Memory, Battery Simulation, ...) are not needed for this signal list; Shutdown Request / System Shutdown / Power Switch are optional later.",
        ]),
        ("Phase 4 - Connect: model port -> function block -> device pin", [
            "In the Signal Chain drag from a **model port** (left side, under its Model Port Block) to the **model-facing port of the function block**; then from the block's **device-facing port** to the pin of the `VCU` device. Do this row by row from the mapping plan (%d driver/sensor rows, %d bucket A and %d bucket B)." % (
                nA + nB, nA, nB),
            "Only connect OUT -> IN with matching meaning, unit and width. Vector ports (e.g. `omega_Wheel[FL;FR;RL;RR]` width 4) must be split first.",
            "Apply conversions: APP1 = 0.5 + 0.04 x pedal[%] V, APP2 = APP1 / 2, BRK_PRESS = 0.5 + 0.04 x p[bar] V, BRK_SW = pedal > 5 %, GEAR_D/GEAR_R from SelectorLever. Do it in the function block if it offers scaling, otherwise in a conditioning subsystem on the model side.",
            "Leave all bucket D signals unconnected - ControlDesk can still record them (Phase 7).",
        ]),
        ("Phase 5 - Restbus with Bus Manager (blocked while the licence is expired)", [
            "Create a **Bus Configuration**, import the DBC (ESP_Status 0x200, EPS_Status 0x210, VCU_Cmd ...), add simulated ECUs ESP_ECU, EPS_ECU, BMS_ECU, GATEWAY and the real node VCU, and request bus access on %s (%s)." % (HARDWARE["can_board"], HARDWARE["can_channel"]),
            "Connect the model ports `Angle_SteeringWheel`, speed, a_x, a_y and yaw rate to the signals of the simulated ECU messages. Do not invent CAN IDs - use the DBC that matches your VCU.",
            "Until the licence is fixed, finish and test everything in Phases 3-4 that does not use CAN.",
        ]),
        ("Phase 6 - Check and build", [
            "Open **Conflicts / Messages**. Resolve unconnected function inputs, type/width mismatches and unresolved ports. A clean list is required for the build.",
            "Assign the free processing unit, then **Build Application**. The build folder must contain a matching **.rta** and **.sdf** created together.",
            "Re-run this script with `--sdf <that .sdf> --configdesk <project folder>` to check that every signal in the logging plan is really visible.",
        ]),
        ("Phase 7 - Hand over to ControlDesk and log", []),
    ]
    cd_steps = [
        "In ControlDesk add the SCALEXIO platform (name must match the registered platform) in your own experiment.",
        "Copy the new `.sdf` to a folder **outside** the ControlDesk project (e.g. `C:\\Temp\\sdf\\`) and import it from there; ControlDesk refuses files inside the project folder. A rebuild always means a new .sdf **and** a new .rta.",
        "Load the matching `.rta`; start it; check the task (%s) runs without overruns." % HARDWARE["task"],
        "Open the **Variable Browser** and search each signal from the logging plan; drag them into instruments of `vehicle.lay` / `dashboard.lay`.",
        "Create **one recorder** (e.g. Recorder 1: 1 ms raster, MF4) and add the unique signals (%d) from the logging plan. Name the files after the tests: `TC01_Steering_<date>.mf4`, `TC02_Acceleration_<date>.mf4`, `TC03_Braking_<date>.mf4`." % len(logging["unique_signals"]),
        "Run each test: choose the scenario, start the recording, start the maneuver (60 s), stop, save. Repeat to check repeatability.",
        "Open-loop rule: actuator signals from the VCU are recorded only; nothing is fed back into the model.",
        "Evaluate the MF4 files with the generated `post_process_mf4_template.py`.",
        "Never send the 60 km/h ModelDesk profiles to the physical VIRYA vehicle (manual maximum 1.39 m/s); physical tests need a separate low-speed profile, emergency stop and supervision.",
    ]
    steps[-1] = (steps[-1][0], cd_steps)
    return steps


MF4_TEMPLATE = r'''#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Template: evaluate ControlDesk MF4 recordings of TC01 (steering), TC02 (acceleration), TC03 (braking).
Generated by slx_signal_mapping_analyzer.py - channel names depend on your ControlDesk variable paths,
so edit SIGNALS below after looking at your first recording (mdf.channels_db).

    pip install asammdf numpy matplotlib
    python post_process_mf4_template.py TC02_Acceleration_20261217.mf4 --tc TC02
"""
import argparse
import re
import sys

import numpy as np
from asammdf import MDF
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# role -> substring(s) of the channel name (the part after the last '/' is compared)
SIGNALS = __SIGNALS__
LIMITS = {   # acceptance limits are "to be agreed" in the project report - fill in when agreed
    "tc02_tracking_error_kmh": None,
    "tc03_stop_time_s": None,
    "tc03_residual_speed_kmh": 0.5,
}


def find_channel(mdf, wanted):
    names = list(mdf.channels_db.keys())
    for w in wanted:
        for n in names:
            if n == w or n.split("/")[-1] == w:
                return n
    for w in wanted:
        stem = w.split("[")[0]
        for n in names:
            if stem and stem in n:
                return n
    return None


def load(mdf, role):
    ch = find_channel(mdf, SIGNALS.get(role, []))
    if ch is None:
        print("  missing channel for role '%s' (looked for %s)" % (role, SIGNALS.get(role)))
        return None, None, None
    s = mdf.get(ch)
    unit = (s.unit or "").strip()
    y = np.asarray(s.samples, dtype=float)
    t = np.asarray(s.timestamps, dtype=float)
    if unit == "m/s" and role in ("vx", "vref"):
        y, unit = y * 3.6, "km/h"
    return t - t[0], y, unit


def tc02(mdf, out):
    t, v, _ = load(mdf, "vx")
    tr, vr, _ = load(mdf, "vref")
    if t is None or tr is None:
        return {}
    vr_i = np.interp(t, tr, vr)
    err = v - vr_i
    res = {"max_abs_error_kmh": float(np.max(np.abs(err))), "rms_error_kmh": float(np.sqrt(np.mean(err ** 2))),
           "final_speed_kmh": float(v[-1])}
    idx = np.where(v >= 59.0)[0]
    res["time_to_59kmh_s"] = float(t[idx[0]]) if idx.size else None
    plt.figure(figsize=(9, 4))
    plt.plot(tr, vr, label="reference")
    plt.plot(t, v, label="vehicle")
    plt.xlabel("t [s]"); plt.ylabel("speed [km/h]"); plt.legend(); plt.grid(True)
    plt.savefig(out, dpi=130, bbox_inches="tight")
    return res


def tc03(mdf, out):
    t, v, _ = load(mdf, "vx")
    tp, p, _ = load(mdf, "pbrk")
    if t is None:
        return {}
    mask = t > 20.0
    stopped = np.where(mask & (v < 0.5))[0]
    res = {"stop_time_s": float(t[stopped[0]]) if stopped.size else None,
           "residual_speed_kmh": float(np.max(np.abs(v[t > (t[stopped[0]] + 2.0)]))) if stopped.size and np.any(t > t[stopped[0]] + 2.0) else None}
    if p is not None:
        res["max_brake_pressure"] = float(np.max(p))
    plt.figure(figsize=(9, 4))
    plt.plot(t, v, label="vehicle speed [km/h]")
    if p is not None:
        plt.plot(tp, p, label="brake pressure")
    plt.xlabel("t [s]"); plt.legend(); plt.grid(True)
    plt.savefig(out, dpi=130, bbox_inches="tight")
    return res


def tc01(mdf, out):
    t, st, _ = load(mdf, "steer")
    ty, yaw, _ = load(mdf, "yaw")
    ta, ay, _ = load(mdf, "ay")
    if t is None:
        return {}
    res = {}
    for name, (a, b) in {"pulse_plus": (10, 16), "pulse_minus": (30, 36)}.items():
        if ty is not None:
            m = (ty >= a) & (ty <= b + 2)
            res[name + "_peak_yaw"] = float(np.max(np.abs(yaw[m]))) if m.any() else None
        if ta is not None:
            m = (ta >= a) & (ta <= b + 2)
            res[name + "_peak_ay"] = float(np.max(np.abs(ay[m]))) if m.any() else None
    plt.figure(figsize=(9, 5))
    plt.plot(t, st, label="steering wheel angle")
    if ty is not None:
        plt.plot(ty, yaw, label="yaw rate")
    if ta is not None:
        plt.plot(ta, ay, label="lateral acceleration")
    plt.xlabel("t [s]"); plt.legend(); plt.grid(True)
    plt.savefig(out, dpi=130, bbox_inches="tight")
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mf4")
    ap.add_argument("--tc", required=True, choices=["TC01", "TC02", "TC03"])
    a = ap.parse_args()
    mdf = MDF(a.mf4)
    out = re.sub(r"\.mf4$", "", a.mf4, flags=re.I) + "_" + a.tc + ".png"
    res = {"TC01": tc01, "TC02": tc02, "TC03": tc03}[a.tc](mdf, out)
    print("Results for", a.tc)
    for k, v in res.items():
        print("  %-28s %s" % (k, v))
    print("plot:", out)


if __name__ == "__main__":
    main()
'''


# ------------------------------------------------------------------ CSV / DOT
def write_csv(path, headers, rows):
    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(headers)
        for r in rows:
            w.writerow(["" if x is None else x for x in r])


def write_outputs(R, mapping, logging, issues, outdir):
    cat_rows = [[c["iface"], c["dir"], c["port_no"], c["port"], c["name"], c["unit"], c["width"], c["dtype"], c["bucket"],
                 c["rule"], c["reason"], c["via"], c["bus_path"], c["sim_path"], c["rel_depth"]] for c in R["catalog"]]
    write_csv(os.path.join(outdir, "signal_catalog.csv"),
              ["interface", "direction(out=model produces)", "port_no", "port", "signal", "unit", "width_hint", "dtype",
               "bucket", "rule", "reason", "found_via", "bus_path", "simulink_path", "depth_below_interface"], cat_rows)
    write_csv(os.path.join(outdir, "mapping_plan.csv"),
              ["id", "role", "bucket", "model_signal", "unit", "interface", "simulink_path", "hardware", "function_block",
               "count", "vcu_target", "conversion", "needs", "status", "notes", "source", "other_candidates"],
              [[r["id"], r["role"], r["bucket"], r["model_signal"], r["unit"], r["iface"], r["sim_path"], r["hw"],
                r["function"], r["count"], r["target"], r["conv"], ", ".join(r["needs"]), r["status"], r["notes"], r["src"],
                " | ".join(r["alternatives"])] for r in mapping["rows"]])
    write_csv(os.path.join(outdir, "logging_plan.csv"),
              ["test_case", "role", "signal", "unit", "where", "simulink_path", "logging_flag", "sdf_status", "advice"],
              [[r["tc"], r["role"], r["signal"], r["unit"], r["where"], r["path"], r["flag"], r["sdf"], r["advice"]]
               for r in logging["rows"]])
    write_csv(os.path.join(outdir, "function_bom.csv"), ["function_family", "count", "needs", "blocked", "used_for"],
              [[b["fam"], b["count"], ", ".join(b["needs"]), "yes" if b["blocked"] else "no", " ; ".join(b["items"])]
               for b in mapping["bom"]])
    write_csv(os.path.join(outdir, "port_inventory.csv"),
              ["path", "kind", "number", "name", "unit", "dtype", "dims", "sample_time", "min", "max", "width_hint",
               "outside_signal", "depth"],
              [[p["path"], p["kind"], p["number"], p["name"], p["unit"], p["dtype"], p["dims"], p["ts"], p["min"], p["max"],
                p["width_hint"], p["outside"], p["depth"]] for p in R["port_inventory"]])
    write_csv(os.path.join(outdir, "hierarchy.csv"),
              ["path", "depth", "blocks", "subsystems", "inports", "outports", "library_links", "interface"],
              [[h["path"], h["depth"], h["blocks"], h["subsystems"], h["inports"], h["outports"], h["library_links"],
                "yes" if h["interface"] else ""] for h in R["hierarchy"]])
    write_csv(os.path.join(outdir, "issues.csv"), ["severity", "area", "title", "detail", "action"],
              [[i["sev"], i["area"], i["title"], i["detail"], i["action"]] for i in issues])
    # DOT (depth <= 2 + interfaces)
    lines = ["digraph model {", "  rankdir=LR; node [shape=box, fontsize=10];"]
    ids = {}
    for h in R["hierarchy"]:
        if h["depth"] <= 2 or h["interface"]:
            ids[h["path"]] = "n%d" % len(ids)
    for h in R["hierarchy"]:
        if h["path"] in ids:
            nm = split_path(h["path"])[-1].replace('"', "'")
            col = ' style=filled fillcolor="#cfe8d5"' if h["interface"] else ""
            lines.append('  %s [label="%s\\nin %d / out %d"%s];' % (ids[h["path"]], nm, h["inports"], h["outports"], col))
            parts = split_path(h["path"])
            par = "/".join(parts[:-1])
            if par in ids:
                lines.append("  %s -> %s;" % (ids[par], ids[h["path"]]))
    lines.append("}")
    with open(os.path.join(outdir, "hierarchy.dot"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    sigs = {role: ROLE_PATTERNS[role][:1] for role in ROLE_PATTERNS}
    best = {}
    for tc in TEST_CASES:
        for role in tc["roles"]:
            for r in logging["rows"]:
                if r["tc"] == tc["id"] and r["role"] == ROLE_LABEL[role] and r["signal"] != "(not found)":
                    best.setdefault(role, [r["signal"]])
                    break
    for role in ROLE_PATTERNS:
        best.setdefault(role, [re.sub(r"[\^\$\(\)\?\!\.\*\\]", "", ROLE_PATTERNS[role][0])])
    with open(os.path.join(outdir, "post_process_mf4_template.py"), "w", encoding="utf-8") as f:
        f.write(MF4_TEMPLATE.replace("__SIGNALS__", json.dumps(best, indent=4)))
    slim = {k: v for k, v in R.items() if not k.startswith("_")}
    slim["mapping"] = mapping
    slim["logging"] = logging
    slim["issues"] = issues
    with open(os.path.join(outdir, "analysis.json"), "w", encoding="utf-8") as f:
        json.dump(slim, f, indent=1, default=str)


# ------------------------------------------------------------------ HTML
CSS = """
:root{--bg:#f6f8fb;--card:#fff;--text:#16212e;--muted:#5b6b7d;--line:#dbe3ec;--accent:#1f4e79;--ok:#1b7f4b;--warn:#b7791f;--bad:#c0392b;--block:#8e2b2b;--info:#52606d;--code:#eef2f7}
@media(prefers-color-scheme:dark){:root{--bg:#10171f;--card:#18222d;--text:#e6edf5;--muted:#9fb0c3;--line:#2b3a4a;--accent:#6fb1ea;--ok:#4cc38a;--warn:#e0b04a;--bad:#ef7b6e;--block:#ff8f8f;--info:#9fb0c3;--code:#223140}}
*{box-sizing:border-box}html{scroll-behavior:smooth}body{margin:0;background:var(--bg);color:var(--text);font:15px/1.5 -apple-system,Segoe UI,Roboto,Helvetica,Arial,sans-serif}
header.top{background:var(--card);border-bottom:1px solid var(--line);padding:14px 16px}
header.top h1{margin:0;font-size:1.3rem}header.top p{margin:2px 0 0;color:var(--muted);font-size:.85rem}
nav{position:sticky;top:0;z-index:5;background:var(--card);border-bottom:1px solid var(--line);padding:6px 12px;display:flex;gap:4px 14px;flex-wrap:wrap;font-size:.85rem}
nav a{color:var(--accent);text-decoration:none;white-space:nowrap}nav a:hover{text-decoration:underline}
main{max-width:1180px;margin:0 auto;padding:8px 16px 60px}
section{margin-top:26px}h2{font-size:1.2rem;color:var(--accent);margin:0 0 8px;border-bottom:1px solid var(--line);padding-bottom:4px}
h3{font-size:1rem;margin:16px 0 6px}.note{color:var(--muted);font-size:.85rem}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:12px 14px;margin:10px 0}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px}
.kpi{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:10px 12px}.kpi b{display:block;font-size:1.6rem;color:var(--accent)}.kpi span{color:var(--muted);font-size:.8rem}
.tw{overflow-x:auto}table{width:100%;border-collapse:collapse;margin:6px 0}th,td{text-align:left;padding:6px 8px;border-bottom:1px solid var(--line);vertical-align:top;font-size:.85rem}
th{color:var(--muted);font-weight:600;position:sticky;top:0;background:var(--card)}table.kv th{width:240px;position:static}
.b{display:inline-block;padding:1px 8px;border-radius:10px;font-size:.72rem;font-weight:700;color:#fff;white-space:normal}td{max-width:380px;word-break:break-word}
.b.ok{background:var(--ok)}.b.warn{background:var(--warn)}.b.bad{background:var(--bad)}.b.info{background:var(--info)}.b.block{background:var(--block)}
code,pre{background:var(--code);border-radius:4px;font-family:Consolas,Menlo,monospace;font-size:.82rem}code{padding:0 4px}pre{padding:8px;overflow:auto;max-height:340px}
input.flt{width:100%;max-width:340px;padding:6px 8px;border:1px solid var(--line);border-radius:6px;background:var(--card);color:var(--text);margin:4px 0}
details>summary{cursor:pointer}ul.tree{list-style:none;padding-left:12px}ul.tree ul{list-style:none;padding-left:18px;border-left:1px dotted var(--line)}
.steps ul{list-style:none;padding-left:0}.steps li{margin:6px 0}.steps label{display:flex;gap:8px;align-items:flex-start}
@media(max-width:640px){main{padding:8px}.kpi b{font-size:1.3rem}}
"""
JS = """
(function(){function $(s,r){return Array.prototype.slice.call((r||document).querySelectorAll(s))}
$('input.flt').forEach(function(i){i.addEventListener('input',function(){var t=document.getElementById(i.dataset.t);var q=i.value.toLowerCase();
$('tbody tr',t).forEach(function(r){r.style.display=r.textContent.toLowerCase().indexOf(q)>-1?'':'none'})})});
$('input.chk').forEach(function(c){var k='slxan:'+c.dataset.k;try{c.checked=localStorage.getItem(k)==='1'}catch(e){}
c.addEventListener('change',function(){try{localStorage.setItem(k,c.checked?'1':'0')}catch(e){}})});})();
"""


def build_html(R, mapping, logging, issues, steps, args, sdf, cfd, doc, depth_html, max_rows):
    M = R["model"]
    gen = R["generated"]
    parts = []
    nav = [("summary", "Summary"), ("model", "Model"), ("rt", "Real-time"), ("hier", "Hierarchy"), ("iface", "Interfaces"),
           ("catalog", "Signal catalog"), ("mapping", "Mapping plan"), ("cdsteps", "ConfigurationDesk steps"),
           ("logging", "ControlDesk logging"), ("checks", "Cross-checks"), ("issues", "Issues"), ("appx", "Appendix")]

    # ---------------- summary
    high = sum(1 for i in issues if i["sev"] == "high")
    med = sum(1 for i in issues if i["sev"] == "medium")
    bc = R.get("bucket_counts", {})
    mapped = [r for r in mapping["rows"] if r["bucket"] in "ABC" and r["kind"] == "model signal" and r["fam"]]
    ready = [r for r in mapped if r["status_kind"] == "ok"]
    kpis = [("Blocks", M["blocks"]), ("Subsystems", M["subsystems"]), ("Interfaces analysed", len(R["interfaces"])),
            ("Catalog signals", len(R["catalog"])), ("To map (A+B)", sum(1 for r in mapping["rows"] if r["bucket"] in ("A", "B"))),
            ("Ready offline", len(ready)), ("Blocked / missing", sum(1 for r in mapping["rows"] if r["status_kind"] in ("block", "bad"))),
            ("Issues high / medium", "%d / %d" % (high, med))]
    body = '<div class="grid">%s</div>' % "".join('<div class="kpi"><b>%s</b><span>%s</span></div>' % (esc(v), esc(k)) for k, v in kpis)
    body += '<div class="card"><h3>What this report tells you</h3><ul>'
    body += "<li>The model <code>%s</code> (%s, saved with %s) has <b>%d</b> interface candidates; <b>%d</b> signals were catalogued (bucket A %d, B %d, C %d, D %d).</li>" % (
        esc(M["name"]), "%.1f MB" % M["size_mb"], esc(M["release"] or "unknown release"), len(R["interfaces"]), len(R["catalog"]),
        bc.get("A", 0), bc.get("B", 0), bc.get("C", 0), bc.get("D", 0))
    body += "<li><b>A</b> = driver command to the VCU, <b>B</b> = simulated sensor to the VCU, <b>C</b> = VCU/actuator back to the model (monitor only in open loop), <b>D</b> = internal, record in ControlDesk only.</li>"
    body += "<li>Function blocks needed: %s.</li>" % esc(", ".join("%s x %d" % (b["fam"], b["count"]) for b in mapping["bom"]))
    body += "<li>%d CAN mapping(s) are %s.</li>" % (sum(1 for r in mapping["rows"] if "BusManager" in r["needs"]),
                                                    "ready" if BUS_MANAGER_LICENCE_OK else "<b>blocked</b> by the Bus Manager licence")
    body += "<li>Processing unit: %s.</li>" % ("assigned" if PROCESSING_UNIT_ASSIGNED else "not assigned yet - the mapping is prepared offline")
    body += "</ul></div>"
    inp = [("SLX model", M["file"]), (".sdf (ControlDesk check)", args.get("sdf") or "not provided - visibility in ControlDesk is NOT verified"),
           ("ConfigurationDesk folder", args.get("configdesk") or "not provided")]
    body += '<div class="card note"><b>Inputs</b>%s<p>Read-only analysis. SLX files store only non-default values: ports shown as <i>inherit</i> are resolved at compile time. Pins, CAN IDs and scaling come from the project report and must be verified against the VCU datasheet / DBC.</p></div>' % kv_table(inp)
    parts.append(section("summary", "Summary", body))

    # ---------------- model
    cfg_rows = [(k, R["config"].get(k, "")) for k in CONFIG_KEYS if k in R["config"]]
    mrows = [("File", M["file"]), ("Size", "%.2f MB, %d zip entries" % (M["size_mb"], M["zip_entries"])),
             ("MATLAB release (from file)", M["release"] or "?"), ("Blocks / lines", "%d / %d" % (M["blocks"], M["lines"])),
             ("System files (reachable / orphan)", "%d (%d / %d)" % (M["systems"], M["reachable_systems"], M["orphan_systems"])),
             ("Library-linked blocks", M["library_links"]), ("Model references", M["model_references"]),
             ("Stateflow charts", M["stateflow_charts"]), ("Variant subsystems", M["variant_subsystems"]),
             ("Distinct signal names", R["all_names_count"])]
    for k, v in R["meta"].items():
        mrows.append((k, short(v, 160)))
    body = kv_table(mrows)
    if M["errors"]:
        body += "<p class='note'>Read errors: %s</p>" % esc("; ".join(M["errors"][:5]))
    body += "<h3>Solver / logging configuration (configSet)</h3>" + (kv_table(cfg_rows) if cfg_rows else "<p class='note'>no configSet found</p>")
    if R["callbacks"]:
        body += "<h3>Model callbacks</h3>" + "".join("<p><b>%s</b></p><pre>%s</pre>" % (esc(k), esc(v[:1200])) for k, v in R["callbacks"].items())
    body += "<h3>Most common block types</h3>" + table(["Block type", "Count"], [[k, v] for k, v in R["block_types"]])
    body += "<h3>Libraries</h3>" + table(["Library", "Links", "Example"], [[l["library"], l["links"], short(l["example"], 110)] for l in R["libraries"]])
    parts.append(section("model", "Model overview", body))

    # ---------------- real-time
    body = ""
    if R["rt_flags"]:
        body += "<h3>Blocks that do not belong on a real-time target</h3>" + table(
            ["Block", "Count", "Why", "Example"], [[k, v["count"], v["why"], short(v["examples"][0], 90)] for k, v in R["rt_flags"].items()])
    else:
        body += "<p>No non-real-time blocks (To Workspace, Scope, ...) found.</p>"
    if R["sfunctions"]:
        body += "<h3>S-functions</h3>" + table(["Function", "Blocks", "Example"], [[k, v["count"], short(v["examples"][0], 100)] for k, v in R["sfunctions"].items()])
    body += "<h3>Sample times (explicit values only)</h3>" + (table(["SampleTime", "Blocks", "Example"], [[s["value"], s["blocks"], short(s["example"], 90)] for s in R["sample_times"]]) if R["sample_times"] else "<p class='note'>All blocks inherit - rate comes from the solver step.</p>")
    body += "<p class='note'>Continuous blocks (solved by the fixed-step solver): %s</p>" % esc(json.dumps(R["continuous"]) if R["continuous"] else "none")
    g = R["goto"]
    body += "<h3>Goto / From connectivity</h3><p>%d Goto, %d From, %d tags. From without Goto: %s. Global tags: %s.</p>" % (
        g["gotos"], g["froms"], g["tags"], esc(", ".join(g["from_without_goto"][:10]) or "none"), esc(", ".join(g["global_tags"][:10]) or "none"))
    parts.append(section("rt", "Real-time readiness", body, "Checks the model for things that cause trouble when it is built for SCALEXIO."))

    # ---------------- hierarchy
    parts.append(section("hier", "Subsystem hierarchy", hierarchy_html(R, depth_html),
                         "Shown to depth %d plus the path to every interface; complete list in hierarchy.csv / hierarchy.dot." % depth_html))

    # ---------------- interfaces
    mp = R["mpb"]
    body = "<h3>Model Port Block candidates</h3>" + table(
        ["Expected block", "Found as subsystem", "Path (shallowest)", "In / Out"],
        [[nm, badge("yes", "ok") if mp["found"][nm] else badge("no", "warn"),
          code(mp["found"][nm][0]["path"]) if mp["found"][nm] else (code(mp["loose"][nm][0]) if mp["loose"].get(nm) else "-"),
          ("%d / %d" % (mp["found"][nm][0]["in"], mp["found"][nm][0]["out"])) if mp["found"][nm] else "-"] for nm in mp["expected"]])
    body += "<p class='note'>ConfigurationDesk's Model-Function view is authoritative. If a block is missing here, note which Simulink path ConfigurationDesk shows for it.</p>"
    body += "<h3>Interface overview</h3>" + table(
        ["Interface", "Role", "Path", "In ports", "Out ports", "Out signals", "In consumers", "Tied-off outputs", "Terminated inputs"],
        [[i["label"], i["role"], code(i["path"]), len(i["inports"]), len(i["outports"]), i["n_out_leaves"], i["n_in_leaves"],
          i["tied_off"], i["terminated"]] for i in R["interfaces"]], tid="t_if", filt=True)
    for it in R["interfaces"]:
        inner = ""
        if it["outports"]:
            inner += "<h3>Output ports (model produces)</h3>" + table(
                ["#", "Port", "Unit", "Type", "Dims", "Signals"],
                [[o["number"], o["name"], o["unit"], o["dtype"], o["dims"], len(o["leaves"])] for o in it["outports"]])
            for o in it["outports"][:6]:
                inner += "<details><summary>Bus structure of <code>%s</code></summary><pre>%s</pre></details>" % (
                    esc(o["name"]), esc("\n".join(tree_text(o["tree"]))))
        if it["inports"]:
            inner += "<h3>Input ports (model consumes)</h3>" + table(
                ["#", "Port", "Type", "Dims", "Fed from (parent level)", "Used by"],
                [[i["number"], i["name"], i["dtype"], i["dims"], short(i["outside"], 50),
                  short(", ".join(c["name"] for c in i["consumers"][:8]) + (" ..." if len(i["consumers"]) > 8 else ""), 160)]
                 for i in it["inports"]])
        body += "<details class='card'><summary><b>%s</b> <span class='note'>%s - in %d / out %d</span></summary>%s</details>" % (
            esc(it["label"]), esc(it["path"]), len(it["inports"]), len(it["outports"]), inner or "<p class='note'>no ports</p>")
    parts.append(section("iface", "Model interfaces (inputs and outputs)", body))

    # ---------------- catalog
    cat = sorted(R["catalog"], key=lambda c: ({"A": 0, "B": 1, "C": 2, "D": 3}.get(c["bucket"], 4), c["rel_depth"], c["iface"], c["name"]))
    shown = cat[:max_rows]
    body = table(["Interface", "Dir", "Port", "Signal", "Unit", "W", "Bucket", "Rule", "Found via", "Simulink path"],
                 [[c["iface"], c["dir"], short(c["port"], 28), c["name"], c["unit"], c["width"], badge(c["bucket"], {"A": "ok", "B": "ok", "C": "warn"}.get(c["bucket"], "info")),
                   c["rule"], c["via"], short(c["sim_path"], 70)] for c in shown], tid="t_cat", filt=True)
    cn = "Showing %d of %d rows (buckets A-C first). Complete list: signal_catalog.csv." % (len(shown), len(cat))
    parts.append(section("catalog", "Signal catalog", body, "dir = out: the model produces the signal; in: the model consumes it. " + cn))

    # ---------------- mapping
    st_rows = []
    for r in mapping["rows"]:
        st_rows.append([r["id"], r["role"], badge(r["bucket"], {"A": "ok", "B": "ok", "C": "warn"}.get(r["bucket"], "info")),
                        Raw("%s<div class='note'>%s</div>" % (esc(r["model_signal"]), esc(short(r["sim_path"], 80)))),
                        r["function"], r["target"], r["conv"], badge(r["status"], r["status_kind"]), short(r["notes"], 150)])
    body = table(["ID", "Signal role", "Bkt", "Model signal / path", "ConfigurationDesk function", "VCU target", "Conversion", "Status", "Notes"],
                 st_rows, tid="t_map", filt=True)
    body += "<h3>How the mapping works in ConfigurationDesk</h3><ul>" \
            "<li>The model exposes <b>model ports</b> (grouped in Model Port Blocks).</li>" \
            "<li>A <b>function block</b> represents what the hardware does (e.g. Analog Out) and has a model-facing and a device-facing side.</li>" \
            "<li>In the <b>Signal Chain</b> you connect model port -> function block -> external-device pin. Direction rule: model OUT feeds hardware; hardware IN feeds a model IN.</li>" \
            "<li>CAN is different: model ports connect to the signals of a <b>Bus Configuration</b> (Bus Manager), not to an I/O function.</li></ul>"
    body += "<h3>Function block bill of materials</h3>" + table(
        ["Function family", "Count", "Hardware", "Used for", "State"],
        [[b["fam"], b["count"], ", ".join(b["needs"]), short("; ".join(b["items"]), 200), badge("blocked", "block") if b["blocked"] else badge("ok", "ok")]
         for b in mapping["bom"]])
    body += "<h3>Scaling check values</h3>" + table(["Pedal % / bar", "APP1 [V]", "APP2 [V]", "BRK_PRESS [V]"],
                                                  [[l["x"], l["app1"], l["app2"], l["brk_press"]] for l in mapping["lut"]])
    body += "<h3>VCU pin table (from the report - verify with the VCU datasheet)</h3>" + table(
        ["Pin", "Signal", "Electrical", "SCALEXIO side", "Source / direction"], [list(p) for p in VCU_PIN_TABLE])
    body += "<h3>CAN messages (Bus Manager)</h3>" + table(["Message", "ID", "Node", "Content"], [[c["name"], c["id"], c["node"], c["content"]] for c in CAN_MESSAGES])
    parts.append(section("mapping", "ConfigurationDesk signal mapping plan", body,
                         "Generated from the model and the mapping rules at the top of the script. Edit <code>MAPPING_RULES</code> when a name or pin differs."))

    # ---------------- ConfigurationDesk steps
    body = '<div class="steps">'
    cid = 0
    for title, items in steps[:-1]:
        body += "<h3>%s</h3><ul>" % esc(title)
        for it in items:
            cid += 1
            txt = re.sub(r"\*\*([^*]+)\*\*", r"<b>\1</b>", str(md(it)))
            body += '<li><label><input class="chk" type="checkbox" data-k="%s-cd%d"><span>%s</span></label></li>' % (esc(M["name"]), cid, txt)
        body += "</ul>"
    body += "</div>"
    parts.append(section("cdsteps", "How to do the signal mapping in ConfigurationDesk", body,
                         "Tick the boxes as you go (kept in your browser). Menu names can differ slightly between releases."))

    # ---------------- logging
    body = ""
    for tc in TEST_CASES:
        rows = [r for r in logging["rows"] if r["tc"] == tc["id"]]
        body += "<h3>%s - %s</h3><p class='note'>Scenario <code>%s</code>%s, road <code>%s</code>, maneuver <code>%s</code>, 60 s. %s</p>" % (
            tc["id"], esc(tc["title"]), esc(tc["scenario"]),
            (" (also called " + ", ".join("<code>%s</code>" % esc(a) for a in tc["scenario_alias"]) + ")") if tc["scenario_alias"] else "",
            esc(tc["road"]) + ("".join(" (or <code>%s</code>)" % esc(a) for a in tc.get("road_alias", []))), esc(tc["maneuver"]), esc(tc["purpose"]))
        body += table(["Role", "Signal", "Unit", "Where", "Model flag", ".sdf", "Simulink path"],
                      [[r["role"], r["signal"], r["unit"], badge("model port" if r["where"] == "interface" else "needs test point" if r["where"] == "internal" else "not found",
                                                                 "ok" if r["where"] == "interface" else "warn" if r["where"] == "internal" else "bad"),
                        r["flag"], r["sdf"] or "n/a", short(r["path"], 60)] for r in rows])
    body = "<p class='note'><b>model port</b>: the signal sits at a model interface, normally available as a variable - confirm in the .sdf. <b>needs test point</b>: internal signal; it is only in the .sdf if marked as test point / logged / given a storage class, otherwise route it out through a Model Port Block. Model flag shows log / testpoint if the signal is already flagged in the model.</p>" + body
    body += "<h3>Steps in ControlDesk</h3><div class='steps'><ul>"
    for it in steps[-1][1]:
        cid += 1
        body += '<li><label><input class="chk" type="checkbox" data-k="%s-cd%d"><span>%s</span></label></li>' % (esc(M["name"]), cid, str(md(it)))
    body += "</ul></div>"
    body += "<p class='note'>Recorder suggestion: %d unique signals, 1 ms raster, MF4. Evaluate with <code>post_process_mf4_template.py</code> (needs asammdf, numpy, matplotlib). Acceptance limits are 'to be agreed' in the project report.</p>" % len(logging["unique_signals"])
    parts.append(section("logging", "Data logging and ControlDesk", body))

    # ---------------- cross-checks
    body = "<h3>Report vs model (documented mapping signals)</h3>" + table(
        ["Documented signal", "Result", "Model name", "Where", "Path"],
        [[d["documented"], badge(d["status"], d["kind"]), d["model_name"], d["where"], short(d["path"], 80)] for d in doc])
    if sdf:
        miss = sum(1 for v in sdf["results"].values() if v == "missing")
        body += "<h3>.sdf check</h3><p>%s - %.1f MB, %d tokens. %d of %d requested signals missing.</p>" % (
            code(sdf["path"]), sdf["size_mb"], sdf["tokens"], miss, len(sdf["results"]))
        body += table(["Signal", "In .sdf"], [[k, badge(v, {"exact": "ok", "stem only": "warn", "missing": "bad"}[v])] for k, v in sorted(sdf["results"].items())],
                      tid="t_sdf", filt=True)
        body += "<details><summary>First lines of the .sdf</summary><pre>%s</pre></details>" % esc("\n".join(sdf["head"]))
    else:
        body += "<p class='note'>No .sdf provided - run again with <code>--sdf</code> after the ConfigurationDesk build to verify that every signal is visible in ControlDesk.</p>"
    if cfd:
        body += "<h3>ConfigurationDesk folder</h3>" + kv_table([
            ("Folder", cfd["folder"]), ("Files / text files scanned", "%d / %d" % (cfd["files"], cfd["scanned"])),
            (".rta found", ", ".join(cfd["rta"][:3]) or "none"), (".sdf found", ", ".join(cfd["sdf"][:3]) or "none"),
            ("Model Port Block names in text files", json.dumps(cfd["mpb_hits"])),
            ("'No processing unit' messages", cfd["no_pu_msgs"]), ("'ProcessingUnit' mentions", cfd["pu_mentions"]),
            ("'Periodic Task' mentions", cfd["task_hits"]), ("Bus configuration mentions", cfd["bus_mentions"])])
        body += "<p class='note'>ConfigurationDesk stores much of its data in non-text files, so zero hits do not prove that something is missing.</p>"
    parts.append(section("checks", "Cross-checks", body))

    # ---------------- issues
    body = table(["Severity", "Area", "Finding", "Detail", "Suggested action"],
                 [[badge(i["sev"], KIND_OF_SEV.get(i["sev"], "info")), i["area"], i["title"], short(i["detail"], 220), i["action"]] for i in issues],
                 tid="t_iss", filt=True) if issues else "<p>No findings.</p>"
    parts.append(section("issues", "Findings and risks", body))

    # ---------------- appendix
    body = "<h3>Workspace parameter structures referenced by blocks</h3>" + (table(
        ["Structure", "References", "Distinct fields", "Top fields", "Example block"],
        [[p["root"], p["refs"], p["distinct_fields"], ", ".join(p["top_fields"]), short(p["example"], 70)] for p in R["params"][:40]])
        if R["params"] else "<p class='note'>none found</p>")
    body += "<p class='note'>These are the tunable data structures (ModelDesk parameters). Simple workspace variables: %s</p>" % esc(
        ", ".join("%s (%d)" % kv for kv in R["simple_params"][:20]) or "none")
    inv = R["port_inventory"]
    cnt = collections.Counter((p["kind"], p["depth"]) for p in inv)
    body += "<h3>Inport/Outport blocks by hierarchy depth</h3>" + table(
        ["Depth", "Inports", "Outports"], [[d, cnt.get(("Inport", d), 0), cnt.get(("Outport", d), 0)] for d in sorted({p["depth"] for p in inv})])
    body += "<p class='note'>Complete list (%d port blocks): port_inventory.csv</p>" % len(inv)
    parts.append(section("appx", "Appendix", body))

    title = "%s - signal mapping and logging analysis" % M["name"]
    head = ('<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">'
            "<title>%s</title><style>%s</style></head><body>" % (esc(title), CSS))
    top = '<header class="top"><h1>%s</h1><p>%s - generated %s</p></header><nav>%s</nav>' % (
        esc(title), esc(PROJECT["title"]), esc(gen), "".join('<a href="#%s">%s</a>' % (a, esc(b)) for a, b in nav))
    return head + top + "<main>" + "".join(parts) + "</main><script>" + JS + "</script></body></html>"


# =============================================================================
# 8. PICKERS + MAIN
# =============================================================================
def _tk():
    try:
        import tkinter as tk
        from tkinter import filedialog
        root = tk.Tk()
        root.withdraw()
        try:
            root.attributes("-topmost", True)
        except Exception:
            pass
        return tk, filedialog, root
    except Exception:
        return None, None, None


def pick_file(title, patterns, gui=True, optional=False):
    if gui:
        tk, fd, root = _tk()
        if root is not None:
            try:
                p = fd.askopenfilename(title=title, filetypes=patterns + [("All files", "*.*")])
            finally:
                root.destroy()
            return p or None
    try:
        p = input("%s%s: " % (title, " (Enter to skip)" if optional else "")).strip().strip('"')
    except EOFError:
        p = ""
    return p or None


def pick_dir(title, gui=True, optional=False):
    if gui:
        tk, fd, root = _tk()
        if root is not None:
            try:
                p = fd.askdirectory(title=title)
            finally:
                root.destroy()
            return p or None
    try:
        p = input("%s%s: " % (title, " (Enter to skip)" if optional else "")).strip().strip('"')
    except EOFError:
        p = ""
    return p or None


def default_out() -> str:
    docs = Path.home() / "Documents"
    base = docs if docs.exists() else Path.home()
    return str(base / "dSPACE_SLX_Analysis")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Deep .slx analysis for ConfigurationDesk signal mapping and ControlDesk logging (read-only).")
    ap.add_argument("--slx", help="path to the Simulink model (.slx)")
    ap.add_argument("--sdf", help="optional: .sdf from the ConfigurationDesk build (checks signal visibility)")
    ap.add_argument("--configdesk", help="optional: ConfigurationDesk project folder (read-only scan)")
    ap.add_argument("--out", help="output folder (default: Documents\\dSPACE_SLX_Analysis)")
    ap.add_argument("--depth", type=int, default=3, help="hierarchy depth shown in the HTML (default 3)")
    ap.add_argument("--max-rows", type=int, default=1500, help="max catalog rows in the HTML (CSV is complete)")
    ap.add_argument("--no-gui", action="store_true", help="never open pop-up windows")
    ap.add_argument("--no-open", action="store_true", help="do not open the report in the browser")
    args = ap.parse_args(argv)
    gui = not args.no_gui

    print("\n=== SLX signal mapping analyzer (read-only) ===")
    slx = args.slx or pick_file("Select the Simulink model (.slx)", [("Simulink model", "*.slx")], gui)
    if not slx or not os.path.isfile(slx):
        print("No valid .slx selected - nothing to do.")
        return 2
    sdf = args.sdf
    if sdf is None and gui and not args.slx:
        sdf = pick_file("OPTIONAL: select the .sdf from the ConfigurationDesk build (Cancel to skip)", [("Variable description", "*.sdf")], gui, True)
    cfd_dir = args.configdesk
    if cfd_dir is None and gui and not args.slx:
        cfd_dir = pick_dir("OPTIONAL: select the ConfigurationDesk project folder (Cancel to skip)", gui, True)
    if sdf and not os.path.isfile(sdf):
        print("  .sdf not found, skipped: %s" % sdf)
        sdf = None
    if cfd_dir and not os.path.isdir(cfd_dir):
        print("  ConfigurationDesk folder not found, skipped: %s" % cfd_dir)
        cfd_dir = None

    print("\n[1/5] Reading %s" % slx)
    model = Model(slx)
    try:
        model.load(print)
    except (zipfile.BadZipFile, ValueError) as e:
        print("ERROR: %s" % e)
        return 3
    print("[2/5] Analysing structure")
    an = Analyzer(model, args.depth)
    R = an.run(print)
    print("[3/5] Building mapping and logging plans")
    assign_buckets(R)
    mapping = build_mapping(R)
    logging = build_logging(R)
    want = list(logging["unique_signals"]) + [r["model_signal"] for r in mapping["rows"] if r["kind"] == "model signal" and not r["model_signal"].startswith("(")]
    want = sorted(set(want))[:800]
    sdf_res = None
    if sdf:
        print("[4/5] Checking the .sdf (%s)" % sdf)
        sdf_res = check_sdf(R, sdf, want)
        for r in logging["rows"]:
            r["sdf"] = sdf_res["results"].get(r["signal"], "") if r["signal"] != "(not found)" else ""
        for r in mapping["rows"]:
            if r["kind"] == "model signal" and r["model_signal"] in sdf_res["results"]:
                r["notes"] = (r["notes"] + " .sdf: " + sdf_res["results"][r["model_signal"]]).strip()
    else:
        print("[4/5] No .sdf given - skipping the ControlDesk visibility check")
    cfd_res = scan_configdesk(cfd_dir, want[:300]) if cfd_dir else None
    doc = doc_consistency(R)
    issues = build_issues(R, mapping, sdf_res, cfd_res)
    steps = build_steps(R, mapping, logging)
    R["generated"] = dt.datetime.now().strftime("%d %B %Y, %H:%M")

    print("[5/5] Writing reports")
    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    outdir = os.path.join(args.out or default_out(), "%s_%s" % (model.name, stamp))
    os.makedirs(outdir, exist_ok=True)
    write_outputs(R, mapping, logging, issues, outdir)
    page = build_html(R, mapping, logging, issues, steps, {"sdf": sdf, "configdesk": cfd_dir}, sdf_res, cfd_res, doc,
                      args.depth, args.max_rows)
    hp = os.path.join(outdir, "analysis_report.html")
    with open(hp, "w", encoding="utf-8") as f:
        f.write(page)

    bc = R.get("bucket_counts", {})
    print("\nDone. %d blocks, %d interfaces, %d catalog signals (A %d / B %d / C %d / D %d)." % (
        R["model"]["blocks"], len(R["interfaces"]), len(R["catalog"]), bc.get("A", 0), bc.get("B", 0), bc.get("C", 0), bc.get("D", 0)))
    print("Issues: %d high, %d medium." % (sum(1 for i in issues if i["sev"] == "high"), sum(1 for i in issues if i["sev"] == "medium")))
    print("Output folder: %s" % outdir)
    if not args.no_open:
        try:
            webbrowser.open(Path(hp).as_uri())
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
