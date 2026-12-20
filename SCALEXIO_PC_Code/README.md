# Open-Loop Vehicle Control and Virtual Validation Platform using dSPACE SCALEXIO

Senior Design Project SDP_CIM_11, Department of Electronics and Communication Engineering,
KLE Technological University (B.V.B. College of Engineering & Technology), Hubballi.

Team: Varsha Katokar, Carol Crystal, Ruturaj Korwar, S Ashwin. Guide: Dr. P.C. Nissimagoudar.

---

## Table of contents

1. [Overview](#1-overview)
2. [Two execution paths](#2-two-execution-paths)
3. [System architecture](#3-system-architecture)
4. [Repository structure and project folders](#4-repository-structure-and-project-folders)
5. [Model interface: ports of ASM_VehicleDynamics](#5-model-interface-ports-of-asm_vehicledynamics)
6. [Hardware setup](#6-hardware-setup)
7. [Software and library versions](#7-software-and-library-versions)
8. [Installation](#8-installation)
9. [Dependencies per script](#9-dependencies-per-script)
10. [Header files and generated code](#10-header-files-and-generated-code)
11. [Execution environments](#11-execution-environments)
12. [Experimental setup: the three test cases](#12-experimental-setup-the-three-test-cases)
13. [Usage](#13-usage)
14. [Outputs](#14-outputs)
15. [Safety rules](#15-safety-rules)
16. [Known limitations](#16-known-limitations)
17. [Troubleshooting](#17-troubleshooting)
18. [Related documents](#18-related-documents)

---

## 1. Overview

The project validates the longitudinal and lateral behaviour of a vehicle in open loop.
A dSPACE ASM vehicle-dynamics model runs in real time on a SCALEXIO processing unit.
ModelDesk sets the road and driving scenario for three tests (steering, acceleration and braking),
and ControlDesk measures and records the signals as MF4 files. Python scripts check the setup,
guide the run, plot the recordings and compute indicative checks.

The recorded driver commands are then converted on the PC connected to a real drive-by-wire
vehicle (the VIRYA skateboard) and replayed at low speed over ROS2. This is an **offline data
link**, not a real-time connection: the ConfigurationDesk Bus Manager and Ethernet licences are
expired.

## 2. Two execution paths

Both paths use the same Simulink model (`ASM_VehicleDynamics.slx`, vehicle variant
MidSizeCarBrkHydBasic), the same three test cases with their velocity and steering tables, and
ControlDesk for measurement.

| | Path A: conventional CAN path (report) | Path B: executed path (this repository) |
|---|---|---|
| Status | **Blocked**: Bus Manager licence expired | **Done** on the SCALEXIO; vehicle replay with `skateboard_dbw_tool.py` |
| ConfigurationDesk | model import, build **and** signal mapping to CAN in Bus Manager, Restbus simulation, DS6342 CAN board | **no step in this run**: ControlDesk loads the existing `Application_001.rta` + `.sdf` from its own folder (an earlier ConfigurationDesk build output); no CAN, no Bus Manager, no external device |
| Link to the vehicle | live CAN bus from the SCALEXIO | offline: MF4 -> CSV -> ROS2 topics on the skateboard PC |
| Signals | Driver and VehicleDynamics outputs as CAN signals (report: ESP_Status 0x200, EPS_Status 0x210) | recorded Driver outputs: speed reference, steering-wheel angle, pedals |
| Test type | real-time open-loop test, vehicle on the bus | real-time open-loop simulation + open-loop replay of recorded commands on the vehicle |

**Path A (blocked):** ModelDesk -> Simulink -> ConfigurationDesk (signal mapping) -> Bus Manager
(CAN matrix from a DBC, Restbus simulation) -> DS6342 CAN board (slot 15) -> CAN bus -> vehicle.
Blocked by the Bus Manager licence. Also missing: a CAN database for the skateboard (its
documented interface is ROS2, the Curtis CAN layout is not published, and the APM matrix
`APM_DBW.dbc` has no steering command). The Ethernet/UDP alternative is blocked by the Ethernet
licence. The report's analog VCU links (APP1, APP2, BRK_SW, GEAR_D, GEAR_R, BRK_PRESS) exist only
as raw links in the ConfigurationDesk copy `Project_002_HW2`, which was saved but never built;
Path B does not use them.

**Path B in order (as executed):**
1. ModelDesk `MOD_Vehicle_Final` sets each test's road and scenario: two roads, three scenarios.
2. No build in this run: ControlDesk loads the existing `Application_001.rta` and `.sdf` stored in
   `...\ControlDesk\2026-A\VehicleDynamics_006_SCALEXIO\`. ControlDesk cannot build; this `.rta`
   came from an earlier ConfigurationDesk build of the model (source project not confirmed).
3. ControlDesk `VehicleDynamics_006_SCALEXIO` / `Experiment_001`: Go Online and Recorder 1. In the
   same run, ModelDesk does Download All, Plotting and Maneuver Start.
4. The recordings are `rec1_006.mf4` to `rec1_008.mf4`.
5. On the Ubuntu skateboard PC, the MF4 files are converted to CSV (`mf4_to_skateboard_csv.py`).
6. `skateboard_dbw_tool.py` replays the CSV on the `/dbw/*` ROS2 topics.

**Common misreadings:**

| Statement | Correct? | What is right |
|---|---|---|
| Two paths, same Simulink model, three test cases and velocity tables | Yes | shared by both paths |
| Path A (CAN, Restbus, CAN bus, hardware) is the report's path, blocked by the Bus Manager licence | Yes | a skateboard CAN database is also missing: its interface is ROS2, and the APM CAN file has no steering command |
| Path B bypasses ConfigurationDesk | Partly | no ConfigurationDesk step was done: an existing `Application_001.rta` was loaded from the ControlDesk folder. That file is an earlier ConfigurationDesk build output (ControlDesk cannot build), so repeating Path B from scratch needs a ConfigurationDesk build |
| ModelDesk plotting comes after the recording | No | both happen in the same 60 s run |
| The skateboard part is a MIL test | No | open-loop replay of recorded driver commands, scaled to the vehicle's limits; not MIL, not HIL |

**I/O note:** it is not known which project the loaded `Application_001.rta` was built from, so it
is not known whether it drives DS6101 outputs. `Project_002_HW2` (six raw analog links) was saved
but never built. Keep nothing connected to the DS6101 outputs.

**Terminology:** Path B is not MIL (MIL runs model and controller as models on a PC, without
hardware) and not HIL (no ECU on the SCALEXIO I/O, no feedback from the vehicle). It is a
real-time open-loop simulation followed by an open-loop replay of the recorded commands, scaled
to the vehicle's limits.

## 3. System architecture

```
 SCALEXIO HOST PC (Windows 10)                        SKATEBOARD PC (Ubuntu + ROS2)
 ---------------------------------                    ------------------------------------
 MATLAB/Simulink  ASM_VehicleDynamics.slx             skateboard_dbw_tool.py
        |                                                 |  /dbw/deadman_switch  (String, 20 Hz)
 ControlDesk loads existing Application_001.rta (Path B) |  /dbw/auto/cmd_vel    (Float64 m/s)
        |  .rta + .sdf                                    |  /dbw/auto/cmd_steer  (Float64 deg)
 SCALEXIO Real-Time PC (1 ms task)                        |  /dbw/auto/brake      (Bool)
        |                                                 v
 ModelDesk  road + scenario, Download All, Plotting   VIRYA DBW (SE50, Controllino, Curtis)
 ControlDesk  Go Online, Recorder 1 (same run) -> rec1_00x.mf4
        |                                                 ^
 dspace_test_plots.py -> PNG + summary                    |
 mf4_to_skateboard_csv.py -> TCxx_skateboard.csv  ---- copied by hand (offline) ----+

 Path A (blocked): ConfigurationDesk mapping -> Bus Manager CAN + Restbus -> DS6342 CAN board -> CAN bus -> vehicle
```

## 4. Repository structure and project folders

```
SCALEXIO_PC_Code/                 runs on the Windows host PC
  START_HERE.txt                  commands in order
  requirements.txt                pip packages
  demo_preflight.py               read-only check of Python, libraries, COM servers, .sdf/.rta
  dspace_run_checklist.py         guided ControlDesk/ModelDesk click sequence, CSV run log
  dspace_test_plots.py            plots and indicative checks for TC01-TC03 (MF4 or CSV)
  mf4_to_skateboard_csv.py        MF4 -> low-speed replay CSV for the skateboard
  dspace_cfd_discover.py          read-only discovery of a ConfigurationDesk project (COM)
  dspace_cfd_mapper.py            signal-mapping automation, dry run by default
  dspace_progress_report.py       HTML progress report from the project folders
  slx_signal_mapping_analyzer.py  analysis of the .slx for signal mapping and logging
  HANDOVER.md                     full project context and history

Skateboard_PC_Code/               runs on the Ubuntu PC connected to the skateboard
  START_HERE.txt
  requirements.txt
  skateboard_dbw_tool.py          inspect (read-only) and drive (dry run unless --arm)
  mf4_to_skateboard_csv.py        same converter as above
  dspace_test_plots.py            needed by the converter (signal-name matching)
  extras_blocked_by_licence/
    se50_udp_ros2_gateway.py      SCALEXIO UDP -> ROS2 gateway (needs the Ethernet licence)
    udp_test_sender.py            stands in for the SCALEXIO when testing the gateway
```

### dSPACE project folders on the host PC

```
C:\Users\HP\Documents\dSPACE\
|- ModelDesk\2026-A\VehicleDynamics_006\
|  |- Simulation\Models\ASM_VehicleDynamics.slx
|  |- Parameterization\MOD_Vehicle_Final\        project; Experiment_001; Pool\Environment\Road\*.rd
|  `- Instrumentation\CD_Vehicle\                 ControlDesk instrumentation generated by ModelDesk
|- ConfigurationDesk\2026-A (26.2)\
|  |- Project_002\                                original project (never changed)
|  |- Project_002_HW2\                            hardware topology + 6 parked analog links (saved, not built)
|  `- Project_002_Mapped, Project_002_HW          earlier copies
`- ControlDesk\2026-A\VehicleDynamics_006_SCALEXIO\   holds the Application_001.rta + .sdf loaded at Go Online
   `- Experiment_001\Measurement Data\rec1_00x.mf4   Recorder 1 output
D:\Dspace Release 2026A\                          dSPACE installation
C:\DemoProject\scripts | build | recordings | results    working folders for this repository
~/dbw_demo  (Ubuntu skateboard PC)                MF4 copies, CSV profiles, feedback logs
```

## 5. Model interface: ports of ASM_VehicleDynamics

The model has 8,984 blocks, 1,337 subsystems, 244 library links, no model references and no
S-functions. Solver: fixed step `SIM.StepSize.v`, stop time 60 s. Its `PostLoadFcn` runs
`dsrtsu_mdlpostloadfcn` and `asm_mdl_postloadfcn`, so open the model in MATLAB first.
ConfigurationDesk creates four Model Port Blocks; all their ports are outputs (Float64).
Real-time task: `Periodic Task 1`, priority 40, period 0.001 s, offset 0, accepted overruns 0.

| Model Port Block | Ports | Used in |
|---|---|---|
| `Driver` (9) | `Pos_AccPedal[%]`, `Pos_BrakePedal[%]`, `Pos_ClutchPedal[%]`, `Gear[]`, `SelectorLever[-3T,-2P,-1R,0N,1D]`, `Angle_SteeringWheel[deg]`, `v_x_Ref[km/h]`, `a_x_Ref[m/s2]`, `a_y_Ref[m/s2]` | Path B recording and replay (4 ports); Path A CAN |
| `VehicleDynamics` (167) | groups Vehicle_Movement (`v_x_Vehicle_CoG`, `a_x_Vehicle_CoG`, `a_y_Vehicle_CoG`, `YawRate_Vehicle_CoG`), WheelSpeed (`omega_FL_Wheel` to `omega_RR_Wheel`, rad/s), Pressure (`p_FL_Brake` to `p_RR_Brake`, bar), Torque, Tire, Steering, Suspension | plots; Path A CAN |
| `StartSystem` (6) | start-up signals | not used |
| `TorqueManager` (5) | torque-manager signals | not used |

The ASM inports `ExternalECU_*` and `ExternalPlant_*` are **never connected**: connecting them
would close the loop. The model has no other inputs.

Recorded in Path B (`rec1_006` to `rec1_008`), under
`Model Root/Driver/SignalInterface/ExternalOutports/Select_Outport_Signals/`:
`v_x_Ref[km|h]`, `Angle_SteeringWheel[deg]`, `Pos_AccPedal[%]`, `Pos_BrakePedal[%]`, plus the
Periodic Task 1 overrun count and task call counter.

## 6. Hardware setup

| Item | Details |
|---|---|
| Real-time target | dSPACE SCALEXIO Real-Time PC (HCP P03), "SCALEXIO Processing Unit (1)", host link 192.168.140.10 |
| I/O chassis | 19-slot LabBox: DS6342 CAN board (slot 15), DS6101 multi-I/O (slots 16-18). Not needed for the three tests |
| Host PC | Windows 10, user `HP`, dSPACE installed on drive D:, connected to the SCALEXIO by Ethernet |
| Vehicle | VIRYA skateboard: Lenovo ThinkEdge SE50 running ROS2, Controllino, Curtis motor controller |
| Vehicle PC | Ubuntu, Python 3.12, wired LAN to the vehicle network, Wi-Fi off during armed runs |
| Safety | Physical E-stop with an operator, stands to lift the wheels for first tests |

The three tests use ASM's own driver model, so no physical I/O channel or external ECU is wired.

## 7. Software and library versions

### SCALEXIO host PC

| Software | Version |
|---|---|
| Windows | 10 Enterprise, build 19045, 64-bit |
| dSPACE Release | 2026-A |
| ConfigurationDesk | 2026-A (26.2) |
| ModelDesk, ControlDesk | 2026-A |
| ASM | `ASM_VehicleDynamics.slx`, variant MidSizeCarBrkHydBasic; init `go('simmode','PC','VehicleDynamics','MidSizeCarBrkHydBasic')` |
| MATLAB / Simulink | R2026a (26.1.0.3312084, Update 4) |
| Python | 3.12, 64-bit (`C:\Program Files\Python312\python.exe`) |
| pywin32 | 311 |
| numpy, matplotlib, asammdf | latest from pip (tested with numpy 2.5, matplotlib 3.11, asammdf 8.8) |

Licences: ConfigurationDesk Bus Manager and Ethernet licences are **expired**; neither is needed for the three tests.

### Skateboard PC

| Software | Version |
|---|---|
| OS | Ubuntu (64-bit) |
| Python | 3.12 |
| ROS2 | the distribution installed on the SE50 (`/opt/ros/<distro>`), `ROS_DOMAIN_ID=5` |
| rclpy, std_msgs, rosidl_runtime_py | from the ROS2 installation |
| numpy | 2.5.5 (in a virtual environment) |
| matplotlib | 3.11.2 |
| asammdf | 8.8.35 |

## 8. Installation

### 8.1 SCALEXIO host PC (Windows)

1. Install dSPACE Release 2026-A (ConfigurationDesk, ModelDesk, ControlDesk) and MATLAB R2026a, with valid licences.
2. Install Python 3.12 64-bit. It must have the same bitness as dSPACE for COM automation.
3. Unzip `SCALEXIO_PC_Code` to `C:\DemoProject\scripts` and create `C:\DemoProject\build`, `recordings` and `results`.
4. Install the Python packages:
   ```bat
   cd C:\DemoProject\scripts
   "C:\Program Files\Python312\python.exe" -m pip install -r requirements.txt
   ```
5. Check the setup:
   ```bat
   "C:\Program Files\Python312\python.exe" demo_preflight.py
   ```

### 8.2 Skateboard PC (Ubuntu)

1. Use a new folder so other projects are not touched:
   ```bash
   mkdir -p ~/dbw_demo && cd ~/dbw_demo
   unzip ~/Downloads/Skateboard_PC_Code.zip && mv Skateboard_PC_Code/* . && rmdir Skateboard_PC_Code
   ```
2. Create a virtual environment for the converter (keeps numpy 2.x away from TensorFlow 2.16 on the same PC):
   ```bash
   python3 -m venv .venv
   source .venv/bin/activate
   pip install -r requirements.txt
   deactivate
   ```
3. ROS2 is used from its own installation, not from pip:
   ```bash
   source /opt/ros/<distro>/setup.bash
   export ROS_DOMAIN_ID=5
   ```

## 9. Dependencies per script

| Script | Python standard library | Third-party | Other requirements |
|---|---|---|---|
| demo_preflight.py | argparse, importlib, platform, struct, winreg | (checks for the others) | none |
| dspace_run_checklist.py | argparse, csv, datetime | none | none |
| dspace_test_plots.py | argparse, csv, json, re | numpy, matplotlib, asammdf | MF4 or CSV recordings |
| mf4_to_skateboard_csv.py | argparse, csv, json | numpy, asammdf | dspace_test_plots.py in the same folder |
| dspace_cfd_discover.py | argparse, datetime | pywin32 (win32com) | ConfigurationDesk 2026-A installed; GUI closed |
| dspace_cfd_mapper.py | argparse, csv, json | pywin32 (win32com) | dspace_cfd_discover.py in the same folder |
| dspace_progress_report.py | tkinter, zipfile, xml, html | none | ModelDesk and ConfigurationDesk project folders |
| slx_signal_mapping_analyzer.py | tkinter, zipfile, xml, csv | numpy, matplotlib, asammdf (optional) | the .slx file, optionally the .sdf |
| skateboard_dbw_tool.py | socket, subprocess, termios, select | rclpy, std_msgs, rosidl_runtime_py (only for inspect and --arm) | ROS2 sourced, ROS_DOMAIN_ID=5 |
| se50_udp_ros2_gateway.py | socket, struct, threading | rclpy, std_msgs (only with --arm) | ROS2; SCALEXIO UDP needs the Ethernet licence |
| udp_test_sender.py | socket, struct | none | none |

## 10. Header files and generated code

No C or C++ code is written by hand in this project, so there are no project header files to install.

- The real-time application is generated by the dSPACE build in ConfigurationDesk from `ASM_VehicleDynamics.slx`
  (Simulink code generation plus dSPACE's real-time libraries). The build creates its own C sources and headers
  in the build folder, and their only outputs used here are the `.rta` (real-time application) and the `.sdf`
  (variable description). In Path B no build was run: the `Application_001.rta` and `.sdf` already
  stored in the ControlDesk experiment folder were loaded; they are the output of an earlier build.
- The Python scripts use only Python packages; on Windows the COM type information comes from the installed
  ConfigurationDesk, not from header files.
- On the skateboard PC, the ROS2 message definitions (`std_msgs/String`, `Float64`, `Bool`) come from the ROS2
  installation.

## 11. Execution environments

| Environment | Machine | Runs | Notes |
|---|---|---|---|
| Real-time | SCALEXIO Processing Unit (1) | ASM model, `Periodic Task 1`, 1 ms | loaded by ControlDesk (`.rta`) |
| dSPACE host | Windows host PC | ConfigurationDesk, ModelDesk, ControlDesk | ControlDesk project `VehicleDynamics_006_SCALEXIO / Experiment_001` |
| Python, Windows | Windows host PC | all scripts in `SCALEXIO_PC_Code` | Command Prompt, Python 3.12 64-bit |
| Python, Ubuntu venv | Skateboard PC | converter and plotting | `source .venv/bin/activate` |
| ROS2, Ubuntu | Skateboard PC | `skateboard_dbw_tool.py` | separate terminal, venv not active, `ROS_DOMAIN_ID=5` |
| Offline fallback | Windows host PC, MATLAB | `sim('ASM_VehicleDynamics')` | only if the SCALEXIO is unavailable; label results as offline |

## 12. Experimental setup: the three test cases

All tests use maneuver M1, run for 60 s, and are run in the order TC03, TC02, TC01. The same
test cases, velocity tables (TC02, TC03) and steering table (TC01, `TC01_Steering_Angle_Table.xlsx`)
serve both paths; TC01 also carries the traffic speed tables taken from video.

| Test | ModelDesk scenario | Road | Profile |
|---|---|---|---|
| TC01 Steering | `Video_traffic_Scenario` | `HandlingTrack_11.rd` | steering +5 deg 10-15 s, -5 deg 30-35 s |
| TC02 Acceleration | `Scenario_for_Accleration` (report spelling `Scenario_for_Acceleration`) | `Road_for_Accln_&_Brake.rd` | stepped speed reference up to 60 km/h, last step at 51 s |
| TC03 Braking | `Scenario_for_brake` | `Road_for_Accln_&_Brake.rd` | 0 to 60 km/h in 10 s, hold to 20 s, 8 km/h at 33 s, 0 at 41 s |

Recorder 1 (ControlDesk): 1 ms, MF4, up to 70 s, saved to
`C:\Users\HP\Documents\dSPACE\ControlDesk\2026-A\VehicleDynamics_006_SCALEXIO\Experiment_001\Measurement Data\`.
Variables to record: `v_x_Ref`, `Angle_SteeringWheel`, `Pos_AccPedal`, `Pos_BrakePedal` (recorded now) and
`v_x_Vehicle_CoG`, `YawRate_Vehicle_CoG`, `a_x_Vehicle_CoG`, `a_y_Vehicle_CoG`, `p_FL_Brake` (to add for full plots).

## 13. Usage

### 13.1 SCALEXIO host PC (Path B)

```bat
cd C:\DemoProject\scripts
rem 1. preflight on the .rta/.sdf that ControlDesk loads (Path B: the existing Application_001 files)
python demo_preflight.py --sdf <path>\Application_001.sdf --rta <path>\Application_001.rta --cd-project "<ControlDesk project folder>"
rem 2. guided run (ControlDesk Go Online + Start Measuring, then per test: Pool, Download All, Start Immediate, Maneuver Start ...)
python dspace_run_checklist.py --log ..\results\run_log.csv
rem 3. identify each recording
python dspace_test_plots.py --list ..\recordings\rec1_007.mf4
rem 4. plot and check
python dspace_test_plots.py --tc1 ..\recordings\TC01_steering.mf4 --tc2 ..\recordings\TC02_acceleration.mf4 --tc3 ..\recordings\TC03_braking.mf4 --out ..\results
```
Here `python` means `"C:\Program Files\Python312\python.exe"`.

ConfigurationDesk automation (close the GUI first; apply only in a project copy):
```bat
python dspace_cfd_discover.py --launch --open-project Project_002_HW2 --out discovery.txt
python dspace_cfd_mapper.py --launch --open-project Project_002_HW2
```

### 13.2 Skateboard PC (Path B replay)

```bash
cd ~/dbw_demo
# convert (venv terminal)
source .venv/bin/activate
python3 mf4_to_skateboard_csv.py rec1_007.mf4 --out TC01_skateboard.csv
deactivate
# drive (ROS2 terminal)
source /opt/ros/<distro>/setup.bash && export ROS_DOMAIN_ID=5
python3 skateboard_dbw_tool.py inspect --log feedback.csv
python3 skateboard_dbw_tool.py drive --profile steer --fast            # dry run
python3 skateboard_dbw_tool.py drive --csv TC01_skateboard.csv --fast  # dry run
python3 skateboard_dbw_tool.py drive --profile steer --arm --feedback-log steer_run.csv   # wheels lifted, operator
```

## 14. Outputs

| Output | Produced by | Location |
|---|---|---|
| `Application_001.rta`, `.sdf` | earlier ConfigurationDesk build (not rebuilt in Path B) | ControlDesk folder `VehicleDynamics_006_SCALEXIO` |
| `rec1_00x.mf4` | ControlDesk Recorder 1 | `...\Experiment_001\Measurement Data\` |
| ModelDesk captures, screenshots | ModelDesk Plotting > Save Capture | ModelDesk project |
| `TC0x_*.png`, `summary.csv`, `summary.md` | dspace_test_plots.py | `C:\DemoProject\results` |
| `run_log.csv` | dspace_run_checklist.py | `C:\DemoProject\results` |
| `TCxx_skateboard.csv` | mf4_to_skateboard_csv.py | working folder |
| `feedback.csv`, `*_run.csv` | skateboard_dbw_tool.py | `~/dbw_demo` |

## 15. Safety rules

- The 60 km/h scenarios never go to the vehicle. Hard limits are 1.39 m/s and +-30 deg; tool defaults are 0.5 m/s and 15 deg.
- Armed runs need a trained operator on the E-stop, the wheels off the ground for first tests, wired LAN and Wi-Fi off.
- Never bypass the deadman or the tool's arm checks (domain 5, Auto mode, no Fault, no other publisher).
- Scripts never build, load or assign the processing unit; those steps are done by hand.
- Automation edits only a copy of the ConfigurationDesk project; `Project_002` is never changed.

## 16. Known limitations

- Path A (CAN, Restbus) cannot be run: the Bus Manager licence is expired and no CAN database exists for the skateboard.
- No real-time link between the SCALEXIO and the vehicle: Ethernet and Bus Manager licences are expired.
- The skateboard tool and gateway were tested only against a simulated ROS2, not on the real vehicle.
- The plot script and converter were tested on synthetic recordings and on the layout of the real recordings.
- Verdicts in `summary.csv` are indicative checks against the documented profiles, not acceptance limits.
- The steering sign convention between ASM and the vehicle (left positive) is not verified (`--steer-sign -1`).

## 17. Troubleshooting

| Problem | Fix |
|---|---|
| ControlDesk rejects the `.sdf` | copy it outside the ControlDesk project folder; it must come from the same build as the `.rta` |
| Measurement Data Pool is empty | it lists only loaded files; look in `...\Experiment_001\Measurement Data\` |
| `--list` shows NOT FOUND | the variable was not recorded; add it to Recorder 1, or pass the exact name with `--map` |
| `File ... does not exist` | use the real file name (`rec1_00x.mf4`) |
| COM error in a ConfigurationDesk script | close the GUI; use 64-bit Python 3.12 with pywin32 |
| Tool refuses to arm | read the reason: domain not 5, Wi-Fi up, not in Auto mode, Fault, or another publisher on `/dbw/auto/*` |
| numpy conflict with TensorFlow on Ubuntu | install the packages only inside `.venv` |

## 18. Related documents

- Procedural Document: step-by-step execution and the algorithmic decisions.
- Execution Document: quick reference for reproducing the runs.
- `HANDOVER.md`: full project history and status.
- SDP_CIM_11 Final Report.
