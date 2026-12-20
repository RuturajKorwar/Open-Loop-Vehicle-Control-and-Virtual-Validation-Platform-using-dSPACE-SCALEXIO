# HANDOVER: Open-Loop Vehicle Control and Virtual Validation (dSPACE SCALEXIO)

Written: 2026-12-19. Source: a Claude session with the user (Ruturaj), plus files the user uploaded.
Anything marked **(verify)** was not confirmed against a primary source (low-resolution report figures, a dialog whose text was not captured, or a guess).

---

## 0. Read this first

- You are taking over **planning and tooling** work. You cannot operate ModelDesk, ConfigurationDesk or ControlDesk. They run on the user's Windows PC. The user does the GUI steps and pastes or uploads results.
- **Do not invent** CAN IDs, DBC factors, pin numbers, a VIRYA device topology, or dSPACE automation API names. If you need one, ask for the source file or a screenshot.
- The SCALEXIO hardware was shared with another team. The user reported on 2026-12-12 that hardware is now available. **Confirm no one else's application is running before anything is assigned, built or loaded.**
- Keep the system **open loop**.

## 1. Project

| Item | Value |
|---|---|
| Title | Open-Loop Vehicle Control and Virtual Validation Platform using dSPACE SCALEXIO |
| Team | Varsha Katokar, Carol Crystal, Ruturaj Korwar, S Ashwin. Guide: Dr. P.C. Nissimagoudar |
| Institution | KLE Technological University |
| Tools | dSPACE 2026-A (ConfigurationDesk 26.2, ModelDesk, ControlDesk), MATLAB/Simulink R2026a, Windows 10, user `HP` |
| Model | `ASM_VehicleDynamics.slx` (8,984 blocks, 1,337 subsystems, 244 library links, 0 model references) |
| Later target | VIRYA DBW platform (see 6.4) |

## 2. Test cases (ModelDesk project `MOD_Vehicle_Final`, all 60 s, maneuver M1)

| TC | Scenario | Road | Profile |
|---|---|---|---|
| TC01 Steering | `Video_traffic_Scenario` (the results chapter of the report calls it `Scenario_for_Steering`) | `HandlingTrack_11.rd` | +/-5 deg pulses near 10-16 s and 30-36 s; 15 fellow vehicles |
| TC02 Acceleration | `Scenario_for_Acceleration` | `Road_for_Accln_&_Brake.rd` | Stepped speed to 60 km/h, last step near 51 s |
| TC03 Braking | `Scenario_for_brake` | `Road_for_Accln_&_Brake.rd` | 0 to 60 km/h in 10 s, hold to 20 s, 0 at about 41 s |

## 3. File tree

### 3.1 User's Windows PC (as seen by the scripts; **verify** the root paths)

```
C:\Users\HP\Documents\dSPACE\
|- ModelDesk\2026-A\VehicleDynamics_006\
|  |- Simulation\Models\ASM_VehicleDynamics.slx
|  |- Parameterization\MOD_Vehicle_Final\
|  |  |- Experiment_001\
|  |  `- Pool\Environment\Road\*.rd      (HandlingTrack_11.rd, Road_for_Accln_&_Brake.rd, ...)
|  `- Instrumentation\CD_Vehicle\
|     |- Experiment_001\Variable Descriptions\ASM_VehicleDynamics.sdf   <- from ModelDesk, NOT from a ConfigurationDesk build
|     `- Events\
`- ConfigurationDesk\2026-A (26.2)\Project_002\
   |- artifacts.cfdproject.yaml
   `- Application_001\
      |- application.cfdwif.yaml
      `- Application.bak               (no .rta / .sdf exist yet)
Output folders written by the scripts:
C:\Users\HP\Documents\dSPACE_Progress_Reports\progress_report_<stamp>.html/.json
C:\Users\HP\Documents\dSPACE_SLX_Analysis\<model>_<stamp>\
   analysis_report.html  signal_catalog.csv  mapping_plan.csv  logging_plan.csv
   function_bom.csv  port_inventory.csv  hierarchy.csv/.dot  issues.csv
   analysis.json  post_process_mf4_template.py
```

### 3.2 Claude sandbox (not on the user's PC; delivered to the user as attachments)

```
/home/claude/
|- dspace_progress_report.py          653 lines, tkinter pop-ups, file-based progress report
|- slx_signal_mapping_analyzer.py     ~2,350 lines, v2.2, read-only .slx analyzer, stdlib only
`- HANDOVER.md                        this file
scratchpad (temporary, may be cleared): analyzer_v1.py, analyzer_v2.py backups, fx/ synthetic test models, out*/ test outputs
```

### 3.3 User uploads used as source of truth

| File | Content |
|---|---|
| `Open_Loop_Vehicle_Control_dSPACE_Scope.docx` | Scope (plain text, not a real .docx) |
| `dSPACE_Open_Loop_Vehicle_Exhaustive_Project_Documentation_Rev1_1.pdf` | 49 pages, status baseline dated 28 Nov 2026 |
| `SDP_CIM_11_Report.pdf` | 57-page project report (see section 8 for its issues) |
| `progress_report_20261217_1610.html` | Output of the progress script on the real folders |
| `mapping_plan.csv`, `issues.csv`, `signal_catalog.csv`, `analysis_report.html` | Analyzer output on the real model (latest run is v2.2) |

## 4. Configuration

### 4.1 ConfigurationDesk
- Project `Project_002`, application `Application_001`, `ProcessingUnitApplication_1`.
- Model Port Blocks: `StartSystem`, `TorqueManager`, `Driver`, `VehicleDynamics`.
- Periodic Task 1: priority 40, period 0.001 s (1 kHz), offset 0, accepted overruns 0.
- Solver: fixed step from the workspace variable `SIM.StepSize.v`; start `SIM.tstart.v`; stop 60.
- The model `PostLoadFcn` runs `dsrtsu_mdlpostloadfcn` and `asm_mdl_postloadfcn`, so open it in MATLAB first so the workspace is set up.

### 4.2 Hardware (from the project report, **verify**)
- DS6342 CAN board in slot 15 (CAN1, channel 1). DS6101 multi-I/O board in slot 16.

### 4.3 Analyzer switches (top of `slx_signal_mapping_analyzer.py`)
`BUS_MANAGER_LICENCE_OK = False`, `PROCESSING_UNIT_ASSIGNED = False`, `TASK_RATE_S = 0.001`. Edit these as the blockers clear.
CLI: `--slx --sdf --configdesk --out --depth --max-rows --no-gui --no-open`.

## 5. Signal mapping status (analyzer v2.2, real model, 2026-12-19)

| ID | Signal (model port) | Interface | Target (report; **verify** pins and factors) | Status |
|---|---|---|---|---|
| A1 | `Pos_AccPedal[%]` | Driver/Out | APP1 X1-11 (0.5-4.5 V) + APP2 X1-12 (half scale); Analog Out x2 | Ready offline |
| A2 | `Pos_BrakePedal[%]` | Driver/Out | BRK_SW X1-15, digital, on above 5 % with hysteresis (band not specified) | Ready offline |
| A3 | `SelectorLever[-3T,-2P,-1R,0N,1D]` | Driver/Out | GEAR_D X2-20 (lever==1), GEAR_R X2-21 (lever==-1) | Ready offline |
| A4 | `Angle_SteeringWheel[deg]` | Driver/Out | CAN EPS_Status 0x210, factor 0.1 | Blocked: Bus Manager licence |
| B1-B4 | `v_x_Vehicle_CoG[km/h]`, `a_x_...`, `a_y_...`, `YawRate_Vehicle_CoG[deg/s]` | VehicleDynamics/Out | CAN ESP_Status 0x200 | Blocked: Bus Manager licence |
| B5 | `p_FL_Brake[bar]` (scalar, group Pressure of the VehicleDynamics Model Port Block; verified in ConfigurationDesk 2026-12-19) | VehicleDynamics MPB | BRK_PRESS X2-16, V = 0.5 + 0.04 x p (0..100 bar) | Ready offline |
| C1 | `ExternalECU_*` / `ExternalPlant_*` inports | VehicleDynamics | **Do not connect** (would close the loop) | n/a |
| D1-D3 | clutch pedal, gear array, reference signals, StartSystem/TorqueManager ports, tire/suspension/aero internals | various | Log only in ControlDesk | n/a |
| V1 | Brake actuator command (VCU BRK_ACT_PWM X2-07) | needs new monitor Inport | PWM In, duty 0..100 % | Model change needed |
| V2 | Steering actuator command (STEER_ACT_PWM X2-08) | needs new monitor Inport | PWM In | Model change needed |
| V3 | Steering direction (STEER_DIR X2-09) | needs new monitor Inport | Digital In | Model change needed |

Other facts from the analyzer: no S-functions, no To Workspace; 65 Scope and 6 Display blocks (harmless); 46 vector signals at interfaces; 18 global Goto tags; no signal flagged for logging or test point.

CORRECTION: the analyzer judged `p_FL_Brake` to be internal (found at `.../DISP_Plant/Brake/Bus Selector2`), but ConfigurationDesk's own VehicleDynamics Model Port Block exposes it as a scalar in group `Pressure`. ConfigurationDesk's Model Port Blocks are built from the ASM signal-interface subsystems, which the analyzer does not treat as interfaces. **Ground truth for port names is the ConfigurationDesk port inventory (section 11), not the analyzer catalog.**

## 6. Status

### 6.1 Done
- Function library reviewed (ECU Interfacing, Communication, E-Drive I/O, System/FuSa/Memory). Nothing from System/FuSa/Memory is needed now; Shutdown Request, System Shutdown and Power Switch are optional later.
- ASM model imported into ConfigurationDesk (Model Port Blocks, Periodic Task 1 present).
- ModelDesk scenarios TC01-TC03 consistency-checked per the Rev 1.1 document.
- Analyzer built and run on the real model; signal rules corrected after two real runs.

### 6.2 In progress / not started
- Signal Chain: **empty**. No function blocks placed, no connections made.
- Processing unit not assigned. Build not done, so no matching `.rta` + `.sdf` pair.
- ControlDesk: platform not set up with a build; layouts (`vehicle.lay`, `dashboard.lay`) and MF4 recording not done on hardware.
- Monitor Inports V1-V3 not added to the model.

### 6.3 Blockers
1. **No processing unit assigned.** Build fails (see 7).
2. **Bus Manager licence expired** (probably does not cover release 2026-A, **verify** exact dialog text). Blocks all CAN rows (A4, B1-B4).
3. **No device topology** for External Devices.
4. **Target undecided:** the report maps analog/digital VCU pins, while VIRYA uses ROS2 and CAN. These need different blocks.
5. No VCU pin list datasheet, no DBC/ARXML, no Curtis CAN message layout.

### 6.4 VIRYA DBW (from the Rev 1.1 document, **verify**)
SE50 running ROS2: `/dbw/auto/cmd_vel` (max 1.39 m/s), `/dbw/auto/cmd_steer` (+/-30 deg), `/dbw/auto/brake`, `/dbw/deadman_switch` = "Auto", feedback topics. Controllino over Modbus/Ethernet. Curtis over CAN `can0` at 500 kbit/s (no message layout given). ROS2 is not in the ConfigurationDesk Function library. A UDP-to-ROS2 gateway is **only a proposal** (SCALEXIO UDP blocks, a PC translates). Unit conversions: km/h to m/s divide by 3.6, then clamp to 1.39 m/s.

## 7. Error log (what was seen)

| # | Where | Message / symptom | Cause / fix |
|---|---|---|---|
| E1 | ControlDesk, add Variable Description wizard | "The following path is within the project: ...\ModelDesk\2026-A\VehicleDynamics_006\Instrumentation\CD_Vehicle\Experiment_001\Variable Descriptions\ASM_VehicleDynamics.sdf ... Variable descriptions must not be imported from within the project." | ControlDesk copies the file itself. Copy the `.sdf` outside the project (for example `C:\Temp\sdf\`) and import from there. The `.sdf` came from ModelDesk, so it may not match the hardware build. |
| E2 | ConfigurationDesk build | "No processing unit assigned" for `ProcessingUnitApplication_1` | Assign the free SCALEXIO processing unit. Do not assign one in use. |
| E3 | ConfigurationDesk, Bus Manager | Licence error. The dialog seemed to say the release date is out of range. **Exact text not captured.** | Licence probably predates 2026-A. Needs renewal or update by the licence admin. |
| E4 | ConfigurationDesk, External Devices pane | "No device topology is defined" | Needs a topology or interface file for the real device. |
| E5 | Progress script (`dspace_progress_report.py`) on real folders | False negatives: "Artifact VehicleDynamics_006 NOT FOUND" (it is the selected root); Periodic Task not found; solver PARTIAL because the step is symbolic; brake-path blocks 2/8; `Scenario_for_Acceleration` not found; Model Port Block names 1/4 in the ConfigurationDesk folder (only 8 files, 3 text) | **Not fixed.** Also update its `EXPECTED_TOP_SUBSYSTEMS` to the real 10 subsystems and fill `maneuvers` with "M1". Confirm the TC02 scenario name exists in ModelDesk. |
| E6 | Analyzer v1 on real model | `p_FL_Brake` "internal only"; B1 picked vector `v_Vehicle`; C1 not found | Fixed in v2 / v2.1 / v2.2 (bus trace limits raised, noise names excluded, interface signal preferred, `[FL,FR,RL,RR]` read as width 4). |
| E7 | Analyzer v2.2 with `--sdf` | "58 requested signal(s) are missing in the .sdf" (includes `Angle_SteeringWheel[deg]`) | Expected if the `.sdf` is the ModelDesk one. Re-run against the `.sdf` from the ConfigurationDesk build. |

## 8. Known issues in the SDP report (`SDP_CIM_11_Report.pdf`)
- Fig 2.5 marks all 8 workflow steps "Done", contradicting the blockers. It does not say whether the ControlDesk results came from SCALEXIO or an offline run.
- Citations [1]-[6] do not match the reference list; no citations to [7]-[9]. Stray ```latex markers on pp. 24-26.
- TC01 scenario name differs: `Video_traffic_Scenario` (ModelDesk, Fig 3.1) vs `Scenario_for_Steering` (sections 4.2, 4.5). Model name `HIL_ASM_C.slx` (p. 33) vs imported `ASM_VehicleDynamics`.
- Steering pulses: table 10-15 s / 30-35 s vs figure 10-16 s / 30-36 s. Table 3.5 skips 20-33 s. Section 1.7 mentions "societal applications" that Chapter 1 lacks. Figs 3.1 and 3.2 are phone photos. Fig 4.8 limits are "to be agreed".
- Rev 1.1 document: 441 vs 351 images; footer says Rev 1.0. An unexplained offline reference-vs-actual speed mismatch is open.

## 9. Next steps (in order)

1. **Decide the target** with the guide: analog VCU pins, or VIRYA over ROS2/CAN.
2. **Get inputs:** the VCU pin list or datasheet, the DBC/ARXML (or the ROS2 topic list and any CAN table), and the Bus Manager licence status.
3. **Generate the build sheet** (one row per function block: model port, channel, conversion) from `mapping_plan.csv`. A script that creates blocks inside ConfigurationDesk is **unverified**: first check ConfigurationDesk Help for an automation / Python API. Do not guess method names.
4. **Offline in ConfigurationDesk:** add Model Port Blocks, place function blocks, connect ports. Start with A1 (Analog Out) as a test.
5. **Model change:** add terminated monitor Inports for V1-V3 (not `External*`), rebuild, re-import. Add a Selector for element 1 on `p_Brake`.
6. **Hardware:** confirm the unit is free, then assign the processing unit, build, and take the matching `.rta` + `.sdf`.
7. **ControlDesk:** add the platform, copy the new `.sdf` outside the project and import it, load the `.rta`, set layouts and MF4 recording. After any rebuild, re-import both files.
8. Re-run the analyzer with `--sdf <build .sdf>` and `--configdesk <Project_002>`; fix the progress script (E5).

## 10. Guardrails
- Do not use Import Hardware, Assign, Build or Start on shared hardware until it is confirmed free. Never unload or overwrite another team's application or processing unit.
- Do not bypass the Bus Manager licence.
- Never send the 60 km/h ModelDesk scenarios to the physical VIRYA vehicle (manual max 1.39 m/s). A physical test needs a separate low-speed profile, an emergency stop, and operator supervision.
- Do not connect VCU outputs to `ExternalECU_*` / `ExternalPlant_*` inports.
- The scripts only read files. "NOT FOUND" means the name is not in the files, not that the work is undone.


## 11. ConfigurationDesk automation (verified 2026-12-19)

- Interface: COM `ConfigurationDesk.Application` (v26.2), object model in `D:\Dspace Release 2026A\dSPACE ConfigurationDesk 2026-A (26.2)\ConfigurationDesk\bin\ConfigurationDeskAutomationInterfaceDefinitions.26.2.dll` and `...MainInterface.26.2.dll`. No registered type library. Official demos: `...\Demos\ConfigurationDesk\CfgDeskToolAutomationDemos\Toolautomation.zip` (not yet sent to Claude).
- Use `C:\Program Files\Python312\python.exe` (64-bit, pywin32 311, pythonnet). Thonny's own Python 3.14 has no pywin32.
- `GetActiveObject` on a running ConfigurationDesk fails with 0x800401E3 "Operation unavailable". `win32com.client.Dispatch("ConfigurationDesk.Application")` works (starts its own instance). Open a project by name: `app.Projects.Item("Project_002").Open(False)`. `OpenProject(folder)` fails ("not a valid project file").
- Scripts (all in the user's Downloads, keep together): `dspace_cfd_discover.py` (v5, read-only), `dspace_cfd_create_probe.py` (dry run by default; `--apply` works on a copy `Project_002_Auto` made with `ActiveProject.SaveAs`), `dspace_com_explorer.py`, `dspace_dotnet_explorer.py`, `dspace_automation_probe.py`.
- API facts: `Components.{ModelTopology,HardwareTopology,DeviceTopology,ExternalWiring,IOFunctionLib,BusManager}`; `ActiveApplication.Algorithms.{CreateSuitableModelPortBlock,ConnectIOFunctionBlocksToModelPortBlocks,ConnectObjectsAutomatically,AssignChannelSet,AutoAssignChannelSet,AssignHardwareAutomatically}`; `ActiveApplication.ConnectObjects(a,b)`; `BuildManagement.Build()` returns `Success`, `RtaFullPath`. `Type.Name` is empty; use `Roles` (e.g. `ModelPortBlock`, `DataPort`, `FunctionBlockType`) and `IsOfRole()`.
- Function types in `IOFunctionLib > Function Library`: Voltage Out (creatable type `VoltageOutFunctionBlock`), Voltage In, Multi Bit Out, Multi Bit In, PWM/PFM In (`PwmPfmInFunctionBlock`), PWM/PFM Out, Digital Pulse Out, Wheelspeed Out and others. Create with `type_object.CreateChild(type_object.DataObjectTypes.Item(0), name)` (**unverified until the probe runs with --apply**).
- Project state: `Project_002` / `Application_001`, `Modified=False`, platform connection state 0 (not connected), `Assigned processing unit = ''`. Hardware topology holds only "SCALEXIO Processing Unit (1)" with Angle Units, onboard Ethernet, UART 5, SUBD: **no DS6101/DS6342 or other I/O channel sets**. Ask the lab which boards are installed before planning Voltage Out / digital / CAN assignments.
- Model Port Blocks in ConfigurationDesk (all ports PortType 3, Float64): `Driver` (9): Pos_AccPedal[%], Pos_BrakePedal[%], Pos_ClutchPedal[%], Gear[], SelectorLever[-3T|-2P|-1R|0N|1D], Angle_SteeringWheel[deg], v_x_Ref[km|h], a_x_Ref[m|s2], a_y_Ref[m|s2]. `VehicleDynamics` (167, some listed twice): Vehicle_Movement group (a_x/a_y/v_x/YawRate ..._Vehicle_CoG), Tire, WheelSpeed (omega_FL..RR_Wheel[rad|s]), Pressure (p_FL..RR_Brake[bar]), Torque, steering and suspension groups. `StartSystem` (6), `TorqueManager` (5). **There are no model input ports**, so monitor Inports V1-V3 need a model change.
- A project `VIRYA_AEB_HIL` exists in the same project root (owner unknown; may hold a VIRYA device topology; read-only inspection only).
- Safety: nothing created or saved so far; the apply test runs only in a copy; never use `AssignHardwareAutomatically`, `AutoAssignChannels`, `Build` or platform loading until the lab confirms the SCALEXIO unit and boards.
- Next: run the probe with `--apply --connect Driver:Pos_AccPedal`, read what the created block's ports are called and whether it connects, then write the full mapping script (dry-run by default, `--apply` in a copy).

---

## 12. UPDATE 2026-12-19 (afternoon) - supersedes earlier statements in this file

### Corrections
- **Hardware is NOT empty.** The earlier `Hardware_Topology.htfx` was only the project's stub topology. The real lab unit (registered platform, SCALEXIO Real-Time PC 192.168.140.10) has a **LabBox (19-slot)** with **DS6342 CAN Board (slot 15)** and **DS6101 Multi I/O Board (slots 16-18)**. This matches the project report. The user confirmed the SCALEXIO is free (2026-12-19).
- After **Import Hardware** (done manually in the GUI, in the copy `Project_002_Mapped`) the project topology contains these channel sets: CAN 2 (8 ch), Analog In 4 (10), Analog In 5 (1), Analog Out 6 (8), 7 (1), 8 (3), 9 (4), Digital In 3 (12), Digital Out 3 (12), Flexible In 3 (10), Power Control 2-1 (1), Resistance Out 2 (6), plus UART 5, Angle Unit Set, Ethernet Adapter 1 (Onboard).
- `MatchingPlatformConnectionState` is now **1** (ConfigurationDesk sees the platform) after the import. Nothing is loaded or started. Do NOT use Load/Start.
- `p_FL_Brake[bar]` is a scalar port in the VehicleDynamics Model Port Block (group Pressure). The model also has ASM `ExternalECU_*` inports in the Models browser; they are NOT model port blocks in the Global view and must stay unconnected (open loop).

### Automation: what works (verified on the real install)
- COM `Dispatch("ConfigurationDesk.Application")` (not GetActiveObject). Open a project with `app.Projects.Item(name).Open(False)`.
- `ProjectSaveAs` copy -> all edits only in the copy. `CreateChild` creates a function block; add to Global view; `Description` is written via its `Properties` entry (setattr fails).
- Function ports: Voltage Out -> `Voltage`; Multi Bit Out -> `Value` (1 bit). `ConnectObjects(function_port, model_port)` works; one model output may feed two blocks. Links persist after save + reopen.
- **Never call `Rollback` after a failed cosmetic write**: it invalidated cached objects (error E8). Re-fetch objects for every row.
- Channel assignment: `app.ActiveApplication.Algorithms.AssignChannelSet(item, channelSet, True)` (NOT on the application object). Verified: all six blocks got `DS6101 ... Analog Out 6` / `Digital Out 3`.

### Current state (copy `Project_002_HW2`, saved)
| ID | Block | Function | Model port (RAW, unscaled) | Channel set | Pin (report, unverified) |
|---|---|---|---|---|---|
| A1a | APP1_Voltage | Voltage Out | Driver:Pos_AccPedal[%] | Analog Out 6 | X1-11 |
| A1b | APP2_Voltage | Voltage Out | Driver:Pos_AccPedal[%] | Analog Out 6 | X1-12 |
| A2 | BRK_SW | Multi Bit Out | Driver:Pos_BrakePedal[%] | Digital Out 3 | X1-15 |
| A3a | GEAR_D | Multi Bit Out | Driver:SelectorLever | Digital Out 3 | X2-20 |
| A3b | GEAR_R | Multi Bit Out | Driver:SelectorLever | Digital Out 3 | X2-21 |
| B5 | BRK_PRESS | Voltage Out | VehicleDynamics:p_FL_Brake[bar] | Analog Out 6 | X2-16 |

Copies on disk (can be deleted in the ConfigurationDesk project list, never `Project_002`): `Project_002_Mapped`, `Project_002_HW`, `Project_002_HW2` (latest).

### NOT DONE / blockers
1. **All connections are raw and unscaled** (%, bar -> Voltage Out expects volts, max 10 V). Needs a Simulink `HIL_Conditioning` subsystem (APP1 V = 0.5+0.04*%, APP2 half scale, BRK_SW >5 % with hysteresis, GEAR_D/GEAR_R from SelectorLever, BRK_PRESS V = 0.5+0.04*bar), re-import, then re-run the mapper WITHOUT `--allow-raw`. **Do not build/download the current copy.**
2. Individual channel numbers not read back yet (only the channel set); check distinct channels in the GUI.
3. Digital output level/mode properties (`DigitalOutputMode`, `HighReferencePotential`, `Polarity`) are defaults; verify against the VCU input levels.
4. Processing unit not assigned (`ProcessingUnitApplication_1`: Assigned processing unit = ''); no build, no load. Do these manually only after the above.
5. V1-V3 (VCU outputs) need new monitor Inports in the model. CAN rows (A4, B1-B4): Bus Manager licence expired, no DBC; the DS6342 board itself is present.
6. VCU pin list / datasheet and DBC (or VIRYA ROS2 topic list) still missing; target (analog VCU vs VIRYA) undecided.

### New files
- `dspace_cfd_mapper.py` (v3.1): table-driven mapper. Dry run default; `--apply` works in a copy; `--assign` assigns channel sets; `--allow-raw` structure test only; `--allow-connected` needed while platform state = 1. Writes `cfd_mapper_*.txt/.csv` to `Documents`.
- `dspace_cfd_discover.py` (v5), `dspace_cfd_create_probe.py`, `dspace_dotnet_explorer.py`, `dspace_com_explorer.py`, `dspace_automation_probe.py` as before.

### Extra error log entries
- E8: `Property '<unknown>.Description' can not be set` + later `list index out of range` -> cause: setattr on COM object, then `Rollback` invalidated cached objects. Fixed (Properties entry, no rollback, fresh lookups).
- E9: `<unknown>.AssignChannelSet` -> method lives on `ICaAlgorithms` (`Application.Algorithms`). Fixed.
- E10: `GetActiveObject` -> 0x800401E3; use `Dispatch` (starts its own instance; close the GUI window first).

---

## 13. External VCU documents received (2026-12-19) - changes the target

Files: `VIRYA_DBW_Skateboard.pdf` (Rev 1.0.1, Sep 2025), `APM_DBW_Interface_Definitions_v1.0_1.pdf` (draft v1.0, 10-05-2026), `LENOVO_ThinkEdge_SE50_i7_8th_Gen_Spec.pdf`.

- **No analog VCU pins exist in these documents.** The external system is a Drive-By-Wire vehicle taking COMMANDS (speed, brake, steering) over CAN and ROS2/Ethernet. The six analog blocks (APP1/APP2, BRK_SW, GEAR_D/R, BRK_PRESS) belong to the report's analog-VCU idea; they are parked, not deleted.
- **Skateboard (ROS2):** SE50 (ROS2, Fast DDS, ROS_DOMAIN_ID=5, IP 192.168.1.100, wired LAN only) + Controllino (Modbus/Ethernet, 192.168.0.5) + Curtis (CAN `can0`, 500 kbit/s via PCAN). Topics @20 Hz: `/dbw/deadman_switch` (String "Auto"), `/dbw/auto/cmd_vel` (Float64 m/s, max 1.39), `/dbw/auto/cmd_steer` (Float64 deg, left positive, +-30), `/dbw/auto/brake` (Bool, on change), `/dbw/auto/indicator` (Int32: 0/2/3/4). Feedback: current_steer, vehicle_speed, brake_status, mode, status, diagnostics. Subnet inconsistency in the doc (192.168.1.x vs 192.168.0.4/0.5) - clarify.
- **APM (CAN):** `APM_DBW.dbc` (validated with cantools). Proprietary A request 0x12280797 (29-bit, 50 ms): drive mode (F=1,R=3,N=0), speed m/s x100 (16 bit LSB first), brake 0-100 %, turtle mode, CCU enable = 1. Proprietary B status 0x12910109 (100 ms): drive mode, speed mode, DBW/LLC stop/interlock/charging/emergency bits, battery %, speed x0.01. **No steering command in A; B2-B3 steering feedback is listed in the layout table but Reserved in the field table.** Bit rate for APM not stated (skateboard: 500 kbit/s).
- **SE50** is the onboard ROS2 computer (2x RJ45, 2x RS232, optional CAN and 4DI/4DO industry card), not the VCU.
- Mapping to ASM ports for the CAN route (physical units; Bus Manager does the scaling): Set_Drive_Mode <- Driver:SelectorLever (1->1, 0->0, -1->3, P/T->0); Set_Vehicle_Speed <- Driver:v_x_Ref[km|h]/3.6, CLAMPED to the vehicle limit (1.39 m/s for the skateboard); Set_Brake <- Driver:Pos_BrakePedal[%]; Turtle=1, CCU_Enable=1 constants. Steering: open question.
- Blockers unchanged: Bus Manager licence expired. New questions for Virya listed in the chat (steering over CAN, ID format, bit rate, feedback bytes, timeouts).
- Safety: never send the 60 km/h ModelDesk scenarios to a real vehicle; bench test on a CAN analyzer first; trained operator, E-stop, handbrake; no deadman bypass.

## 14. Decision: VIRYA skateboard via ROS2 over UDP (2026-12-19)

- Target confirmed by user: **VIRYA skateboard (ROS2)**. `/dbw/auto/cmd_steer` is the **steering-WHEEL angle** (deg, left positive, +-30).
- Route: SCALEXIO UDP Transmit -> SE50 gateway (`se50_udp_ros2_gateway.py`) -> ROS2 topics (`ROS_DOMAIN_ID=5`). Test stand-in: `udp_test_sender.py`.
- UDP payload: little-endian float64 `[v_x_Ref km/h, Angle_SteeringWheel deg, Pos_BrakePedal %, enable(optional)]`; 32 bytes, or 24 bytes meaning enable=1. Other lengths and non-finite values are rejected.
- Gateway safety: dry run by default; `--arm` needs ROS_DOMAIN_ID=5, the checklist and typing ARM. Hard limits 1.39 m/s and +-30 deg (can only be lowered). Link timeout 0.25 s then brake + 0 speed for a 1 s holdoff, then it stops publishing so the DBW idles itself. `--max-accel 0.5` and `--max-steer-rate 20` are my own defaults: tune with the operator.
- Tested in sandbox (dry run only): clamping, slew, brake at end, timeout, garbage rejection, 24-byte packets, scaling, ARM refusals. **The rclpy/--arm path is untested** (no ROS2 in the sandbox).
- Scenarios reach ~60 km/h: scale speed by ~0.083 and steering by ~0.1 (or build a separate low-speed profile) before any physical test.
- Analog blocks (APP1/APP2, BRK_SW, GEAR_D/R, BRK_PRESS) in Project_002_HW2 are parked, not needed for this route.
- Open: UDP/Ethernet blocks must be placed in the GUI (not in the automation list); which SCALEXIO Ethernet port and IP plan (proposal: dedicated subnet 192.168.50.x, unverified); ASM steering sign vs "left positive" (check yaw rate in TC01); confirm v_x_Ref is non-zero in the test cases.

## 15. Online run sequence from the team's run sheet (2026-12-19)

Order TC03, TC02, TC01. Once: ControlDesk Home > Status Control > Go Online (confirm Application_001.rta), Start Measuring.
Per test: ModelDesk Pool road + scenario; Plotting > Open (Vehicle_Complete.xml); Experiment > Download All; ControlDesk Recording > Start Immediate (Recorder 1, up to 70 s);
Plotting > Start; Maneuver Control > Start (60 s); Maneuver Control > Stop; Plotting > Stop > Save Capture; Maneuver Control > Reset; stop recording (or 70 s auto-stop);
Measurement Data Pool: confirm rec1_00x.mf4. End: Stop Measuring, Go Offline.
Names: TC02 = Road_for_Accln_&_Brake.rd (decided: this road only) + scenario Scenario_for_Accleration.xml in the run sheet (report spelling: Scenario_for_Acceleration); TC03 names not given in the run sheet (assumed Scenario_for_brake / Road_for_Accln_&_Brake.rd); TC01 = HandlingTrack_11.rd + Video_traffic_Scenario.xml.
Code: `dspace_run_checklist.py` (guided, logs to CSV, does not control dSPACE); progress report and analyzer accept both TC02 spellings. Button names unverified on screen.

## 16. Offline replay link: mf4_to_skateboard_csv.py (2026-12-19)

Converts a ControlDesk MF4 (one test) into t,speed_mps,steer_deg,brake for `skateboard_dbw_tool.py drive --csv`. Speed scaled down to <= 0.5 m/s, steering <= 15 deg by default (vehicle limits 1.39 m/s, 30 deg).
Data-level replay only, NOT a real-time SCALEXIO-to-vehicle link (Ethernet and Bus Manager licences expired). Tested on synthetic MF4 and the fake-ROS dry run only; steering sign vs ASM unverified (--steer-sign -1 if reversed).

## 17. Two paths, as clarified with the user (2026-12-20)

- Path A (conventional, report): ModelDesk -> Simulink -> ConfigurationDesk signal mapping -> Bus Manager (CAN matrix from DBC + Restbus simulation) -> DS6342 CAN board -> CAN bus -> vehicle. BLOCKED: Bus Manager licence; also no skateboard CAN database (skateboard interface is ROS2; APM DBC has no steering). Ethernet/UDP alternative blocked by the Ethernet licence.
- Path B (executed): ModelDesk MOD_Vehicle_Final -> existing Application_001.rta loaded by ControlDesk (no ConfigurationDesk step in the run; .rta is an earlier ConfigurationDesk build output) -> ControlDesk VehicleDynamics_006_SCALEXIO/Experiment_001 Go Online + Recorder 1, with ModelDesk Download All + Plotting + Maneuver Start in the SAME run -> rec1_006..008.mf4 (Driver outputs only) -> Ubuntu ~/dbw_demo mf4_to_skateboard_csv.py -> skateboard_dbw_tool.py drive --csv -> /dbw/* ROS2.
- Terminology: Path B is real-time open-loop simulation + open-loop replay of recorded commands on the vehicle. NOT MIL, NOT HIL.
- CORRECTED by the user (2026-12-20): NO build was run. ControlDesk loaded an EXISTING Application_001.rta (+ .sdf) stored in the ControlDesk folder VehicleDynamics_006_SCALEXIO at Go Online. ControlDesk cannot build, so the .rta is an earlier ConfigurationDesk build output; source project and date unknown (check: ControlDesk platform properties, file dates, findstr on the .sdf). Project_002_HW2 was only saved, never built. No script builds or assigns the processing unit (checked). Whether the app drives DS6101 outputs is unknown: keep them unconnected.
