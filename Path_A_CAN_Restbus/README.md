# Path A: Conventional CAN Path (Restbus and VCU)

> **Status: designed, not executed.** The ConfigurationDesk **Bus Manager licence is expired**, so
> the CAN Restbus cannot be configured. A VCU pin list and a vehicle CAN database are also missing.
> This folder holds everything needed to run Path A once those are available.

[Back to the project README](../README.md) · [Procedure](PROCEDURE.md) · [Execution](EXECUTION.md)

---

## Contents

1. [What Path A does](#1-what-path-a-does)
2. [Block diagram](#2-block-diagram)
3. [Workflow and status](#3-workflow-and-status)
4. [Signal mapping](#4-signal-mapping)
5. [Hardware setup](#5-hardware-setup)
6. [Software and versions](#6-software-and-versions)
7. [Installation](#7-installation)
8. [Files in this folder](#8-files-in-this-folder)
9. [Dependencies per file](#9-dependencies-per-file)
10. [Header files and generated code](#10-header-files-and-generated-code)
11. [Execution environments](#11-execution-environments)
12. [Prerequisites still missing](#12-prerequisites-still-missing)
13. [Safety](#13-safety)
14. [Test status of the code](#14-test-status-of-the-code)

---

## 1. What Path A does

Path A connects the real-time ASM simulation to the vehicle's control unit as a live hardware link:

1. ModelDesk sets the scenario (TC01 to TC03), exactly as in Path B.
2. A conditioning subsystem, `HIL_Conditioning`, converts model signals into the voltages and
   switch levels the VCU expects.
3. ConfigurationDesk maps these signals to DS6101 analog and digital outputs.
4. Bus Manager builds the CAN communication matrix from a DBC and simulates the missing ECUs
   (ESP, EPS, BMS, GATEWAY) on the DS6342 CAN board; the VCU is the real node.
5. The VCU's actuator outputs are read back on DS6101 inputs for monitoring only, so the loop stays open.
6. ControlDesk runs the application, measures the signals and records the CAN bus.

## 2. Block diagram

![Path A block diagram](../docs/diagrams/pathA_block_diagram.png)

## 3. Workflow and status

![Path A workflow status](../docs/diagrams/pathA_workflow_status.png)

| Step | Status | Note |
| --- | --- | --- |
| 1 Scenarios | Done | shared with Path B |
| 2 Conditioning | Code ready | `pathA_build_conditioning.m`, not run on the project PC |
| 3 I/O mapping | Partial | six DS6101 blocks created as raw links in `Project_002_HW2` by `dspace_cfd_mapper.py` |
| 4 Restbus | Blocked | Bus Manager licence expired |
| 5 Build and load | To do | after steps 2 to 4 |
| 6 VCU wiring and test | Blocked | no VCU pin list or datasheet |
| 7 Record and check | Code ready | `pathA_can_log_check.py`, `pathA_conditioning_reference.py` |
| 8 Report | To do | from real recordings |

## 4. Signal mapping

![Path A signal mapping](../docs/diagrams/pathA_signal_mapping.png)

| ID | ASM source | Conditioning | SCALEXIO function | VCU pin / message |
| --- | --- | --- | --- | --- |
| A1a | `Driver/Pos_AccPedal[%]` | `APP1_V = 0.5 + 0.04 × %` | Voltage Out `APP1_Voltage`, Analog Out 6 | X1-11 |
| A1b | `Driver/Pos_AccPedal[%]` | `APP2_V = APP1_V / 2` | Voltage Out `APP2_Voltage`, Analog Out 6 | X1-12 |
| A2 | `Driver/Pos_BrakePedal[%]` | on above 5 %, off below 3 % | Multi Bit Out `BRK_SW`, Digital Out 3 | X1-15 |
| A3a | `Driver/SelectorLever` | `== 1` (D) | Multi Bit Out `GEAR_D`, Digital Out 3 | X2-20 |
| A3b | `Driver/SelectorLever` | `== -1` (R) | Multi Bit Out `GEAR_R`, Digital Out 3 | X2-21 |
| B5 | `VehicleDynamics/p_FL_Brake[bar]` | `0.5 + 0.04 × bar` | Voltage Out `BRK_PRESS`, Analog Out 6 | X2-16 |
| A4 | `Driver/Angle_SteeringWheel[deg]` | scale 0.1° | Bus Manager, DS6342 CAN 2 ch 1 | `EPS_Status` 0x210, 10 ms |
| B1-B4 | `v_x`, `a_x`, `a_y`, `YawRate` | 0.01 per bit | Bus Manager, DS6342 CAN 2 ch 1 | `ESP_Status` 0x200, 10 ms |
| V1-V3 | new `HIL_Monitor` inports | monitor only | PWM/PFM In, Multi Bit In, Digital In 3 | X2-07, X2-08, X2-09 |

Pins, voltage ranges and CAN IDs come from the project report and the draft DBC. They are
**not verified** against a VCU datasheet or a supplier database.

## 5. Hardware setup

| Component | Details | Role in Path A |
| --- | --- | --- |
| SCALEXIO Real-Time PC | HCP P03, "SCALEXIO Processing Unit (1)", 192.168.140.10 | runs the model, conditioning and Restbus at 1 ms |
| LabBox | 19 slots, IOCNET to the Real-Time PC | holds the I/O boards |
| DS6101 Multi-I/O | slots 16-18; Analog Out 6 (8 ch), Digital Out 3 (12), Digital In 3 (12), and more | VCU analog and digital signals |
| DS6342 CAN | slot 15; channel set CAN 2 (8 channels) | Restbus on channel 1, 500 kbit/s |
| Host PC | Windows 10 Enterprise, Ethernet to the SCALEXIO | configuration, build, measurement |
| VCU | external device, connectors X1 and X2 (from the report) | real node under test (not available) |
| Lab power supply | 12 V for the VCU (X1-01 / X1-02) | VCU supply |

## 6. Software and versions

| Software | Version | Licence needed |
| --- | --- | --- |
| dSPACE ConfigurationDesk | 2026-A (26.2) | yes; **Bus Manager option expired** |
| dSPACE ModelDesk, ControlDesk | 2026-A | yes |
| MATLAB / Simulink | R2026a (26.1.0.3312084, Update 4) | yes |
| Python | 3.12, 64-bit | no |
| cantools | 46.0.0 tested | no |
| pywin32 | 311 | no |

## 7. Installation

On the Windows host PC, in Command Prompt:

```bat
cd /d C:\DemoProject\Path_A_CAN_Restbus\code
"C:\Program Files\Python312\python.exe" -m pip install -r requirements.txt
"C:\Program Files\Python312\python.exe" demo_preflight.py
```

In MATLAB, add the folder to the path:

```matlab
addpath('C:\DemoProject\Path_A_CAN_Restbus\code')
```

## 8. Files in this folder

| File | Purpose |
| --- | --- |
| `code/pathA_make_dbc.py` | writes and checks `config/PathA_Restbus.dbc` and the signal table for Bus Manager |
| `code/pathA_build_conditioning.m` | builds `HIL_Conditioning` (standalone test model, and in a copy of the ASM model) |
| `code/pathA_conditioning_selftest.m` | simulates `HIL_Conditioning` against the reference test vectors |
| `code/pathA_conditioning_reference.py` | reference conversions; writes test vectors; checks measured CSV exports |
| `code/dspace_cfd_mapper.py` | creates and connects the DS6101 function blocks in a ConfigurationDesk project copy |
| `code/dspace_cfd_discover.py` | read-only discovery of a ConfigurationDesk project, hardware and channel sets |
| `code/pathA_can_log_check.py` | checks a recorded CAN log: presence, cycle times, decoded ranges |
| `code/demo_preflight.py` | read-only check of Python, libraries and dSPACE registration |
| `config/PathA_Restbus.dbc` | draft CAN matrix: VCU_Cmd 0x100, ESP_Status 0x200, EPS_Status 0x210, BMS_Status 0x300 |
| `config/PathA_Restbus_signals.csv` | the same matrix as a table (start bit, length, scale, ASM source) |
| `config/pathA_mapping_table.json` | the mapper's table (rows A1a to V3) |
| `config/conditioning_test_vectors.csv` | inputs and expected outputs for the conditioning |

## 9. Dependencies per file

| File | Needs |
| --- | --- |
| `pathA_make_dbc.py`, `pathA_can_log_check.py` | Python 3.9+, `cantools` |
| `pathA_conditioning_reference.py` | Python standard library only |
| `dspace_cfd_mapper.py`, `dspace_cfd_discover.py` | Windows, 64-bit Python, `pywin32`, ConfigurationDesk 2026-A; mapper needs the discovery script in the same folder |
| `pathA_build_conditioning.m`, `pathA_conditioning_selftest.m` | MATLAB R2026a with Simulink |

## 10. Header files and generated code

No C or C++ code is written by hand, so there are no project header files. The real-time C code
and its headers are generated by the ConfigurationDesk build from the Simulink model and the
Bus Manager configuration; only the resulting `.rta` and `.sdf` are used.

## 11. Execution environments

| Environment | Runs |
| --- | --- |
| Windows host PC, Command Prompt | Python tools, ConfigurationDesk automation (close the GUI first) |
| MATLAB R2026a on the host PC | conditioning builder and self-test |
| ConfigurationDesk GUI | Bus Manager set-up, build (manual) |
| ControlDesk GUI | load, measure, record (manual) |
| SCALEXIO Real-Time PC | the Path A real-time application |

## 12. Prerequisites still missing

| Missing item | Needed for | Who provides it |
| --- | --- | --- |
| Bus Manager licence | Restbus and CAN mapping | lab / dSPACE licence administrator |
| VCU pin list and datasheet | wiring, voltage levels, external device in ConfigurationDesk | VCU supplier (Virya) |
| Vehicle CAN database (DBC/ARXML) | replacing the draft `PathA_Restbus.dbc` | vehicle supplier (Virya) |
| VCU unit and harness | step 6 | lab |

## 13. Safety

- Never connect the DS6101 outputs to anything until the pin list and voltage levels are confirmed.
- Never connect `ExternalECU_*` or `ExternalPlant_*` inports: the loop must stay open.
- Automation edits only a project **copy**; `Project_002` is never changed.
- Build and load are done by hand, never by script.

## 14. Test status of the code

| File | Tested how |
| --- | --- |
| `pathA_make_dbc.py` | run here: DBC written, reloaded, every message encoded and decoded |
| `pathA_conditioning_reference.py` | run here: 14 test vectors, self-check PASS |
| `pathA_can_log_check.py` | run here on synthetic candump and Vector ASC logs |
| `dspace_cfd_mapper.py` | run on the real ConfigurationDesk install: dry run, apply of 6 blocks (PASS), channel sets assigned |
| `pathA_build_conditioning.m`, `pathA_conditioning_selftest.m` | **not run yet** (no MATLAB here); run the self-test on the project PC first |
