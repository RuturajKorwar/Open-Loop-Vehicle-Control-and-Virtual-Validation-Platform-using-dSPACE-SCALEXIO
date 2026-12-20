# Path A Procedure: Steps and Design Decisions

> **Status: designed, not executed** (Bus Manager licence expired; no VCU pin list; no vehicle DBC).
> This document describes how Path A is carried out and why each choice was made. Steps that need
> the licence or the VCU are marked **[blocked]**.

[Back to the Path A README](README.md) · [Execution quick reference](EXECUTION.md)

---

## Contents

1. [Goal and scope](#1-goal-and-scope)
2. [Architecture](#2-architecture)
3. [Step-by-step procedure](#3-step-by-step-procedure)
4. [Design decisions](#4-design-decisions)
5. [Conditioning algorithm](#5-conditioning-algorithm)
6. [CAN matrix and Restbus algorithm](#6-can-matrix-and-restbus-algorithm)
7. [Signal-mapping automation](#7-signal-mapping-automation)
8. [Verification](#8-verification)
9. [Open items](#9-open-items)

---

## 1. Goal and scope

Path A tests a real VCU in open loop. The ASM model provides the driver inputs and the vehicle
states; SCALEXIO converts them into the electrical and CAN signals the VCU would see in the vehicle;
the VCU's actuator commands are measured but never fed back into the model.

## 2. Architecture

![Path A block diagram](../docs/diagrams/pathA_block_diagram.png)

The chain is: ModelDesk scenario → ASM model on SCALEXIO → `HIL_Conditioning` → DS6101 analog and
digital outputs, plus Bus Manager Restbus → DS6342 CAN → VCU. The VCU outputs return on DS6101
inputs for monitoring.

## 3. Step-by-step procedure

### Step 1: Prepare the scenarios (done, shared with Path B)

Use ModelDesk project `MOD_Vehicle_Final` with TC01 (`HandlingTrack_11.rd`, `Video_traffic_Scenario`),
TC02 and TC03 (`Road_for_Accln_&_Brake.rd` with `Scenario_for_Accleration` and `Scenario_for_brake`).
Check the consistency status is Valid for each.

### Step 2: Generate the CAN matrix

Run `pathA_make_dbc.py`. It writes `config/PathA_Restbus.dbc` and a signal table, reloads the DBC
and encodes and decodes every message. When the vehicle supplier provides the real database,
check it with `pathA_make_dbc.py --check <file>` and use it instead.

### Step 3: Build the conditioning subsystem

In MATLAB run `pathA_build_conditioning` and then `pathA_conditioning_selftest`. The self-test must
report PASS. Then run `pathA_build_conditioning('<path>\ASM_VehicleDynamics.slx')`, which adds
`HIL_Conditioning` and three `HIL_Monitor` inports to a **copy** named `ASM_VehicleDynamics_PathA.slx`.
Connect the four conditioning inputs to `Pos_AccPedal`, `Pos_BrakePedal`, `SelectorLever` and
`p_FL_Brake`, and expose the six outputs as the model port block `HIL_Conditioning`.

### Step 4: Create the ConfigurationDesk project copy

Copy `Project_002_HW2` (it already holds the SCALEXIO hardware topology) to `Project_002_PathA`.
Replace the model topology with `ASM_VehicleDynamics_PathA.slx`. Check that the model port block
`HIL_Conditioning` appears with ports `APP1_V`, `APP2_V`, `BRK_SW`, `GEAR_D`, `GEAR_R`, `BRK_PRESS_V`.

### Step 5: Map the analog and digital signals

Run `dspace_cfd_mapper.py` as a dry run, read the plan, then apply it in a copy with channel
assignment (see [EXECUTION](EXECUTION.md)). Without `--allow-raw` the mapper connects the
conditioned ports, not the raw model ports.

### Step 6: Configure the Restbus [blocked]

In ConfigurationDesk Bus Manager: import `PathA_Restbus.dbc`; set ESP_ECU, EPS_ECU, BMS_ECU and
GATEWAY as simulated nodes and VCU as the real node; connect `ESP_Status` and `EPS_Status` signals to
the model ports listed in the README; assign the bus to DS6342 channel set CAN 2, channel 1,
500 kbit/s. The exact Bus Manager dialogs could not be checked because the licence is expired.

### Step 7: Add the VCU as external device [blocked]

Create the VCU as an external device with its connector pins (X1, X2) and wire each DS6101 function
and the DS6342 channel to its pin. This needs the VCU pin list and datasheet.

### Step 8: Build and load

Assign `ProcessingUnitApplication_1` to "SCALEXIO Processing Unit (1)" and build the application
by hand. Copy the `.sdf` outside the ControlDesk project, load the `.rta` in ControlDesk and add the
`.sdf`.

### Step 9: Run the tests [blocked until steps 6 and 7]

Run TC03, TC02 and TC01 from ModelDesk as in Path B, with ControlDesk recording the analog outputs,
the VCU feedback inputs and the CAN bus.

### Step 10: Check and report

Export the CAN log and run `pathA_can_log_check.py`. Export the conditioning inputs and outputs to
CSV and run `pathA_conditioning_reference.py --check`. Plot the driver and vehicle signals with
the Path B plotting script. Write the report with limits agreed with the guide.

## 4. Design decisions

| ID | Decision | Reason |
| --- | --- | --- |
| A-D1 | Conditioning inside the model (`HIL_Conditioning`), not in ConfigurationDesk | keeps scaling visible, testable in Simulink and identical to the Python reference |
| A-D2 | Redundant pedal tracks APP1 and APP2 (APP2 = APP1 / 2) | matches the report's VCU interface; lets the VCU detect a pedal fault |
| A-D3 | Brake switch with hysteresis (on 5 %, off 3 %) | avoids chattering of a digital input around one threshold |
| A-D4 | Gear inputs decoded from `SelectorLever` after rounding | the lever is a numeric signal; rounding avoids false states from small numeric noise |
| A-D5 | All voltages clipped to 0..5 V | protects VCU inputs from out-of-range model values |
| A-D6 | VCU outputs only monitored | keeps the test open loop, as the project scope requires |
| A-D7 | Draft DBC generated by script | the vehicle DBC is missing; a script makes the draft reproducible and easy to replace |
| A-D8 | Automation in project copies, dry run first | the original project stays intact; every change is reviewed before it is applied |
| A-D9 | Build and load by hand | they change the shared SCALEXIO; a person must confirm them |

## 5. Conditioning algorithm

For each 1 ms step, with inputs pedal `a` [%], brake `b` [%], lever `s`, pressure `p` [bar]:

```text
APP1_V      = clip(0.5 + 0.04 * clip(a, 0, 100), 0, 5)
APP2_V      = APP1_V / 2
BRK_SW      = 1 if b > 5;  0 if b < 3;  else unchanged      (relay with hysteresis)
GEAR_D      = 1 if round(s) == 1  else 0
GEAR_R      = 1 if round(s) == -1 else 0
BRK_PRESS_V = clip(0.5 + 0.04 * clip(p, 0, 100), 0, 5)
```

| Pedal % / bar | APP1 [V] | APP2 [V] | BRK_PRESS [V] |
| --- | --- | --- | --- |
| 0 | 0.50 | 0.25 | 0.50 |
| 25 | 1.50 | 0.75 | 1.50 |
| 50 | 2.50 | 1.25 | 2.50 |
| 75 | 3.50 | 1.75 | 3.50 |
| 100 | 4.50 | 2.25 | 4.50 |

## 6. CAN matrix and Restbus algorithm

| Message | ID | Cycle | Sender | Signals (scale) | Source |
| --- | --- | --- | --- | --- | --- |
| VCU_Cmd | 0x100 | 10 ms | VCU (real) | TorqueReq 0.1 Nm, BrakeReq 0.5 %, SteerReq 0.1°, GearReq | inspected only |
| ESP_Status | 0x200 | 10 ms | ESP_ECU (simulated) | VehSpeed 0.01 km/h, LongAccel, LatAccel 0.01 m/s², YawRate 0.01 °/s | VehicleDynamics |
| EPS_Status | 0x210 | 10 ms | EPS_ECU (simulated) | SteerAngle 0.1° | Driver |
| BMS_Status | 0x300 | 100 ms | BMS_ECU (simulated) | SOC 0.5 % | constant |

Bus Manager transmits each simulated message cyclically. In each period it reads the mapped model
ports, applies `raw = (physical - offset) / scale`, packs the bits little-endian at the start bits
in the DBC and sends the frame. The checker reverses this to verify the values.

## 7. Signal-mapping automation

`dspace_cfd_mapper.py` reads its table (`config/pathA_mapping_table.json`) and, for each row:

1. finds the model port in the ConfigurationDesk project (conditioned port first, raw port only with `--allow-raw`);
2. in apply mode, saves the project as a copy, then creates the function block (`Voltage Out`, `Multi Bit Out`, ...);
3. connects the block's function port to the model port and reads the link back (PASS or FAIL);
4. with `--assign`, assigns the preferred channel set (Analog Out 6, Digital Out 3, Digital In 3);
5. writes a text log and a CSV of every row.

Rows A4 and B1 to B4 (CAN) are listed as blocked and never created.

## 8. Verification

| Check | Tool | Pass condition |
| --- | --- | --- |
| DBC consistency | `pathA_make_dbc.py --check` | every message encodes and decodes |
| Conditioning in Simulink | `pathA_conditioning_selftest.m` | 0 mismatches over 14 vectors |
| Conditioning on hardware | `pathA_conditioning_reference.py --check export.csv` | voltages within 0.02 V, logic exact |
| Mapping | mapper log and CSV | every created row reads back PASS |
| Restbus timing | `pathA_can_log_check.py` | each simulated message present; mean cycle within 20 % |
| Open loop | ConfigurationDesk signal chain | `ExternalECU_*` inports unconnected |

## 9. Open items

- Renew the Bus Manager licence.
- Obtain the VCU pin list, datasheet and harness; confirm voltage levels and pin numbers.
- Obtain the vehicle CAN database and replace the draft DBC.
- Run the MATLAB conditioning self-test on the project PC.
