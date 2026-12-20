# Path A Execution: Quick Reference

> **Status: designed, not executed.** Steps marked **[blocked]** need the Bus Manager licence or
> the VCU. Everything else can be run now.

[Back to the Path A README](README.md) · [Procedure](PROCEDURE.md)

---

## Before you start

- [ ] Code copied to `C:\DemoProject\Path_A_CAN_Restbus` (folders `code` and `config`)
- [ ] `pip install -r code\requirements.txt` done; `demo_preflight.py` shows 0 FAIL
- [ ] ConfigurationDesk window closed before running any `dspace_cfd_*.py` script
- [ ] MATLAB R2026a with Simulink available
- [ ] For steps 6 to 9: Bus Manager licence valid, VCU pin list and harness available

In Command Prompt, set a short name for Python once:

```bat
cd /d C:\DemoProject\Path_A_CAN_Restbus\code
set PY="C:\Program Files\Python312\python.exe"
```

## 1. CAN database

```bat
%PY% pathA_make_dbc.py
%PY% pathA_make_dbc.py --check ..\config\PathA_Restbus.dbc
```

Expected: four messages listed as OK and `All messages encode and decode correctly.`

## 2. Conditioning reference and test vectors

```bat
%PY% pathA_conditioning_reference.py
%PY% pathA_conditioning_reference.py --vectors ..\config\conditioning_test_vectors.csv
```

## 3. Conditioning subsystem (MATLAB)

```matlab
cd('C:\DemoProject\Path_A_CAN_Restbus\code')
pathA_build_conditioning                % builds HIL_Conditioning_test.slx
pathA_conditioning_selftest             % must print: HIL_Conditioning self-test PASS
pathA_build_conditioning('C:\Users\HP\Documents\dSPACE\ModelDesk\2026-A\VehicleDynamics_006\Simulation\Models\ASM_VehicleDynamics.slx')
```

The last line creates `ASM_VehicleDynamics_PathA.slx` next to the original. Then connect the four
inputs of `HIL_Conditioning` and expose its outputs as the model port block `HIL_Conditioning`.

## 4. ConfigurationDesk project copy

In ConfigurationDesk: open `Project_002_HW2`, Save As `Project_002_PathA`, replace the model
topology with `ASM_VehicleDynamics_PathA.slx`, save, and close ConfigurationDesk. Then check it:

```bat
%PY% dspace_cfd_discover.py --launch --open-project Project_002_PathA --out "%USERPROFILE%\Downloads\pathA_discovery.txt"
```

## 5. Analog and digital mapping

```bat
rem dry run: prints the plan, changes nothing
%PY% dspace_cfd_mapper.py --launch --open-project Project_002_PathA --table ..\config\pathA_mapping_table.json

rem apply in a copy, assign channel sets, save the copy (asks you to type YES)
%PY% dspace_cfd_mapper.py --launch --open-project Project_002_PathA --table ..\config\pathA_mapping_table.json --apply --assign --save --copy-name Project_002_PathA_Mapped
```

Expected: rows A1a, A1b, A2, A3a, A3b, B5 end with `PASS` and `ASSIGNED`; A4 and B1 to B4 are
listed as blocked; V1 to V3 wait for the `HIL_Monitor` inports.

## 6. Restbus in Bus Manager [blocked]

1. Open `Project_002_PathA_Mapped`, open Bus Manager.
2. Import `config\PathA_Restbus.dbc`.
3. Simulated nodes: ESP_ECU, EPS_ECU, BMS_ECU, GATEWAY. Real node: VCU.
4. Map `ESP_Status` and `EPS_Status` signals to the model ports (see `config\PathA_Restbus_signals.csv`).
5. Assign the bus to DS6342, channel set CAN 2, channel 1, 500 kbit/s. Save.

## 7. VCU external device [blocked]

Create the VCU device with connectors X1 and X2 and wire each function block to its pin
(table in the README, section 4). Confirm every pin and voltage with the VCU datasheet first.

## 8. Build and load (by hand)

1. `ProcessingUnitApplication_1` > Assigned processing unit: SCALEXIO Processing Unit (1).
2. Build tab > Build. Copy the new `.sdf` to `C:\Temp\sdf\`.
3. ControlDesk: Go Online, load the new `.rta`, add the `.sdf`, Start Measuring.

## 9. Run the tests [blocked until steps 6 and 7]

Use the same ModelDesk sequence as Path B for TC03, TC02, TC01, with ControlDesk Recorder 1 also
recording `APP1_Voltage`, `APP2_Voltage`, `BRK_SW`, `GEAR_D`, `GEAR_R`, `BRK_PRESS`, the VCU feedback
inputs and the CAN bus.

## 10. Check the results

```bat
rem CAN log: candump, Vector .asc or CSV (time,id,data)
%PY% pathA_can_log_check.py ..\results\pathA_can.asc --csv ..\results\pathA_can_summary.csv

rem conditioning outputs exported from ControlDesk to CSV (column names as in the vectors file)
%PY% pathA_conditioning_reference.py --check ..\results\pathA_conditioning_export.csv
```

## Results record

| Item | Value |
| --- | --- |
| Project built | |
| Build date and `.rta` name | |
| CAN log file | |
| CAN check result | |
| Conditioning check result | |
| TC01 / TC02 / TC03 MF4 files | |

## If something fails

| Symptom | Fix |
| --- | --- |
| `cantools is missing` | `%PY% -m pip install cantools` |
| Mapper says the conditioned port is missing | the model copy does not expose `HIL_Conditioning`; re-check step 3 and re-import the topology |
| `GetActiveObject` or COM error | close ConfigurationDesk; run with `--launch` |
| Mapper refuses: platform connected | use `--allow-connected` only if nothing is loaded on the SCALEXIO |
| Licence dialog for Bus Manager | expected while the licence is expired: step 6 cannot run |
| Self-test mismatches in MATLAB | compare with `pathA_conditioning_reference.py`; check block parameters in `HIL_Conditioning` |
| CAN check: message missing | the node is not simulated or the bus is not assigned to the channel |
| CAN check: FAIL cycle | wrong cycle time in Bus Manager, or bus overload |
