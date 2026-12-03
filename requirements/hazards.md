# Preliminary hazard log (RMD-L-7015 bench)

First-pass hazard log for a bench setup with a commercial actuator (RMD-L-7015 with MC200 driver) tested as a black box over CAN. It is not a formal safety analysis or a claim of IEC compliance. Limits come from the datasheet in `data_sheets/`; `TBD` values are unresolved. The firmware-track log is archived in `archive/firmware_hazards.md`.

| ID | Hazardous situation / cause | Potential effect | Initial controls and verification direction | Related requirements |
|---|---|---|---|---|
| HAZ-001 | Actuator moves unexpectedly at power-up, after a fault, or on a stale or corrupted command. | Injury or damage from a moving shaft (max instant torque 3.8 N·m). | Clamp the actuator, keep hands clear, start with low torque and speed limits, keep a reachable power switch. | DUT-COM-002, DUT-COM-003, DUT-SAF-001, DUT-SAF-003 |
| HAZ-002 | Inrush current at connection overloads the supply (observed: an unlimited supply collapsed to about 2 V). | Supply shutdown or damage, undefined driver behaviour, heat. | Use a current-limited supply or precharge with bypass; fuse the supply line; never hot-plug. | BEN-PWR-001, BEN-PWR-002 |
| HAZ-003 | Regenerative energy during deceleration raises the supply voltage; a supply without sink capability cannot absorb it. | Overvoltage above the 24 V rating; driver or supply damage. | Avoid hard braking; keep supply below rating with margin; plan a clamp or brake resistor if fast deceleration is tested. | BEN-PWR-002 |
| HAZ-004 | Wrong polarity, loose wire, or short in the supply or motor wiring. | Driver damage, heat, fire. | Check polarity and continuity with power off; fuse the supply; inspect connectors. | BEN-PWR-002 |
| HAZ-005 | Malformed, out-of-range, or stale CAN commands are accepted, or timeout behaviour is undefined. | Unintended motion or torque. | Characterize behaviour with fault injection at low torque; record undocumented behaviour as a finding. | DUT-COM-002, DUT-COM-003 |
| HAZ-006 | Overcurrent (15 A instant, 8 A normal for the driver) or overtemperature (80 °C working range, 120 °C demagnetization). | Driver or motor damage. | Limit commanded current; monitor temperature in the telemetry; stop tests on rising temperature. | DUT-CTL-001, DUT-SAF-002 |
| HAZ-007 | Undervoltage below 12 V (brownout) causes resets or erratic behaviour. | Loss of control or unexpected restart. | Vary supply downward only under current limit; observe and record reaction. | DUT-SAF-002 |
| HAZ-008 | Mechanical pinch or entanglement at the output shaft or mounting. | Injury. | Mount rigidly, guard the shaft, remove loose items. | Bench procedure required |

## Open actions

1. Fill in the `TBD` values in the requirements from the protocol manual (`data_sheets/rmd_l7015/`) and the bench measurements (`measurements/`, `docs/figures/`).
2. Decide the supply approach (current-limited module or precharge) and record its limits.
3. Document the CAN connector pinout (the link works at 1 Mbit/s with the PEAK adapter).
