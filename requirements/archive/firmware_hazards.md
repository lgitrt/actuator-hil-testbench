# Preliminary hazard log

This is a first-pass engineering hazard log for a bench prototype, not a formal safety analysis or a claim of IEC compliance. It does not replace a project-specific hazard analysis, electrical review, risk assessment, or validated operating limits. The requirements linked below are drafts; `TBD` values are unresolved.

| ID | Hazardous situation / cause | Potential effect | Initial controls and verification direction | Related requirements |
|---|---|---|---|---|
| HAZ-001 | Motor torque is produced unexpectedly at startup, after reset, or following an invalid/stale command. | Injury, entanglement, or damage to the motor, fixture, or connected mechanism. | Keep gate outputs inactive at startup; require an explicit valid enable sequence; latch faults; secure and guard the motor; verify gate-off behavior before energizing. | FW-SAF-001, FW-SAF-007, FW-SAF-008 |
| HAZ-002 | Phase overcurrent caused by a short, bad current measurement, wrong control parameters, or controller fault. | Power-stage, motor, wiring, or supply damage; heat or fire. | Use a current-limited supply and suitable fuse/current limits; validate sensing and independent hardware protection; measure detection-to-gate-off latency under controlled fault injection. | FW-SAF-002, FW-SAF-006 |
| HAZ-003 | DC bus overvoltage from supply transients or regenerative energy. | Capacitor or power-stage damage, thermal event, or electric shock hazard. | Confirm component ratings and energy paths; use appropriately rated instrumentation and protection; test bounded voltage faults with hardware disconnected where practical. | FW-SAF-003 |
| HAZ-004 | DC bus undervoltage causes controller reset, erratic switching, or loss of torque control. | Unexpected torque or loss of control; possible hardware stress. | Define behavior during brownout/reset and verify gate outputs remain inactive through reset; inject voltage dips in simulation before controlled bench tests. | FW-SAF-004, FW-SAF-006 |
| HAZ-005 | Encoder/position updates stop, become invalid, or are misaligned. | Loss of commutation/synchronization and uncontrolled or excessive current. | Validate sensor plausibility and timeout handling; begin with low-energy tests; inject dropout in simulation and verify the safe-state transition. | FW-SAF-005 |
| HAZ-006 | Control loop hangs or watchdog/reset behavior fails to disable the gate drive. | Sustained unintended switching and possible thermal or mechanical damage. | Verify watchdog configuration and hardware reset defaults; use a logic analyzer/oscilloscope on gate-control signals during a controlled watchdog test. | FW-SAF-001, FW-SAF-006 |
| HAZ-007 | Malformed, out-of-range, corrupted, repeated, or stale communication command is accepted. | Unintended torque, invalid setpoint, or failure to enter a safe state. | Validate frame length, range, counter/checksum, timeout, and fault reporting; begin with UART/CAN disconnected from an enabled power stage. | FW-COM-001, FW-SAF-007, FW-SAF-008 |
| HAZ-008 | Rotating motor or attached part is loose, unbalanced, or unguarded during bench testing. | Impact, entanglement, or injury from a moving part. | Secure the motor, remove propellers, use a physical guard and clear exclusion area, keep a reachable power disconnect, and use conservative current/speed limits. This mechanical hazard is not yet covered by a firmware requirement. | Bench procedure required |

## Safe-state interpretation for this prototype

The draft firmware safe state means commanding all six gate-drive outputs inactive and latching the fault until an explicit reset is accepted. The reset/enable sequence still needs a detailed state-machine requirement. Gate-off is not equivalent to a stopped rotor: the motor can coast, and the DC link can retain energy. Safe test setup, mechanical restraint, power isolation, and appropriate discharge procedures remain necessary.

## Open actions

1. Confirm the exact board revision, gate-driver behavior, current-sense topology, encoder wiring, and motor limits from the hardware documentation and inspection.
2. Set each `TBD` threshold, timing, and test condition from rated component limits and a documented risk analysis; do not infer values from the dummy tests.
3. Add hazards for any newly identified use case, including the actual drone integration context, only after that context and applicable regulations are established.