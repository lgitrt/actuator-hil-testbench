# Actuator HIL testbench

> **Work in progress.**

Hardware-in-the-loop (HIL) testbench for safety algorithms on an STM32. A Simulink model of a real actuator runs as generated code on one STM32 and answers on CAN like the actuator; a second STM32 runs the safety algorithms under test against it. The real actuator, an RMD-L-7015 (MC200 driver), sits on the same CAN line for characterization: its measurements parameterize the model, and the same tests can be run against the real and the emulated actuator. A PC on the bus orchestrates the tests and collects the data. The model also feeds the [rotary inverted double pendulum](https://github.com/lgitrt/RL-Rotary-Inverted-Double-Pendulum) simulation.

## Setup

```mermaid
flowchart LR
    PC["<b>PC</b><br/>pytest test runs<br/>data collection<br/>traceability matrix"]
    PCAN["PEAK PCAN-USB"]
    BUS{{"<b>CAN bus</b><br/>1 Mbit/s"}}
    PLANT["<b>STM32 #1: plant emulator</b><br/>Simulink actuator model<br/>as generated code<br/>replies like the actuator"]
    SAFE["<b>STM32 #2: device under test</b><br/>safety algorithms<br/>(position control, fault handling)"]
    ACT["<b>RMD-L-7015 actuator</b><br/>characterization:<br/>measured model parameters"]
    PSU["20 V supply"]

    PC -- USB --> PCAN
    PCAN <--> BUS
    PLANT <--> BUS
    SAFE <--> BUS
    ACT <--> BUS
    PSU -- power --> ACT

    classDef node fill:#e8f1fb,stroke:#1f5fa8,color:#111;
    class PC,PCAN,BUS,PLANT,SAFE,ACT,PSU node;
```

The SAFE node talks to the real actuator or to the plant emulator on the same bus, so one test suite can run against both and the PC logs everything.

Current bench: the actuator (clamped to the plate, free shaft) on the PEAK PCAN-USB adapter.

<img src="docs/figures/test_setup.jpeg" height="420" alt="Test setup: RMD-L-7015 actuator clamped on a plate, PEAK PCAN-USB adapter on the left">

| Part | Status |
|---|---|
| PC tools, CAN access, traceability | working |
| Requirement tests on the real actuator ([tests/hil](tests/hil)) | working, 8 of 12 requirements covered |
| Actuator characterization (friction, cogging, step responses, controller gains) | working |
| Simulink actuator model, validated against the actuator | working, gaps below |
| Reduced real-time model ([simulation/rt](simulation/rt)), single-precision C generated with MATLAB Coder | working, validated against the full model |
| STM32 project for the plant emulator (CAN node that answers like the actuator) | next |
| Safety algorithms on STM32 #2 and CI-triggered HIL runs with fault injection | next |

## Approach

1. **Requirements and evidence.** Requirements, hazards and standards notes live in [requirements/](requirements). Tests carry `@pytest.mark.req("ID")`, and [trace_matrix.py](tools/trace_matrix.py) turns the JUnit result into a requirement → test → result table with `NO TEST` gaps.
2. **Requirement tests.** [tests/hil](tests/hil) verifies the requirements on the real actuator: status reply time, invalid frames, command-stream loss, step responses (metrics in [step_metrics.py](tools/step_metrics.py)), off commands and supply window. Tests marked `hil` need `--hil`; tests that move the shaft also need `--hil-motion`, so a default run never touches the motor. Each limit is written in the requirement text and in the test, and comes from bench measurements.
3. **Safe CAN access.** [rmd_can.py](tools/rmd_can.py) implements the protocol and a read-only CLI. [rmd_session.py](tools/rmd_session.py) holds the shared safety limits and the command stream; the motor drops commands closer than 3 ms, so it sends one command per 3 ms slot. All tools are unit tested against virtual CAN buses.
4. **Characterize.** [friction_test.py](tools/friction_test.py) measures Coulomb and viscous friction from speed sweeps and the cogging torque from slow sweeps; [step_test.py](tools/step_test.py) records step responses in current, speed and position mode; [comm_loss_test.py](tools/comm_loss_test.py) checks what the motor does when commands stop.
5. **Model.** [actuator_model.slx](simulation/actuator_model.slx) is a dq-frame PMSM with the driver's cascade (current PI, speed PI, position planner and PID) and two modes like the driver's commands: current (0xA1) and position-speed (0xA4, or 0xA2 without a position command). Every parameter has a source tag in [actuator_params.m](simulation/actuator_params.m): datasheet, derived, measured, fitted or placeholder. The motor's own controller gains are read with `rmd_can.py params`.
6. **Validate.** `compare_with_hardware.m` replays each recorded step test in the model and plots both.
7. **Real time.** [simulation/rt](simulation/rt) holds a reduced model (5 kHz step, current loop as a two-state electrical model, stick-slip friction) as one plain function. `compare_with_hardware(reduced=true)` checks it against the full model (angle and speed within 1.5 % of the range, [position plot](docs/figures/compare_position_reduced.png)) and `rt_codegen` generates single-precision C for the Cortex-M4F.

## Results

Requirement tests on the real actuator (71 tests including the unit tests, all passing over repeated runs; the traceability matrix is generated with the commands under Usage). Not yet covered: BEN-PWR-001 (inspection), DUT-SAF-002 (undervoltage), DUT-SAF-003 (fault flags) and SIM-VAL-001 (model validity).

| Requirement | Check | Limit (measured) |
|---|---|---|
| DUT-COM-001 | status reply time | 10 ms (median 3 ms) |
| DUT-COM-002 | unknown commands and truncated frames | no motion |
| DUT-COM-003 | protection 200 ms / off | stops within 1 s (0.2 s) / keeps moving |
| DUT-CTL-001 | 0.4 A current step | 80 % within 30 ms (15 ms), overshoot below 25 % (5 %) |
| DUT-CTL-002 | 300 °/s speed step | settles within 1 s (0.56 s), error below 15 °/s (2 °/s) |
| DUT-CTL-003 | 45° position step | settles within 0.5 s (0.19 s), error below 0.02° (0.011°) |
| DUT-SAF-001 | shutdown / stop command | speed below 10 °/s within 200 ms (40 to 122 ms) / 600 ms (361 ms) |
| BEN-PWR-002 | supply voltage | 12 to 24 V |

Two findings from these tests: after a shutdown or stop the motor keeps reporting its last iq, so the off check uses the shaft speed; and a single speed reply is noisy by about 20 °/s, so the tests average over 0.2 s.

Friction is linear up to 2250 °/s (Coulomb 0.18 A, viscous 4.3e-5 A per °/s of telemetry iq). The cogging torque comes from three-turn sweeps at 10 and 20 °/s: 18 harmonics (multiples of the 14 pole pairs and of the 24 slots) explain the repeatable ripple down to the noise (0.12 A to 0.04 A on held-out passes), and the model reproduces the hold currents at six angles with 0.04 A rms. The one-per-electrical-turn component (h14) is not a motor property: it fell from 0.18 A to 0.018 A across a power cycle, so the sweep and the step tests must come from the same power-up.

<p>
<img src="docs/figures/friction_curve.png" width="49%" alt="Friction curve">
<img src="docs/figures/cogging.png" width="49%" alt="Cogging torque">
</p>

Hardware (black) against simulation (blue) for the same commands, [current](docs/figures/compare_current.png), [speed](docs/figures/compare_speed.png) and [position](docs/figures/compare_position.png) mode:

<p>
<img src="docs/figures/compare_current.png" width="32%" alt="Current mode">
<img src="docs/figures/compare_speed.png" width="32%" alt="Speed mode">
<img src="docs/figures/compare_position.png" width="32%" alt="Position mode">
</p>

RMS error as a fraction of the measured range, on the recordings used for tuning / on separate recordings with other amplitudes ([current](docs/figures/compare_current_validation.png), [speed](docs/figures/compare_speed_validation.png), [position](docs/figures/compare_position_validation.png)), and the noise floor, the same test run twice on the hardware:

| Mode | iq | speed | angle |
|---|---|---|---|
| current | 0.05 / 0.03 | 0.03 / 0.05 | 0.07 / 0.13 |
| speed | 0.15 / 0.12 | 0.03 / 0.03 | 0.011 / 0.007 |
| position | 0.14 / 0.13 | 0.015 / 0.017 | 0.002 / 0.002 |
| hardware vs hardware (position test) | 0.054 | 0.009 | 0.001 |

The position angle is at the noise floor, speed within about 2x of it, and iq about 3x above it. `fit_model.m` fits parameters to the recordings and scores them on the separate ones. Only the rotor inertia is fitted (Kt/J = 630 rad/s² per A, from the current-mode steps, where no loop gain is involved); the loop gains are already at their optimum, and fitting more friction parameters overfitted the validation data. A presliding (LuGre) friction model fitted the tuning data better but made the validation worse, so it was not kept.

Known gaps: the shaft in current mode settles about 2.6° short of the hardware after the larger pulse (the outcome depends on which detent it falls into); the position-hold current in the simulation shows a slow stick-slip sawtooth where the hardware has a faster, smaller ripple (the iq errors); the speed-loop gain unit is uncertain by a factor of 2 (`speed_gain_scale`) and the position integral gain by a factor of 10 (`position_ki_scale`); Kt itself is not measured, so absolute torques in N·m are uncertain.

## Usage

```powershell
python -m pip install -r requirements-dev.txt
python -m pytest -q                       # no hardware needed; hardware tests are skipped
python -m pytest --hil --hil-motion --junitxml=measurements/junit_hil.xml   # bench: also runs the tests on the real actuator
python tools/trace_matrix.py --junitxml measurements/junit_hil.xml          # requirement -> test -> result table
python tools/step_test.py all --release-brake   # bench: motor clamped, free shaft, current-limited 12-24 V supply
```

```matlab
addpath simulation
compare_with_hardware                     % writes docs/figures/compare_<mode>.png
```

Bench: PEAK PCAN-USB, 1 Mbit/s, motor ID 1. Motion tools ask for confirmation, abort on over-speed, over-current, over-temperature or a missing reply, and always shut the motor down. `--dry-run` shows the plan only.

## Layout

```text
data_sheets/    datasheet, manuals and protocol of the actuator; parked STM32 documents
docs/figures/   plots of the bench results and of the comparison
measurements/   essential raw data: friction sweeps, cogging, step responses, comm-loss traces
requirements/   requirements, hazard log, standards register
simulation/     Simulink model, parameters, comparison script
tests/          pytest tests (unit/ on virtual CAN buses, hil/ requirement tests on the real actuator)
tools/          bench tools and the traceability matrix
```

## Safety

The actuator is a commercial black box; this is a bench project, not a certified safety system. Clamp the actuator, keep hands clear, use a current-limited supply with a fuse, and never hot-plug the actuator onto a live supply (the inrush collapses an unlimited one). With the communication-loss protection off (0xB3 = 0, the factory state) the motor keeps its last command when commands stop: it ran 272° in 3 s. With 200 ms set it stops about 0.2 s after the last frame (21° at 90 °/s, [trace](measurements/comm_loss_protection_200ms.csv)), so a controller must send a command or request at least every 200 ms, and must re-reference its position afterwards because the reported angle can be shifted by a turn. IEC 61508 and IEC 61800-5 are learning references, not compliance claims ([standards](requirements/standards.md), [hazards](requirements/hazards.md)).

## Next

Build the STM32 project for the plant emulator (CubeIDE, CAN node with the actuator's protocol and the 3 ms command rule, the generated model in a fixed-rate loop and a timing measurement), then the safety algorithms on the second STM32 and CI-triggered HIL runs with fault injection.
