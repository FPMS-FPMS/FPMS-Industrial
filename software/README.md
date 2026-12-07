| [Mission loop](../layers/1-mission-loop/) | [Water refill](../layers/2-water-refill/) | [Navigation](../layers/3-navigation/) | [Motor control](../layers/4-motor-control/) | [Cortex & communication](../layers/5-cortex-communication/) |
|---|---|---|---|---|

# FPMS software

The competition code of both rovers, the Cortex ground station and the hub, copied from the machines they run on
(2026-12-07). The layer pages above explain how the pieces fit together.

| Folder | What | Version |
|---|---|---|
| [`rover1/ros2_ws/src/fpms_rover1/`](rover1/ros2_ws/src/fpms_rover1/) | Rover 1: missions, pose, planner, refill, drivers, services | tag `R1-SAVE-20261207` (15e3220) |
| [`rover2/m2-flawless/fpms_rover2/`](rover2/m2-flawless/fpms_rover2/) | Rover 2: the missions (M1, M2) and their motion, perception and planning package | tag `R2-LASTNIGHT-PERFECT-20261207` (00baddd) |
| [`rover2/fpms_rover2/`](rover2/fpms_rover2/) | Rover 2: always-on services (pose, water level, self-heal) and the refill | live copy, 2026-12-07 |
| [`rover2/bin/`](rover2/bin/) | Rover 2 launchers that Cortex runs (`run-m2step`, `run-m1`, `run-refill`) | live copy, 2026-12-07 |
| [`rover2/water/`](rover2/water/), [`rover2/bridge/`](rover2/bridge/) | Rover 2 water service and STM32 motor bridge | live copy, 2026-12-07 |
| [`cortex/`](cortex/) | Cortex ground station: backend panels, web UI, tools | live copy from the hub, 2026-12-07 |
| [`hub/`](hub/) | Hub launchers, the `rover1` / `rover2` command, shared libraries, the time-server config | live copy from the hub, 2026-12-07 |

**Left out on purpose:**
- Rover 1's recorded voice clips and reference photos (media, not code).
- Cortex panels that are switched off, and backup copies of files.
- Anything holding passwords, keys or tokens. Those stay on the machines.
- Personal contact details. Rover 1's package metadata lists the project's public contact address.

The `rover1/cortex`, `rover1/groundstation`, `rover1/deploy` and `rover1/rover` folders are the older (September-November)
ground-station and service files. The live Cortex is in [`cortex/`](cortex/).
