# Rover 2 software

Rover 2 is an Orange Pi running ROS 2 Humble (domain 20). On the rover the code lives in two folders, and this
directory mirrors both as they ran on 2026-12-07 (missions = tag `R2-LASTNIGHT-PERFECT-20261207`):

| Folder | What runs from it |
|---|---|
| `m2-flawless/fpms_rover2/` | **The missions.** M1 = `scripts/m1_simple.py`: start wherever the rover stands, plan an A* route, close in on the plant with the LiDAR, spray, reverse back to the start. M2 = `scripts/m2_run.py`: the outbound leg is `run_mission.py` → `fpms_rover2/mission.py`, then the way home. Both start warm (`scripts/m1_warm_client.py`, `scripts/m2_warm_client.py`). |
| `fpms_rover2/` | **The always-on services and the other jobs.** Live pose + saved room map (`scripts/fpms_pose.py`, `fpms_pose_core.py`: the rover places itself on its map at every boot, from any spot), water refill (`scripts/water_refill.py`), square-up, camera fusion, water level, self-heal. |
| `bin/` | The launchers Cortex calls: `run-m1`, `run-m2step`, `run-refill`, `run-square`. |
| `water/waterd.py` | The water service: the only program that talks to the water board. Serves spray / status / stop over local HTTP and turns a board fault into a rover stop. |
| `bridge/fpms_stm32_bridge.py` | The STM32 motor bridge: boots disarmed, e-stop latch, 0.7 s deadman. |

Missions are started from the Cortex ground station ([`../cortex/backend/panel_mission.py`](../cortex/backend/panel_mission.py))
by a button or by a zone sensor alert. A sensor may start M1 or M2 at most once every 10 minutes; a button always
starts it. See the [layer pages](../../layers/1-mission-loop/) for how it all fits together.
