# Rover 2 software

Rover 2 is an Orange Pi 5B running ROS 2 Humble (domain 20). On the rover the code lives in two folders, and this
directory mirrors both as they run on 2026-12-02:

| Folder | What runs from it |
|---|---|
| `m2-flawless/fpms_rover2/` | The missions. **M1** = `scripts/m1_simple.py`: start wherever the rover stands, A* route (`scripts/simple_planner.py`, shared with Rover 1), close in on the plant with the LiDAR, spray, reverse back to the start, square up. **M2** = `scripts/m2_run.py` (outbound `run_mission.py` -> `fpms_rover2/mission.py`, then the way home). |
| `fpms_rover2/` | The always-on services and the other jobs: live pose + saved room map (`scripts/fpms_pose.py`, `fpms_pose_core.py` - the rover places itself on its map at every boot, from any spot), water refill, square-up, camera fusion, water level, handshake, self-heal. `system/` and `systemd/` hold the service files and the STM32 motor bridge. |
| `bin/` | The launchers the dashboard calls: `run-m1`, `run-m2step`, `run-refill`, `run-square`. |

Missions are started from the Cortex ground station (`software/rover1/cortex/`, `backend/panel_mission.py`) by a button
or by a zone sensor alert. A sensor may start M1 or M2 at most once every 5 minutes per zone; a button always starts it.
