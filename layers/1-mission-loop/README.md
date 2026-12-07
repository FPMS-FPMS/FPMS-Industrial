| **▸ Mission loop** | [Water refill](../2-water-refill/) | [Navigation](../3-navigation/) | [Motor control](../4-motor-control/) | [Cortex & communication](../5-cortex-communication/) |
|---|---|---|---|---|

# Layer 1 · Mission loop

A mission is one full cycle: **sense → decide → drive → spray → return**. A zone sensor alert (or a button in
Cortex) starts it, Cortex chooses the rover, and the rover drives to the plant, sprays, and comes back to HOME,
ready for the next one. Every mission runs as **one process from start to finish**, so no state from one run can
leak into the next.

```mermaid
flowchart LR
    S["Zone sensor alert<br/>or Cortex button"] --> C["Cortex<br/>picks the rover,<br/>checks the timers"]
    C -->|"ssh: m3-go"| R1["Rover 1<br/>warm mission"]
    C -->|"ssh: run-m2step / run-m1"| R2["Rover 2<br/>warm mission"]
    R1 --> P["Plan a route<br/>around obstacles"]
    R2 --> P
    P --> D["Drive and dock<br/>at the plant"]
    D --> W["Spray"]
    W --> H["Return to HOME"]
    H --> L["Log + spray count<br/>back in Cortex"]
```

## The missions

| Mission | Goes to | Rover | Started by |
|---|---|---|---|
| **M1** | the zone 1 plant | Rover 1. Cortex can hand zone 1 to Rover 2 | zone 1 sensor or button |
| **M2** | the zone 2 plant | Rover 2 | zone 2 sensor or button |
| **M3** | the zone 3 plant | Rover 1 | zone 3 sensor or button |
| **Refill** | the water station | each rover | button (see [Water refill](../2-water-refill/)) |

## Warm start: the rover is ready before the alert

Starting ROS, loading the code and reading the first LiDAR scans takes seconds. Both rovers therefore keep a
**warm mission process** running: ROS node up, pose and scans already flowing, waiting for the start. When Cortex
starts a mission, a small client hands the mission's arguments to the warm process, which starts driving at once.
After the run the process exits and systemd starts a fresh one.

If no warm process is ready, the client exits with code 99 and the launcher runs the same mission **cold**, with the
same arguments. A mission is never lost because the warm path wasn't available.

## Rover 1

- [`system/m3-go`](../../software/rover1/ros2_ws/src/fpms_rover1/system/m3-go): the launcher Cortex runs over ssh. It
  wakes the rover from sleep if needed, then calls [`m3_warm_go.py`](../../software/rover1/ros2_ws/src/fpms_rover1/scripts/m3_warm_go.py).
- [`m3_pursuit_warm.py`](../../software/rover1/ros2_ws/src/fpms_rover1/scripts/m3_pursuit_warm.py) +
  [`fpms-m3-warm.service`](../../software/rover1/ros2_ws/src/fpms_rover1/system/fpms-m3-warm.service): the warm
  mission. It builds the pursuit node, keeps it fed, and waits on a Unix socket.
- [`m3_pursuit.py`](../../software/rover1/ros2_ws/src/fpms_rover1/scripts/m3_pursuit.py): the mission itself, for
  M1 and M3. It plans the route, drives it in **one fluid motion** (pure pursuit, steered by the fused LiDAR + IMU
  pose), sprays, and drives back to HOME. If the front guard stops it within 450 mm of M1, it sprays anyway.
- [`safety.py`](../../software/rover1/ros2_ws/src/fpms_rover1/scripts/safety.py): checks the plan before the
  wheels move, for example wrong zone and off the mat. Each check exists because the rover once did the thing it
  prevents.

## Rover 2

- [`bin/run-m2step`](../../software/rover2/bin/run-m2step) (M2) and [`bin/run-m1`](../../software/rover2/bin/run-m1)
  (M1): the launchers Cortex runs over ssh. They set the mission's numbers, for example the 390 mm stand-off from the
  plant and the 1.5 s spray.
- [`m2_warm_client.py`](../../software/rover2/m2-flawless/fpms_rover2/scripts/m2_warm_client.py) → warm
  [`m2_run.py`](../../software/rover2/m2-flawless/fpms_rover2/scripts/m2_run.py) →
  [`run_mission.py`](../../software/rover2/m2-flawless/fpms_rover2/run_mission.py) →
  [`mission.py`](../../software/rover2/m2-flawless/fpms_rover2/fpms_rover2/mission.py): M2 runs in four steps:
  1. Plan a two-leg route around the obstacle in front of HOME.
  2. Drive each leg with the LiDAR watching live.
  3. Confirm the plant with the LiDAR and the camera.
  4. Spray, then drive back to HOME and face forward.
- [`m1_simple.py`](../../software/rover2/m2-flawless/fpms_rover2/scripts/m1_simple.py): Rover 2's M1. It plans an
  A* route, closes in on the plant with the LiDAR, sprays, and reverses back to its start.
- [`narrate.py`](../../software/rover2/fpms_rover2/scripts/narrate.py): turns the mission log into short spoken
  sentences ("Turning left 33 degrees...") for the Cortex mission window.

On 2026-12-07 this exact Rover 2 code ran M2 six times. It sprayed on every run and ended on HOME on five of them.

## Cortex

- [`panel_map.py`](../../software/cortex/backend/panel_map.py) dispatches Rover 1:
  - While a zone's alert stays on, Rover 1 is sent again every 5 minutes.
  - A sensor-started M1 waits at least 10 minutes after the last one.
  - Zone 1 can be handed to Rover 2.
- [`panel_mission.py`](../../software/cortex/backend/panel_mission.py) runs Rover 2:
  - A sensor-started M1 or M2 waits 10 minutes after the last one, and each has a RESET TIMER button.
  - A button start never waits.
  - Every run's output is streamed live and saved to a log file.
- **STOP:** Cortex first marks the stop on the rover, then sends SIGTERM. Rover 2's mission scripts turn SIGTERM into
  the same path as Ctrl-C, so their `finally` block stops the motors.
  Rover 1's [`stop.py`](../../software/rover1/ros2_ws/src/fpms_rover1/scripts/stop.py) publishes zero velocity at
  50 Hz for 2 s and ends any running pursuit.
