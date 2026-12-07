| [Mission loop](../1-mission-loop/) | [Water refill](../2-water-refill/) | **▸ Navigation** | [Motor control](../4-motor-control/) | [Cortex & communication](../5-cortex-communication/) |
|---|---|---|---|---|

# Layer 3 · Navigation

Navigation answers three questions, in order:
1. **Where am I?** The rover's pose relative to HOME, from LiDAR, wheel odometry and the gyro.
2. **What is in the way?** Obstacles seen by the LiDAR.
3. **Which way do I go?** A short route around those obstacles, checked for safety before the wheels move.

```mermaid
flowchart LR
    L["LiDAR scans"] --> Pose["Pose<br/>(map matching)"]
    O["Wheel odometry<br/>+ gyro"] --> Pose
    L --> Obs["Obstacles<br/>(LiDAR clusters)"]
    Pose --> Plan["Route planner"]
    Obs --> Plan
    Plan --> Safe["Safety checks"]
    Safe --> Drive["Drive legs<br/>(Motor control)"]
    Drive -->|"pose updates"| Pose
```

## Where am I: pose

Both rovers **start at HOME and learn the room themselves.** Nothing assumes a particular room, so they work at a
venue they have never seen.

**Rover 2:** [`fpms_pose.py`](../../software/rover2/fpms_rover2/scripts/fpms_pose.py) +
[`fpms_pose_core.py`](../../software/rover2/fpms_rover2/scripts/fpms_pose_core.py), an always-on service.
- Resetting the pose at HOME learns a new room map.
- At every boot the rover places itself on its saved map, from any spot.
- Between LiDAR fixes it dead-reckons on odometry.
- It publishes `/fpms/pose/arena` and `/fpms/pose/status`.

**Rover 1:**
- [`fpms_pose_r1.py`](../../software/rover1/ros2_ws/src/fpms_rover1/scripts/fpms_pose_r1.py) starts at HOME, tracks
  on odometry, and corrects its position against a map it learns on HOME at every reset.
- [`lidar_localizer.py`](../../software/rover1/ros2_ws/src/fpms_rover1/scripts/lidar_localizer.py) finds the
  absolute pose from anywhere. It exists because wheel odometry once had an inverted sign, and only a sensor that reads
  the room directly can catch "confidently lost".
- [`lidar_watchdog.py`](../../software/rover1/ros2_ws/src/fpms_rover1/scripts/lidar_watchdog.py) restarts the LiDAR
  driver if scans stop arriving.

## What is in the way: obstacles

**Rover 2:** [`ros_node.py`](../../software/rover2/m2-flawless/fpms_rover2/fpms_rover2/ros_node.py) groups LiDAR
returns into clusters.
- A new cluster starts wherever the range jumps more than 140 mm.
- A cluster needs at least 4 returns.
- It counts as an obstacle only if it is seen in 3 of 5 scans.
- The rock-and-bonsai statue in front of HOME is the fixed obstacle every M2 route goes around.

**Rover 1:**
- [`d500_node.py`](../../software/rover1/ros2_ws/src/fpms_rover1/fpms_rover1/d500_node.py) reads the D500 LiDAR
  (~10 Hz, frame format verified against the live scanner).
- [`tree_detect.py`](../../software/rover1/ros2_ws/src/fpms_rover1/scripts/tree_detect.py) and
  [`maple_detect.py`](../../software/rover1/ros2_ws/src/fpms_rover1/scripts/maple_detect.py) find the plants.

## Which way: route planning

**Rover 2:** [`planner.py`](../../software/rover2/m2-flawless/fpms_rover2/fpms_rover2/planner.py) builds a fixed shape:
two turns and two straight legs, HOME → elbow → stop short of the plant.
- It searches for the one free parameter, where the elbow goes.
- It ranks routes by total length.
- [`mission.py`](../../software/rover2/m2-flawless/fpms_rover2/fpms_rover2/mission.py) drives each leg with the LiDAR
  watching live. It ends a leg early if the rest of it would pass too close to something.

**Rover 1:** [`simple_planner.py`](../../software/rover1/ros2_ws/src/fpms_rover1/scripts/simple_planner.py) is a quick
shortest-path planner around obstacles.
1. Mark obstacles on a 20 mm grid.
2. Compute every cell's distance to the nearest obstacle.
3. Run A* through cells with enough clearance.
4. Pull the path tight into a few straight legs.

[`m3_pursuit.py`](../../software/rover1/ros2_ws/src/fpms_rover1/scripts/m3_pursuit.py) then follows it with pure
pursuit.

## Safety checks

- **Rover 2:** [`safety.py`](../../software/rover2/m2-flawless/fpms_rover2/fpms_rover2/safety.py) checks body
  clearance before every turn.
- **Rover 1:** [`safety.py`](../../software/rover1/ros2_ws/src/fpms_rover1/scripts/safety.py) checks the whole plan
  first, for example wrong zone and off the mat.

## Cortex

[`panel_map.py`](../../software/cortex/backend/panel_map.py) is the arena map.
- It is the real arena, photographed from above and corrected to 1 px = 1 mm.
- The plants and the water point are fixed coordinates.
- Both rovers are drawn live from their own pose topics.
