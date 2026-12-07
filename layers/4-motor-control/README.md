| [Mission loop](../1-mission-loop/) | [Water refill](../2-water-refill/) | [Navigation](../3-navigation/) | **▸ Motor control** | [Cortex & communication](../5-cortex-communication/) |
|---|---|---|---|---|

# Layer 4 · Motor control

Both rovers are **skid-steer on four rubber wheels**: they turn by driving the left and right sides at different
speeds, and they can't move sideways. This layer turns "turn 33° left" or "drive 322 mm" into wheel commands, then
checks with the gyro and LiDAR that the rover really did it.

```mermaid
flowchart LR
    M["Mission<br/>turn / move"] --> MC["Motion code<br/>(gyro-stopped turns,<br/>heading-held drives)"]
    MC --> B["Motor bridge<br/>(arm gate, deadman,<br/>e-stop latch)"]
    B --> Board["STM32 motor board"]
    Board --> W["4 wheels"]
    Board -->|"gyro + encoders"| MC
```

## Rover 2

- [`bridge/fpms_stm32_bridge.py`](../../software/rover2/bridge/fpms_stm32_bridge.py): the only program that writes to
  the STM32 motor board. It takes three kinds of command: left/right duty (`/cmd_duty`), a spin the board controls
  itself (`/fpms/spin`), and an arc (`/fpms/arc`).
- **Safety at the bridge, whatever the mission code does:**
  - The bridge **boots disarmed** and ignores motion until a mission arms it.
  - An **e-stop latch**.
  - A **0.7 s deadman:** if commands stop arriving, the wheels are zeroed. This covers duty, spin and arc commands.
  - Out-of-range speeds are refused.
- [`motion.py`](../../software/rover2/m2-flawless/fpms_rover2/fpms_rover2/motion.py):
  - **Turns:** the board spins the rover and the code stops it on the **gyro**, using a learned gyro scale and coast.
    The turn is then measured standing still with the LiDAR.
  - **Straight moves:** the gyro holds the heading, and the rover stops early by a learned coast distance so it
    finishes on target. Forward and reverse are learned separately.
  - The learned values are saved between runs, so the rover keeps adapting to its battery and floor.
- [`learned.py`](../../software/rover2/m2-flawless/fpms_rover2/fpms_rover2/learned.py): the bounds every learned
  value must stay inside.

## Rover 1

- [`drive_node.py`](../../software/rover1/ros2_ws/src/fpms_rover1/fpms_rover1/drive_node.py): closed-loop motion.
  Every constant in it was **measured**, not assumed: 36.3 encoder counts per mm, which way the encoders count, and
  where the motors stop moving (stiction).
- [`m3_pursuit.py`](../../software/rover1/ros2_ws/src/fpms_rover1/scripts/m3_pursuit.py) sends velocity commands
  (`/cmd_vel`) to the Yahboom X1 driver, which drives the motors.
- [`odom_node.py`](../../software/rover1/ros2_ws/src/fpms_rover1/fpms_rover1/odom_node.py): odometry from the
  encoder counts. It no longer trusts the board's own speed report, which was measured wrong.
- [`yahboom_node.py`](../../software/rover1/ros2_ws/src/fpms_rover1/fpms_rover1/yahboom_node.py): the board's
  sensors as ROS topics. It is **read only by construction**: it contains no motor command at all.
- [`stop.py`](../../software/rover1/ros2_ws/src/fpms_rover1/scripts/stop.py): the hard stop. It floods zero velocity
  for 2 s at 50 Hz and ends any running pursuit, so nothing can command the wheels again. The X1 driver also has its
  own 0.6 s command watchdog.

## Cortex

Cortex never drives the wheels. It starts and stops missions (see [Mission loop](../1-mission-loop/)). The STOP button
reaches the motors through each rover's own stop path.
