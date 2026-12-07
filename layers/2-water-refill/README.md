| [Mission loop](../1-mission-loop/) | **▸ Water refill** | [Navigation](../3-navigation/) | [Motor control](../4-motor-control/) | [Cortex & communication](../5-cortex-communication/) |
|---|---|---|---|---|

# Layer 2 · Water refill

Each rover carries a small water tank, a pump and a spray nozzle. A **spray** is a timed pump pulse at the plant.
A **refill** is a short mission:
1. Drive to the water station.
2. Lower the arm into the water and pump the tank full.
3. Back out and return to HOME.

```mermaid
flowchart LR
    H["HOME"] --> T["Turn toward<br/>the water"]
    T --> F["Drive to the<br/>saved water spot"]
    F --> A["Arm down<br/>into the water"]
    A --> P["Pump in"]
    P --> B["Arm up,<br/>back out"]
    B --> Face["Face forward"]
    Face --> H2["Back onto HOME"]
```

## Rover 2

- [`water/waterd.py`](../../software/rover2/water/waterd.py): the water service, the only program that talks to the
  ESP32-S3 water board.
  - Missions ask it over local HTTP to spray for a given time, report status or stop.
  - If the board reports a fault (a sensor stuck or reading zero), waterd turns it into a **rover stop**. The board can
    switch off its own pump, but only waterd can reach the wheels.
- [`water_refill.py`](../../software/rover2/fpms_rover2/scripts/water_refill.py): the refill mission (launcher
  [`bin/run-refill`](../../software/rover2/bin/run-refill)).
  - `--set-spot`, run once at the water, saves the rover's live position there.
  - Each refill then steers to that spot on the live position, within 40 mm, with up to 2 corrections. After filling,
    it drives back onto HOME the same way.
  - If no spot is saved or there is no position fix, it falls back to a fixed turn and forward distance.
- **The water level is counted, not measured.** On Rover 2 a running pump depresses the tank sensor reading, and a dry
  tank can read full. The comments in `water_refill.py` record how this was measured. Cortex therefore counts sprays
  (3 per tank) and passes the amount to the refill.

## Rover 1

- [`water_refill_r1.py`](../../software/rover1/ros2_ws/src/fpms_rover1/scripts/water_refill_r1.py): Rover 2's
  refill sequence, mirrored.
  - The water is on Rover 1's right, so it turns 90° right instead of left.
  - The arm is servo S1 on Rover 1's motor board.
- [`refill_perfect/`](../../software/rover1/ros2_ws/src/fpms_rover1/refill_perfect/): the measured bowl approach
  (drive to the bowl, checked turn, back out), with the numbers from the run that got it right.
- **Rover 1's water is counted too.** Its tank sensor gives no usable reading.
  - Every confirmed spray adds one.
  - After 2 sprays Cortex runs the refill by itself, when AUTO is on and nothing else is running.
  - A failed refill is retried after 3 minutes, at most 3 times in a row.

## Cortex

- [`panel_mission.py`](../../software/cortex/backend/panel_mission.py):
  - Holds Rover 2's spray count.
  - Starts refills from the REFILL button.
  - Marks a refill started from the button as manual, and tells an automatic refill how much water the counted sprays
    used.
- [`panel_map.py`](../../software/cortex/backend/panel_map.py): Rover 1's spray count and its automatic refill.
