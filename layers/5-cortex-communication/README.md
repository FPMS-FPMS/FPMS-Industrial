| [Mission loop](../1-mission-loop/) | [Water refill](../2-water-refill/) | [Navigation](../3-navigation/) | [Motor control](../4-motor-control/) | **▸ Cortex & communication** |
|---|---|---|---|---|

# Layer 5 · Cortex & communication

**Cortex** is the ground station: one app on the hub computer that receives the zone alerts, decides which rover goes,
starts and stops missions, and shows everything live. This layer also covers how the devices talk: the FPMS_Net
Wi-Fi network, ESP-NOW alerts, ROS 2, and ssh.

```mermaid
flowchart LR
    Z["Zone sensor nodes<br/>ESP32-S3 + BME690"] -->|"UDP JSON, FPMS_Net"| C["Cortex on the hub"]
    Z -->|"ESP-NOW, once per alert"| E["R1ESP<br/>(ESP32-S3 on Rover 1)"]
    E -->|"/fpms/alert"| R1["Rover 1<br/>ROS 2 domain 21"]
    C -->|"ssh: start / stop missions"| R1
    C -->|"ssh: start / stop missions"| R2["Rover 2<br/>ROS 2 domain 20"]
    R1 -->|"rosbridge: pose, scans"| C
    R2 -->|"rosbridge: pose, scans"| C
    C -->|"web UI"| U["Operator"]
```

## Cortex

- [`cortex_core.py`](../../software/cortex/backend/cortex_core.py): the backend, a local HTTP + Server-Sent Events
  server using only Python's standard library.
  - Telemetry is sampled on one background thread at a fixed cadence, and requests only serve the latest snapshot.
    This keeps it light enough to run beside ROS on the hub.
  - Each feature is a panel: a `panel_*.py` backend with a matching `panel_*.js` in [`web/`](../../software/cortex/web/).
- The panels that run the fleet:

  | Panel | What it does |
  |---|---|
  | [`panel_zones.py`](../../software/cortex/backend/panel_zones.py) | the zone sensor nodes and their alerts |
  | [`panel_map.py`](../../software/cortex/backend/panel_map.py) | arena map, Rover 1 dispatch and timers, zone 1 hand-over |
  | [`panel_mission.py`](../../software/cortex/backend/panel_mission.py) | Rover 2 missions: start, STOP, logs, spray count, sensor timers |
  | [`panel_rover.py`](../../software/cortex/backend/panel_rover.py) | Rover 2 live view: reachability, camera, water telemetry |
  | [`panel_lidar.py`](../../software/cortex/backend/panel_lidar.py) | live LiDAR view |

- [`hub/bin/rover`](../../software/hub/bin/rover): the `rover1` / `rover2` commands.
  - Missions, STOP, the tank and the sensor switches go **through Cortex**, the same as its buttons, so they share the
    same logs, water count and cooldowns.
  - Checks and fixes go to the rover over ssh.

## How the devices talk

| Link | Used for |
|---|---|
| **FPMS_Net** (Wi-Fi access point hosted by the hub, 2.4 GHz) | everything between the hub and the rovers |
| **UDP datagrams** to the hub | zone sensor nodes report every 3 s while in alert and every 20 s otherwise ([`panel_zones.py`](../../software/cortex/backend/panel_zones.py)) |
| **ESP-NOW** | the same sensor node tells Rover 1 directly, once per alert, through R1ESP. [`esp_alert_node.py`](../../software/rover1/ros2_ws/src/fpms_rover1/system/r1esp/esp_alert_node.py) publishes it as `/fpms/alert` |
| **ssh** | Cortex starts and stops missions on the rovers. Rover 2's missions share one multiplexed connection |
| **rosbridge** (WebSocket, port 9090) | Cortex reads each rover's pose and scans for the live map |
| **ROS 2 Humble** | inside each rover. **Rover 1 = domain 21, Rover 2 = domain 20**, so the two rovers' topics can never cross. Both use a UDP-only DDS profile |
| **chrony** ([config](../../software/hub/etc-chrony/fpms-net-server.conf)) | the hub is the time server for FPMS_Net, so rover logs and hub logs line up |

Rover 1 also runs Wi-Fi watchdogs that bring it back to FPMS_Net after a dropout:
[`fpms-wifi-gwwatch`](../../software/rover1/ros2_ws/src/fpms_rover1/system/fpms-wifi-gwwatch) and
[`fpms-wifi-prefer`](../../software/rover1/ros2_ws/src/fpms_rover1/system/fpms-wifi-prefer).

## Hub files

- [`hub/bin/`](../../software/hub/bin/): Cortex launchers and the `rover` command.
- [`hub/lib-fpms/`](../../software/hub/lib-fpms/): shared hub libraries.
- [`hub/systemd-user/fpms-cortex-backend.service`](../../software/hub/systemd-user/fpms-cortex-backend.service): runs
  Cortex as a service.
