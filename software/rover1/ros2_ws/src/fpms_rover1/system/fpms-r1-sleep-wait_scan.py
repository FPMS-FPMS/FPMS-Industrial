#!/usr/bin/env python3
"""fpms-r1-sleep helper (2026-12-04, from WORKING R2's fpms-sleep wait_scan.py): wait for the first /scan with >= 300
usable beams that ARRIVES after argv[1] (epoch s). Prints the arrival time (epoch s). Run under `timeout N`
(exit 124 = no fresh scan in time)."""
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

T0 = float(sys.argv[1]) if len(sys.argv) > 1 else time.time()
rclpy.init()
node = rclpy.create_node("fpms_r1_sleep_wait_scan")
done = []


def cb(m):
    if not done and time.time() >= T0 and sum(1 for r in m.ranges if r > 0.05) >= 300:
        done.append(time.time())


node.create_subscription(LaserScan, "/scan", cb, qos_profile_sensor_data)
while not done:
    rclpy.spin_once(node, timeout_sec=0.1)
print("%.3f" % done[0], flush=True)
sys.exit(0)
