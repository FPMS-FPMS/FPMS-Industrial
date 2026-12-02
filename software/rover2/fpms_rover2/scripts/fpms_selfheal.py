#!/usr/bin/env python3
"""Rover 2 self-heal (operator 2026-11-11: "make sure it doesn't need you to fix, and can fix and debug errors on its
own"). Every CHECK_S it checks that DATA flows, not only that units are 'active':
  /scan_lidar      silent  > 20 s  -> restart fpms-lidar-ros   (boot trap: bridge up during a Wi-Fi flap, no scans)
  /fpms/pose/status silent > 20 s  -> restart fpms-pose
  /odom            silent  > 20 s  -> restart fpms-stm32-bridge (motor board / odometry)
  waterd :8087 not connected 60 s  -> restart fpms-waterd
  any enabled fpms-* unit 'failed' -> reset-failed + restart
Each unit is restarted at most once per GAP_S, and at most MAX_TRIES times per hour; every action and its reason goes
to the journal and /var/log/fpms-selfheal.log. Never drives, never touches pumps. FPMS_SELFHEAL_DRY=1 = report only."""
import json, os, subprocess, time, urllib.request
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
DRY = os.environ.get("FPMS_SELFHEAL_DRY") == "1"
CHECK_S, SILENT_S, WATER_S, WARMUP_S, GAP_S, MAX_TRIES = 10.0, 20.0, 60.0, 90.0, 180.0, 4
# 2026-11-13: MONOTONIC clock - the Pi has no RTC; it boots on yesterday's time and jumps ~19 h at sync, which made every
# topic look "silent for 69188 s" and skipped the warm-up (restarted the bridge + LiDAR at every boot).
LOG = "/var/log/fpms-selfheal.log"
TOPICS = {"/scan_lidar": ("fpms-lidar-ros", LaserScan, qos_profile_sensor_data),
          "/fpms/pose/status": ("fpms-pose", String, 10),
          "/odom": ("fpms-stm32-bridge", Odometry, qos_profile_sensor_data)}

def say(msg):
    line = time.strftime("%Y-%m-%d %H:%M:%S ") + ("[DRY] " if DRY else "") + msg
    print(line, flush=True)
    try:
        with open(LOG, "a") as f:
            f.write(line + "\n")
    except OSError:
        pass

hist = {}                                         # unit -> [restart times]
def restart(unit, why):
    now = time.monotonic(); h = [t for t in hist.get(unit, []) if now - t < 3600]; hist[unit] = h
    if h and now - h[-1] < GAP_S:
        return
    if len(h) >= MAX_TRIES:
        if len(h) == MAX_TRIES:
            say("GIVING UP on %s after %d restarts this hour (%s) - needs a person: journalctl -u %s" % (unit, MAX_TRIES, why, unit))
            h.append(now)
        return
    say("FIX %s: %s -> systemctl restart %s" % (unit, why, unit))
    if not DRY:
        subprocess.run(["systemctl", "reset-failed", unit], capture_output=True)
        r = subprocess.run(["systemctl", "restart", unit], capture_output=True, text=True, timeout=240)
        say("   %s restart rc=%d %s" % (unit, r.returncode, (r.stderr or "").strip()[:120]))
    h.append(now)

rclpy.init(); n = rclpy.create_node("fpms_selfheal")
last = {t: time.monotonic() for t in TOPICS}
for topic, (unit, typ, qos) in TOPICS.items():
    n.create_subscription(typ, topic, (lambda tp: (lambda m: last.__setitem__(tp, time.monotonic())))(topic), qos)
t0 = time.monotonic(); water_bad = None; nxt = 0.0
say("self-heal started: watching %s, waterd, failed fpms units" % ", ".join(TOPICS))
while rclpy.ok():
    rclpy.spin_once(n, timeout_sec=0.5)
    now = time.monotonic()
    if now < nxt:
        continue
    nxt = now + CHECK_S
    if now - t0 < WARMUP_S:
        continue
    for topic, (unit, _, _) in TOPICS.items():
        if now - last[topic] > SILENT_S:
            restart(unit, "%s silent for %.0f s" % (topic, now - last[topic]))
    try:
        ok = json.load(urllib.request.urlopen("http://127.0.0.1:8087/status", timeout=3)).get("connected")
    except Exception:
        ok = False
    water_bad = None if ok else (water_bad or now)
    if water_bad and now - water_bad > WATER_S:
        restart("fpms-waterd", "water board not connected for %.0f s" % (now - water_bad)); water_bad = now
    out = subprocess.run(["systemctl", "list-units", "fpms-*", "--state=failed", "--no-legend", "--plain"],
                         capture_output=True, text=True).stdout
    for line in out.splitlines():
        unit = line.split()[0] if line.split() else ""
        if unit.endswith(".service") and subprocess.run(["systemctl", "is-enabled", unit], capture_output=True,
                                                         text=True).stdout.strip() == "enabled":
            restart(unit.replace(".service", ""), "unit is in 'failed' state")
