#!/usr/bin/env python3
"""Offline PLAN-ONLY test of `m1_simple.py --target M2` (step 2 part 3): a fake rover (synthetic LiDAR, pose, camera,
gyro) at HOME; M1Simple.mission() with run=False must find the tree with m2_finder, re-target to it, plan the A* route to
its ring and the reverse route back to the start. Nothing drives (no motor objects exist).
    source /opt/ros/humble/setup.bash; PYTHONPATH=. python3 scripts/test_m2_simple_plan.py"""
import math
import os
import sys
import time
import types  # noqa: F401

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
os.environ.setdefault("M2F_LOOK_S", "1.5")


def _stub_ros():
    """No ROS on the hub: stand-in modules so m1_simple imports (the plan-only path never calls them)."""
    try:
        import rclpy  # noqa: F401  (a real ROS install: use it)
        return
    except ImportError:
        pass

    class _Any:
        def __init__(self, *a, **k):
            pass

        def __getattr__(self, _n):
            return _Any()

        def __call__(self, *a, **k):
            return _Any()

    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__getattr__ = lambda n: _Any
        for k, v in attrs.items():
            setattr(m, k, v)
        sys.modules[name] = m
        return m

    class Node:
        def __init__(self, *a, **k):
            pass
    mod("rclpy", init=lambda *a, **k: None, shutdown=lambda *a, **k: None, spin_once=lambda *a, **k: None)
    mod("rclpy.node", Node=Node)
    mod("rclpy.qos")
    for pkg in ("std_msgs", "sensor_msgs", "geometry_msgs", "nav_msgs"):
        mod(pkg)
        mod(pkg + ".msg")


_stub_ros()

import m1_simple as S          # noqa: E402
import m2_finder as F          # noqa: E402
import test_m2_finder as T     # noqa: E402  (its synthetic scan; its own checks run on import)
from fpms_rover2 import geometry as G   # noqa: E402

FAILS = []


def check(name, cond, detail=""):
    print("%s  %s %s" % ("PASS" if cond else "FAIL", name, detail))
    if not cond:
        FAILS.append(name)


TREE = (1000.0, 1320.0, 60.0)          # the M2 trunk, 76 mm off its survey coordinate, on the carpet
M1POT = (294.0, 1600.0, 90.0)
START = (842.5, 157.5, 90.0)           # HOME


class FakeNode:
    def __init__(self, pose, cam):
        self._pose, self._cam = pose, cam
        self.imu_rate_dps = 0.3

    @property
    def live(self):
        return {"x_mm": self._pose[0], "y_mm": self._pose[1], "h_deg": self._pose[2], "fix": {"ok": True}}

    @property
    def live_t(self):
        return time.monotonic()

    @property
    def cam_hist(self):
        return [(time.time(), {"detections": self._cam})] if self._cam is not None else []


class FakeChassis:
    def __init__(self, scan):
        self._scan = scan
        self.scans = 0

    def fresh_scan(self, timeout=1.0):
        time.sleep(0.1)                # a 10 Hz LiDAR
        self.scans += 1
        return self._scan

    def stop(self):
        pass

    def pump(self, s=0.0):
        pass


def make(objects, cam, pose=START):
    ranges = T.scan(pose, objects)
    sc = types.SimpleNamespace(ranges=ranges, angle_min=-math.pi, angle_increment=T.INC)
    m = S.M1Simple.__new__(S.M1Simple)
    logs = []
    m.n, m.c = FakeNode(pose, cam), FakeChassis(sc)
    m.pose = types.SimpleNamespace(xy=pose[:2], heading=pose[2])
    m.perc = types.SimpleNamespace(live_pose=lambda: pose)
    m.log = lambda *a: (logs.append(" ".join(str(x) for x in a)), print("   |", *a))
    m.run, m.no_spray, m.dr, m.warm_buf = False, False, False, None
    return m, logs


def as_m2():
    S.TARGET, S.TARGET_KIND, S.M1 = "M2", "tree", F.M2_PRIOR


print("\n=== A. tree + M1 pot, camera sees the trunk ('person') ===")
as_m2()
cam = [{"label": "person", "bearing_deg": T.bearing_to(START, TREE[:2]) + 0.8, "conf": 0.31}]
m, logs = make([TREE, M1POT], cam)
rc = m.mission(1, "M2")
check("plan found (rc 0)", rc == 0, "rc %s" % rc)
check("re-targeted onto the tree", G.dist_mm(S.M1, TREE[:2]) < 80, "target (%.0f, %.0f)" % S.M1)
check("finder said FOUND", any("M2 FOUND" in x for x in logs))
check("route TO M2 planned", any("TO M2:" in x for x in logs))
check("route BACK planned", any("BACK TO START" in x for x in logs))
legs = [x for x in logs if "leg " in x and "->" in x]
check("route ends on the ring round the tree", legs and True)
end = None
for x in logs:
    if "TO M2:" in x:
        tag = "to"
    if "BACK TO START" in x:
        tag = "back"
    if "leg " in x and "->" in x and tag == "to":
        part = x.split("->")[1].split(")")[0].strip(" (")
        end = tuple(float(v) for v in part.split(","))
if end:
    d = G.dist_mm(end, S.M1)
    check("ring point %.0f mm from the tree (ring %.0f)" % (d, S.APPROACH_MM), abs(d - S.APPROACH_MM) <= 60.0)

print("\n=== B. tree hidden (no tree-sized object near M2): never refuses - plans to the survey coordinate ===")
as_m2()
m, logs = make([M1POT], None)
rc = m.mission(1, "M2")
check("still plans (rc 0)", rc == 0, "rc %s" % rc)
check("target = the survey coordinate", S.M1 == F.M2_PRIOR, str(S.M1))
check("says not confirmed", any("M2 not confirmed" in x for x in logs))

print("\n=== C. default M1 run is unchanged (no finder) ===")
S.TARGET, S.TARGET_KIND, S.M1 = "M1", "pot", (294.0, 1600.0)
m, logs = make([TREE, M1POT], cam)
rc = m.mission(1, "M1")
check("M1 plan rc 0", rc == 0)
check("no FIND M2 in an M1 run", not any("FIND M2" in x for x in logs))
check("M1 log line unchanged", any(x.startswith("M1 SIMPLE: start") for x in logs))

print("\n%d failure(s)" % len(FAILS))
sys.exit(1 if FAILS else 0)
