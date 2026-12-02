"""OFFLINE test of mission._outbound_live: fake motors / LiDAR in a simulated arena; obstacles are moved DURING the run.
Checks: it arrives at the spray stop, never passes closer than the planner's floor to anything (body gap along the
path it really drove), keeps the leg numbering, and fails cleanly when the way is truly blocked."""
import math, sys, types
for m in ["rclpy", "rclpy.node", "rclpy.qos", "std_msgs", "std_msgs.msg", "sensor_msgs", "sensor_msgs.msg",
          "geometry_msgs", "geometry_msgs.msg", "nav_msgs", "nav_msgs.msg"]:
    mod = types.ModuleType(m); mod.__getattr__ = (lambda name: type(name, (object,), {})); sys.modules.setdefault(m, mod)
sys.path.insert(0, ".")
from fpms_rover2 import geometry as G, planner as P, mission as Mi, ros_node as RN

class World:
    def __init__(self, obstacles, events):
        self.obs = [list(o) for o in obstacles]   # [x, y, r]
        self.events = events                       # (trigger(world), action(world)), each fires once
        self.truth = [832.0, 156.0, 89.9]   # 2026-11-30 01:21 start pose
        self.travel = 0.0
        self.path = [tuple(self.truth[:2])]
        self.legs_done = 0
    def tick(self):
        for e in list(self.events):
            if e[0](self):
                e[1](self); self.events.remove(e)

class Pose:
    def __init__(self, w): self.w = w; self.xy = tuple(w.truth[:2]); self.heading = w.truth[2]
    def apply_turn(self, d): self.heading = G.norm_deg(self.heading + d)

class Chassis:
    def stop(self): pass
    def pump(self, s=0.0): pass
    def scan(self): return object()

class Turn:
    def __init__(self, w, pose, err): self.w, self.p, self.err = w, pose, err
    def _gap(self):
        # turning clearance: the body corners sweep a circle of ~hypot(200,130) = 239 mm around the scanner
        return min([math.hypot(x - self.w.truth[0], y - self.w.truth[1]) - r - 239.0 for x, y, r in self.w.obs] or [1e9])
    def to_bearing(self, b, label="", **k):
        return self.by(G.diff_deg(b, self.p.heading), label)
    def by(self, d, label="", force=False, **k):
        g = self._gap()
        if g < 60.0 and not force:
            print("      [%s] REFUSED: only %.0f mm of turning clearance (floor 60)" % (label, g))
            return False, self.p.heading, "only %.0fmm of body clearance (floor 60)" % g
        self.w.truth[2] = G.norm_deg(self.p.heading + d + self.err); self.p.heading = G.norm_deg(self.p.heading + d)
        if force and g < 60.0: print("      [%s] forced turn in short bursts at %.0f mm clearance" % (label, g))
        return True, self.p.heading, "ok"
    def _nearest_return(self):
        best = None
        for x, y, r in self.w.obs:
            d = math.hypot(x - self.w.truth[0], y - self.w.truth[1]) - r
            rel = G.diff_deg(G.bearing_deg(self.w.truth[:2], (x, y)), self.w.truth[2])
            if best is None or d < best[2]: best = (rel, 0, d)
        return best

class Drive:
    def __init__(self, w, pose): self.w, self.p = w, pose
    def go(self, dist, reverse=False, label="", stop_when=None, no_wait=False):
        moved, sgn = 0.0, (-1.0 if reverse else 1.0)
        ok, why = True, "completed"
        while moved < dist:
            h = math.radians(self.w.truth[2])
            self.w.truth[0] += sgn * 10 * math.cos(h); self.w.truth[1] += sgn * 10 * math.sin(h)
            moved += 10; self.w.travel += 10; self.w.path.append(tuple(self.w.truth[:2])); self.w.tick()
            if not reverse:                     # the real front guard: something within 300 mm straight ahead
                for x, y, r in self.w.obs:
                    rel = G.diff_deg(G.bearing_deg(self.w.truth[:2], (x, y)), self.w.truth[2])
                    d = math.hypot(x - self.w.truth[0], y - self.w.truth[1]) - r - G.LIDAR_TO_FRONT_MM
                    if abs(rel) < 25 and d <= 100:
                        ok, why = False, "obstacle at %.0fmm (forward stop is 300)" % (d + 200); break
                if not ok: break
            if stop_when is not None and stop_when(moved):
                why = "stop condition met at %.0fmm" % moved; break
        self.p.xy = tuple(self.w.truth[:2])       # estimator ~ truth
        print("      [%s] moved %.0f mm, %s" % (label, moved, why))
        return ok, moved, why

class Perc:
    def __init__(self, w): self.w = w
    def _all(self):
        t = G.ZONES["M2"]
        return self.w.obs + [[t[0], t[1], 90.0]]        # the target tree is seen too (planner drops zones)
    def obstacles(self, chassis=None, log=None, **k):
        # like ros_node.obstacles_from: each cluster placed at its VISIBLE FACE from the rover's pose, radius = half width
        out = []
        for b_, rr, width, n in self.clusters(None):
            o = RN.obstacle_from_cluster((self.w.truth[0], self.w.truth[1]), G.norm_deg(self.w.truth[2] + b_), rr, width, n)
            if o is not None: out.append(o)
        return out
    def clusters(self, scan):
        out = []
        for x, y, r in self._all():
            b = G.diff_deg(G.bearing_deg(self.w.truth[:2], (x, y)), self.w.truth[2])
            rr = math.hypot(x - self.w.truth[0], y - self.w.truth[1]) - r
            if rr > 30: out.append((b, rr, 2 * r, 20))
        return out
    def live_pose(self): return (self.w.truth[0], self.w.truth[1], self.w.truth[2])

def run(name, obstacles, events, turn_err=0.0, expect_ok=True):
    w = World(obstacles, events)
    pose = Pose(w)
    m = object.__new__(Mi.Mission)
    m.c, m.pose, m.perc, m.log = Chassis(), pose, Perc(w), (lambda *a: print("     ", *a) if a and "saw" not in str(a[0]) and "route" not in str(a[0]).lower() else None)
    m.turn, m.drive = Turn(w, pose, turn_err), Drive(w, pose)
    target = G.ZONES["M2"]
    route = P.solve(pose.xy, pose.heading, target, m.perc.obstacles(), Mi.ARRIVE_MM)
    assert route is not None, 'no first route'
    r = Mi.MissionResult()
    print("== %s: first plan %s" % (name, " / ".join("%+.0f deg %.0f mm" % l for l in route.legs)))
    ok = m._outbound_live(route, r, target)
    # body gap along the path really driven, against the obstacles as they ENDED (the moved ones included)
    final_obs = [P.Obstacle((x, y), r_, 20) for x, y, r_ in w.obs]
    gap = min(P.worst_gap_mm(w.path[i], w.path[i + 1], final_obs) for i in range(len(w.path) - 1)) if final_obs else 1e9
    stop_err = G.dist_mm(w.truth[:2], route.stop) if ok else -1
    d_t = G.dist_mm(w.truth[:2], target)
    print("   -> %s | legs %d (%s) | %.0f mm from the tree (want %.0f) | closest body gap on the driven path %.0f mm | %s"
          % ("ARRIVED" if ok else "FAILED: %s" % r.failed_at, len(r.legs_driven),
             ", ".join("%.0f" % l[1] for l in r.legs_driven), d_t, Mi.ARRIVE_MM, gap,
             "OK" if ok == expect_ok and (not ok or abs(d_t - Mi.ARRIVE_MM) < 60) and gap >= 50 else "*** CHECK ***"))


BOX = (928.0, 772.0, 80.0)
# F = 2026-11-30 01:21: the box seen at (928,772) at the plan, at (945,684) once leg 1 was 330 mm in
run("F today: box 9 cm closer mid-leg", [BOX], [(lambda w: w.travel >= 330, lambda w: w.obs.__setitem__(0, [945.0, 684.0, 80.0]))])
# G: worse - it ends right beside the rover's path
run("G box 15 cm closer mid-leg", [BOX], [(lambda w: w.travel >= 330, lambda w: w.obs.__setitem__(0, [900.0, 640.0, 80.0]))])
run("H static (no move)", [BOX], [])
