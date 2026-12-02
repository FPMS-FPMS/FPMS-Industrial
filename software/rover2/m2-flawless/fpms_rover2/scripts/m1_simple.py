#!/usr/bin/env python3
"""M1 SIMPLE - Rover 2 (2026-12-02, roadmap steps 3 + 4). A NEW file: the proven M2 modules are not edited.

    python3 scripts/m1_simple.py                  plan only: prints both routes, moves nothing
    python3 scripts/m1_simple.py --run            drive it
    python3 scripts/m1_simple.py --run --firewall two sprays
    python3 scripts/m1_simple.py --run --no-spray drive test: everything except the pump (tank may be empty)

1. START  = where fpms_pose says the rover is now (the live map, placed at boot). That is where it comes back to.
2. TO M1  = Rover 1's A* (simple_planner: 20 mm grid, clearance from every LiDAR point, pulled tight into straight
            legs), kept inside the carpet. A leg = turn in place + straight, watched while driving. Re-planned from
            the live pose after EVERY leg. Ends on a ring APPROACH_MM from M1's centre.
3. DOCK   = close-in at the plant: find the pot with the LiDAR near M1's coordinate, turn onto it, drive in by ITS
            measured range to STANDOFF_MM (nose ~200 mm off the pot), re-aim, full stop, spray.
            Pot not seen = aim by the pose and spray from there - it never drives in blind.
4. HOME   = back out the close-in, A* back to START driven in REVERSE (backwards, turn, backwards - the proven M2
            way home, no 180 deg turn beside the plant), then PARK: square up to the start heading, shortest way.
"""
import argparse
import math
import os
import signal
import sys
import time

STACK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, STACK)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np
import rclpy

from fpms_rover2 import geometry as G
from fpms_rover2 import ros_node as R
from fpms_rover2.estimator import PoseEstimator
from fpms_rover2.mission import Mission
import simple_planner as SP

# M1's pot, MEASURED 2026-12-02 by the close-in LiDAR (operator: "it sprayed the right pot"): 3 readings at 380-400 mm
# -> (291, 1588), (291, 1610), (299, 1602). geometry.ZONES["M1"] (432, 1815) was 253 mm off. The pot is LOW: from HOME
# (1.5 m) the scan passes over it and sees the wall behind; it shows up within ~0.6 m - so the route ends close to it.
M1 = (float(os.environ.get("M1S_X", "294")), float(os.environ.get("M1S_Y", "1600")))
APPROACH_MM = float(os.environ.get("M1S_APPROACH_MM", "500"))      # A* ends this far from M1's centre (pot face ~460)
STANDOFF_MM = float(os.environ.get("M1_FINAL_STANDOFF_MM", "400"))  # LiDAR to the pot's face at the spray (nose ~200)
FAR_MM = 300.0                # stuck further than the ring + this from M1: do not spray (it cannot reach)
CLOSE_MAX_MM = 400.0          # the close-in never drives further than this
CLOSE_MIN_MM = 45.0           # shorter than this the drive cannot do it
AIM_MIN_DEG = 5.0             # nearer than this: leave the heading alone. 2026-12-02: was 2 - beside the pot the turn
                              # runs in short bursts of ~7-10 deg, so a 2.7 deg re-aim became 4 bursts back and forth
AIM_MAX_DEG = 60.0            # further than this the pose is wrong, not the rover: do not chase it
CLEARS = (240.0, 200.0, 170.0)  # A* clearance, scanner to any LiDAR point: 240 = turn anywhere (nose corner 238)
EDGE_MM = 140.0               # the scanner stays this far inside the carpet edge (body half-width 130)
START_OK_MM = 60.0            # back at the start = within this
MIN_LEG_MM = 45.0
MAX_LEGS = 8
WATCH_EVERY_MM = 50.0
WATCH_GAP_MM = 150.0          # the rest of a leg passing closer than this to something new = end the leg, re-plan
WATCH_HITS = 2
TURN_RETRIES = 2
ROOM_MM = 60.0
NO_ROUTE_WAITS = 3            # no route (a person in the way?): wait, look again
NO_ROUTE_WAIT_S = 3.0
SPRAY_MS = int(os.environ.get("FPMS_SPRAY_MS", "3000"))
SPRAY_SETTLE_S = 1.0
SPRAY_HOLD_S = 2.0
PUMP_RECOVER_S = 6.0          # the pump's spike can stall the USB LiDAR: wait for a fresh scan before driving
BODY = (-120.0 - 40.0, 200.0 + 40.0, -130.0 - 40.0, 130.0 + 40.0)   # the rover's own body in the scan (x0,x1,y0,y1)
RANGE_MAX_MM = 4000.0
BOUNDS = (G.ARENA_X0_MM + EDGE_MM, G.ARENA_Y0_MM + EDGE_MM,
          G.ARENA_X0_MM + G.ARENA_W_MM - EDGE_MM, G.ARENA_Y0_MM + G.ARENA_H_MM - EDGE_MM)


def _sigterm_to_interrupt(*_):
    raise KeyboardInterrupt


def scan_xy(scan, pose):
    """One LaserScan -> arena points (N x 2, mm) seen from pose (x, y, heading = the scanner), own body removed."""
    r = np.asarray(scan.ranges, dtype=np.float64) * 1000.0
    ang = scan.angle_min + np.arange(len(r)) * scan.angle_increment
    good = np.isfinite(r) & (r > 50.0) & (r < RANGE_MAX_MM)
    r, ang = r[good], ang[good]
    x, y = r * np.cos(ang), r * np.sin(ang)
    keep = ~((x > BODY[0]) & (x < BODY[1]) & (y > BODY[2]) & (y < BODY[3]))
    x, y = x[keep], y[keep]
    h = math.radians(pose[2])
    c, s = math.cos(h), math.sin(h)
    return np.column_stack((pose[0] + c * x - s * y, pose[1] + s * x + c * y))


def seg_gap(a, b, pts):
    """Smallest distance (mm) from any point to the segment a-b."""
    if pts is None or not len(pts):
        return float("inf")
    a, b = np.asarray(a, float), np.asarray(b, float)
    ab = b - a
    L2 = float(ab @ ab)
    t = np.zeros(len(pts)) if L2 < 1e-6 else np.clip(((pts - a) @ ab) / L2, 0.0, 1.0)
    d = pts - (a + t[:, None] * ab)
    return float(np.sqrt((d * d).sum(1)).min())


class M1Simple:
    def __init__(self, node, chassis, pose, perc, act, log, run, no_spray=False):
        self.n, self.c, self.pose, self.perc, self.act, self.log, self.run = node, chassis, pose, perc, act, log, run
        self.no_spray = no_spray
        self.m = Mission(chassis, pose, perc, act, log=log)     # its proven turn, drive and LiDAR pot finder
        self.turn, self.drive = self.m.turn, self.m.drive

    # ---------------------------------------------------------------- senses
    def live(self, settle_s=0.4):
        """Stop, settle, estimator <- the live pose. (x, y, h) or None."""
        self.c.stop()
        self.c.pump(settle_s)
        t0 = time.monotonic()
        lp = self.perc.live_pose()
        while lp is None and time.monotonic() - t0 < 3.0:
            self.c.pump(0.1)
            lp = self.perc.live_pose()
        if lp is not None:
            self.pose.xy, self.pose.heading = (lp[0], lp[1]), lp[2]
        return lp

    def points(self, p, n=3):
        """Arena points from n fresh scans seen from pose p."""
        out = []
        for _ in range(n):
            s = self.c.fresh_scan(1.0)
            if s is not None:
                out.append(scan_xy(s, p))
        return np.vstack(out) if out else np.zeros((0, 2))

    # ---------------------------------------------------------------- route
    def plan(self, p, goal, goal_r, relax_goal, obs):
        # the rover itself (and the start it returns to) may stand nearer the edge than EDGE_MM: widen to include it
        inside = [(p[0], p[1])] + ([goal] if relax_goal else [])
        b = (min([BOUNDS[0]] + [q[0] - 20.0 for q in inside]), min([BOUNDS[1]] + [q[1] - 20.0 for q in inside]),
             max([BOUNDS[2]] + [q[0] + 20.0 for q in inside]), max([BOUNDS[3]] + [q[1] + 20.0 for q in inside]))
        pts, why, dt = SP.plan((p[0], p[1]), goal, obs, goal_r=goal_r, clears=CLEARS,
                               relax_goal=relax_goal, bounds=b)
        return pts, why, dt

    def show(self, tag, pts, why, dt, reverse):
        self.log("  %s: %s (%.2f s)" % (tag, why, dt))
        if pts:
            for i, (a, b) in enumerate(zip(pts[:-1], pts[1:]), 1):
                bb = G.bearing_deg(a, b)
                self.log("    leg %d: (%.0f, %.0f) -> (%.0f, %.0f)  %.0f mm, %s %+.0f deg"
                         % (i, a[0], a[1], b[0], b[1], G.dist_mm(a, b), "rear toward" if reverse else "heading",
                            bb, ))

    def leg_watch(self, start_xy, travel_b, heading, dist, gap_plan):
        """stop_when(): ends a leg when the REST of it would now pass closer than the plan allowed to something."""
        end = G.project(start_xy, travel_b, dist)
        limit = min(WATCH_GAP_MM, gap_plan - 20.0)
        st = {"next": WATCH_EVERY_MM, "hits": 0, "why": None}

        def stop_when(moved):
            if moved < st["next"] or dist - moved < 80.0:
                return False
            st["next"] = moved + WATCH_EVERY_MM
            s = self.c.scan()
            if s is None:
                return False
            here = G.project(start_xy, travel_b, moved)
            g = seg_gap(here, end, scan_xy(s, (here[0], here[1], heading)))
            if g < limit:
                st["hits"] += 1
                if st["hits"] >= WATCH_HITS:
                    st["why"] = "the rest of the leg would pass %.0f mm from something (allowed %.0f)" % (g, limit)
                    return True
            else:
                st["hits"] = 0
            return False
        return stop_when, st

    def face(self, bearing, label):
        """Turn to an arena bearing; a refused turn makes room and tries again, last resort short forced bursts."""
        for k in range(TURN_RETRIES + 1):
            ok, _, why = self.turn.to_bearing(bearing, label)
            if ok:
                return True
            if k < TURN_RETRIES:
                near = self.turn._nearest_return()
                rev = near is None or abs(near[0]) <= 100.0
                self.log("  %s refused (%s) - making room: %s %.0f mm (%d of %d)"
                         % (label, why, "back" if rev else "forward", ROOM_MM, k + 1, TURN_RETRIES))
                self.drive.go(ROOM_MM, reverse=rev, label="make room", no_wait=True)
                if self.live() is None:
                    return False
        ok, _, why = self.turn.by(G.diff_deg(bearing, self.pose.heading), "%s (short bursts)" % label, force=True)
        self.log("  %s: forced short bursts -> %s" % (label, why))
        return ok

    def go_to(self, name, goal, goal_r, reverse, relax_goal, ok_mm):
        """A* legs to within goal_r (+ok_mm slack) of goal from the live pose. True = there."""
        blocked = waits = 0
        for k in range(1, MAX_LEGS + 1):
            p = self.live()
            if p is None:
                self.log("  %s: no live pose - stopping" % name)
                return False
            d = G.dist_mm(p[:2], goal)
            if d <= goal_r + ok_mm:
                self.log("  %s: there - (%.0f, %.0f) h %+.1f, %.0f mm from the goal" % (name, p[0], p[1], p[2], d))
                return True
            obs = self.points(p)
            pts, why, dt = self.plan(p, goal, goal_r, relax_goal, obs)
            self.show("%s ROUTE %d" % (name, k), pts, why, dt, reverse)
            if pts is None or len(pts) < 2:
                waits += 1
                if waits > NO_ROUTE_WAITS:
                    self.log("  %s: no route after %d looks - stopping" % (name, waits))
                    return False
                self.log("  %s: no route - waiting %.0f s and looking again (%d of %d)"
                         % (name, NO_ROUTE_WAIT_S, waits, NO_ROUTE_WAITS))
                self.c.pump(NO_ROUTE_WAIT_S)
                continue
            a, b = pts[0], pts[1]
            travel = G.bearing_deg(a, b)
            dist = G.dist_mm(a, b)
            if dist < MIN_LEG_MM:
                self.log("  %s: the next leg is %.0f mm - too short to drive, this is as close as it gets" % (name, dist))
                return d <= goal_r + max(ok_mm, 3 * MIN_LEG_MM)
            heading = G.norm_deg(travel + 180.0) if reverse else travel
            if not self.face(heading, "%s TURN %d" % (name, k)):
                self.log("  %s: could not turn - stopping" % name)
                return False
            p2 = self.live(0.2) or p
            dist = G.dist_mm(p2[:2], b)
            travel = G.bearing_deg(p2[:2], b)
            watch, st = self.leg_watch(p2[:2], travel, self.pose.heading, dist, seg_gap(a, b, obs))
            ok, moved, why = self.drive.go(dist, reverse=reverse, label="%s MOVE %d" % (name, k),
                                           stop_when=watch, no_wait=True)
            if st["why"] or not ok:
                blocked += 1
                self.log("  %s MOVE %d ended early after %.0f mm: %s" % (name, k, moved, st["why"] or why))
                if blocked > 4:
                    self.log("  %s: blocked %d times - stopping" % (name, blocked))
                    return False
                if moved < 20.0 and "stall" in str(why):
                    self.log("  wheels did not turn - motor link glitch? waiting 3 s and re-arming")
                    self.c.stop(); self.c.pump(3.0); self.act.arm(True)
        p = self.live()
        return p is not None and G.dist_mm(p[:2], goal) <= goal_r + ok_mm

    # ---------------------------------------------------------------- dock
    def close_in(self):
        """Close-in at the plant. Returns mm driven in (to back out again)."""
        p = self.live(0.6)
        seen = self.m._tree_at_target(M1, "M1")
        if seen is None:
            if p is not None:
                e = G.diff_deg(G.bearing_deg(p[:2], M1), p[2])
                self.log("  DOCK: pot not seen by the LiDAR - aiming by the pose (%+.1f deg) and spraying from here" % e)
                if AIM_MIN_DEG <= abs(e) <= AIM_MAX_DEG:
                    self.turn.by(e, label="aim at M1 (pose)", force=True)
            return 0.0
        tb, tr, td = seen
        self.log("  DOCK: M1 pot at %+.1f deg, %.0f mm (its centre %.0f mm from the coordinate)" % (tb, tr, td))
        if abs(tb) > AIM_MAX_DEG:
            self.log("  DOCK: %+.1f deg is too far round to trust - spraying from here" % tb)
            return 0.0
        if abs(tb) >= AIM_MIN_DEG:
            self.turn.by(tb, label="onto the pot", force=True)
            self.c.stop(); self.c.pump(0.8)
            again = self.m._tree_at_target(M1, "M1")
            if again is None:
                self.log("  DOCK: lost the pot after turning onto it - spraying from here")
                return 0.0
            tb, tr, td = again
            self.log("  DOCK: now %+.1f deg, %.0f mm" % (tb, tr))
        move = min(CLOSE_MAX_MM, tr - STANDOFF_MM)
        moved = 0.0
        if move >= CLOSE_MIN_MM:
            stall = {"m": 0.0, "t": time.monotonic(), "t0": time.monotonic()}

            def low_thing(mm):          # moss / a fence under the scan plane: no 5 mm of progress for 0.6 s = stop
                now = time.monotonic()
                if mm - stall["m"] > 5.0:
                    stall["m"], stall["t"] = mm, now
                    return False
                return now - stall["t0"] > 0.8 and now - stall["t"] > 0.6
            _, moved, why = self.drive._go_once(move, label="CLOSE-IN", stop_when=low_thing)
            moved = max(0.0, moved)
            self.log("  DOCK: closed in %.0f of %.0f mm (%s)" % (moved, move, why))
        else:
            self.log("  DOCK: the pot is %.0f mm away (stand-off %.0f) - no move" % (tr, STANDOFF_MM))
        self.c.stop(); self.c.pump(0.8)
        last = self.m._tree_at_target(M1, "M1")
        if last is not None:
            if abs(last[0]) >= AIM_MIN_DEG and abs(last[0]) <= AIM_MAX_DEG:
                self.turn.by(last[0], label="re-aim at the pot", force=True)
            self.log("  AT SPRAY: M1 pot at %+.1f deg, %.0f mm (nose %.0f mm off it)"
                     % (last[0], last[1], last[1] - G.LIDAR_TO_FRONT_MM))
        else:
            self.log("  AT SPRAY: pot not re-measured after the close-in")
        return moved

    def spray(self, times):
        """Full stop, then spray. Never refuses: a dead water board is logged and the rover still comes back."""
        self.c.stop()
        self.c.pump(SPRAY_SETTLE_S)
        t = 0.0
        while t < 3.0:
            b = self.c.travelled_mm()
            self.c.pump(0.3)
            if self.c.travelled_mm() - b <= 3.0:
                break
            self.c.stop(); t += 0.3
        self.log("  full stop, settled")
        if self.no_spray:
            self.log("  SPRAY SKIPPED - test run (--no-spray): the pump stays off")
            self.c.pump(1.0)
            return False
        out = []
        for i in range(times):
            self.log("  SPRAY %dms%s" % (SPRAY_MS, "" if times == 1 else " (%d of %d)" % (i + 1, times)))
            out.append(self.act.spray(SPRAY_MS))
            self.c.stop()
            self.c.pump(SPRAY_MS / 1000.0 + SPRAY_HOLD_S)
        self.log("  spray done")
        if self.c.fresh_scan(PUMP_RECOVER_S) is None:
            self.log("  no fresh LiDAR scan %.0f s after the pump - driving on anyway (the guards still need scans)"
                     % PUMP_RECOVER_S)
        return all(out)

    # ---------------------------------------------------------------- mission
    def mission(self, sprays, label):
        t0 = time.time()
        start = self.live()
        if start is None:
            self.log("%s DONE: sprayed False, return stopped - no live pose at the start (fpms_pose has no fix)" % label)
            return 1
        sx, sy, sh = start
        self.log("M1 SIMPLE: start (%.0f, %.0f) h %+.1f - M1 at (%.0f, %.0f), %.0f mm away; I come back HERE"
                 % (sx, sy, sh, M1[0], M1[1], G.dist_mm((sx, sy), M1)))

        if not self.run:
            obs = self.points(start, n=5)
            self.log("PLAN ONLY (nothing moves): %d LiDAR points" % len(obs))
            pts, why, dt = self.plan(start, M1, APPROACH_MM, False, obs)
            self.show("TO M1", pts, why, dt, False)
            if pts:
                end = pts[-1]
                back, why2, dt2 = self.plan((end[0], end[1], 0.0), (sx, sy), 30.0, True, obs)
                self.show("BACK TO START (reversing, from the ring point)", back, why2, dt2, True)
            return 0 if pts else 1

        sprayed = False
        there = self.go_to("TO M1", M1, APPROACH_MM, reverse=False, relax_goal=False, ok_mm=40.0)
        if not there:
            p = self.live()
            d = G.dist_mm(p[:2], M1) if p else -1
            self.log("  did not reach the ring round M1 (%.0f mm from M1)" % d)
        p = self.live()
        far = p is not None and G.dist_mm(p[:2], M1) > APPROACH_MM + FAR_MM
        if far:
            self.log("  NOT SPRAYING: %.0f mm from M1 - too far for the water to reach it. Coming back."
                     % G.dist_mm(p[:2], M1))
            closer = 0.0
        else:
            closer = self.close_in()
            sprayed = self.spray(sprays)
        if closer > 0.0:
            ok, mv, why = self.drive.go(closer, reverse=True, label="BACK OUT")
            if mv < 20.0 and "stall" in str(why):
                self.log("  wheels did not turn after the pump - waiting 3 s, re-arming, trying again")
                self.c.stop(); self.c.pump(3.0); self.act.arm(True)
                ok, mv2, why = self.drive.go(closer, reverse=True, label="BACK OUT (again)")
                mv += mv2
            self.log("  backed out %.0f of %.0f mm (%s)" % (mv, closer, why))
        self.log("RETURN to the start (reversing)")
        home = self.go_to("BACK", (sx, sy), 30.0, reverse=True, relax_goal=True, ok_mm=START_OK_MM - 30.0)
        p = self.live()
        if p is not None and G.dist_mm(p[:2], (sx, sy)) <= 250.0:
            self.log("PARK: square up to the start heading %+.1f (shortest way)" % sh)
            self.face(sh, "PARK")
            p = self.live(0.6) or p
        dt = time.time() - t0
        if p is None:
            self.log("%s DONE: sprayed %s, return stopped - no live pose at the end (%.0f s)" % (label, sprayed, dt))
            return 1
        d = G.dist_mm(p[:2], (sx, sy))
        e = G.diff_deg(sh, p[2])
        dh = G.dist_mm(p[:2], G.HOME_XY)
        at = d <= START_OK_MM
        self.log("%s DONE: sprayed %s, %s - finished (%.0f, %.0f) heading %+.1f, %.0f mm / %+.1f deg from the start, "
                 "%.0f mm from HOME (live pose, %.0f s)"
                 % (label, sprayed, "back at the start YES" if at else "return stopped", p[0], p[1], p[2], d, e, dh, dt))
        return 0 if at else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", action="store_true", help="drive (default: plan only)")
    ap.add_argument("--firewall", action="store_true", help="two sprays (FIREWALL)")
    ap.add_argument("--no-spray", action="store_true", help="drive test: do everything except run the pump")
    a, _unknown = ap.parse_known_args()

    t0 = time.time()

    def log(*args):
        msg = " ".join(str(x) for x in args)
        stamp = "%s %6.1fs " % (time.strftime("%H:%M:%S"), time.time() - t0)
        for line in msg.split("\n"):
            print(stamp + line, flush=True)

    rclpy.init()
    signal.signal(signal.SIGTERM, _sigterm_to_interrupt)
    node = R.RoverNode()
    chassis = R.Chassis(node, log=log)
    pose = PoseEstimator(heading_deg=G.HOME_HEADING_DEG)
    perc = R.Perception(node, pose, log=log)
    act = R.Actuators(node, log=log)
    armed = False
    try:
        log("PRE-FLIGHT")
        ok, notes = R.preflight(node, chassis, perc, log=log)
        if notes:
            log("  notes: %s" % "; ".join(notes))
        if not ok:
            log("PRE-FLIGHT FAILED - not driving.")
            return 1
        if notes and a.run:
            log("Pre-flight passed with notes - DRIVING ANYWAY (operator 2026-11-29: a warning never blocks the run).")
        if a.run and node.estop.blocking():
            log("E-STOP is latched (%s) - not driving" % node.estop.why())
            return 3
        m = M1Simple(node, chassis, pose, perc, act, log, a.run, no_spray=a.no_spray)
        if a.run:
            if not act.arm(True):
                return 1
            armed = True
        return m.mission(2 if a.firewall else 1, "FIREWALL" if a.firewall else "M1")
    except KeyboardInterrupt:
        log("STOPPED (interrupted)")
        return 130
    finally:
        try:
            chassis.stop()
            if armed:
                act.arm(False)
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
