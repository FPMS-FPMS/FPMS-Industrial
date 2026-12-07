#!/usr/bin/env python3
"""M2 FINDER - Rover 2, roadmap step 2 part 2 (2026-12-02; written with the rover OFF, staged, tested offline).

Finds the M2 tree LIVE by fusing all three sensor modalities. Operator 2026-12-02: "if you merge coordinate + accurate
yolo + IMU, there shouldnt be difference. It must use ALL THREE sensor modalities." No single cue decides.

  COORDINATE  tree-sized LiDAR clusters placed on the live map (fpms_pose: placed on the saved room map at boot).
              A candidate must lie on the carpet, within PRIOR_R_MM of M2's coordinate and nearer to M2 than to M1
              (M1 and M2 look alike to the LiDAR - the map is what tells them apart).
  IMU         each scan is placed with the gyro heading (fpms_pose h = /odom yaw, gyro-integrated) and only while
              the gyro says the body is still (|rate| <= STILL_DPS) - a scan taken mid-turn is skewed. A tree is
              STATIC: its map position must hold still across frames; a walking person moves in the map and drops.
  CAMERA      YOLO boxes at the candidate's bearing (+-CAM_MATCH_DEG) = camera-confirmed. Today's detector is the
              stock COCO model (it calls the M2 trunk 'person' - renamed 'Aryan' - and the leaves 'potted plant'),
              so CAM_LABELS holds those; a detector trained on Rover 2's own photos only changes that set. Frames
              where the candidate is outside the camera's view count as "not looked", never as "not there".

    score = W_COORD * coordinate + W_STATIC * stillness + W_CAM * camera     (each 0..1), FOUND at >= ACCEPT

Read-only: it never moves the rover.
    python3 scripts/m2_finder.py              look LOOK_S seconds from where it stands, print the verdict
    python3 scripts/m2_finder.py --look 8     look longer
"""
import math
import os
import sys
import time

STACK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, STACK)

from fpms_rover2 import geometry as G   # noqa: E402

M2_PRIOR = (float(os.environ.get("M2F_X", G.ZONES["M2"][0])), float(os.environ.get("M2F_Y", G.ZONES["M2"][1])))
M1_XY = (float(os.environ.get("M1S_X", "460")), float(os.environ.get("M1S_Y", "1740")))  # = m1_simple's M1 (12-02 18:3x)
# 2026-12-02 18:55 first live look (TEST-P4 test 1) FAILED: from HOME it took the rock + bonsai STATUE at (884, 758),
# 510 mm from M2's coordinate - stock YOLO boxes the statue as 'person' (41 of 43 frames) and never boxed the real tree
# (0 of 51), so the camera term (0.66) beat the real tree 160 mm from the coordinate (0.59). Fix: a candidate must lie
# within PRIOR_R_MM of the coordinate (was 600; the surveys have been 100-250 mm out) - the camera can rank candidates
# there but never pull the pick to another object. The coordinate SCORE keeps its 600 mm scale (the tree's score is
# unchanged). Nothing within PRIOR_R_MM = NOT SURE = it drives to the coordinate and the close-in finds the trunk.
PRIOR_R_MM = float(os.environ.get("M2F_PRIOR_R", "350"))   # candidate gate round M2's coordinate
COORD_SCALE_MM = float(os.environ.get("M2F_COORD_SCALE", "600"))   # coordinate score = 1 - distance / this
ARENA_MARGIN_MM = 100.0        # a candidate's centre must be on the carpet (+ this): a spectator standing still just
                               # outside the arena near M2 is not the tree
RANGE_MAX_MM = 2600.0          # LiDAR returns used (M2 is ~1.1 m from HOME)
RANGE_MIN_MM = 150.0           # nothing of the rover's own is beyond 15 cm (pre-flight proves it)
GAP_MM = 60.0                  # = mission.M2_LIDAR_GAP_MM: a jump this big starts a new cluster
MIN_PTS = 3
W_MIN_MM, W_MAX_MM = 30.0, 300.0   # a trunk / pot face; wider = a wall, a table, two people
FACE_TO_CENTRE_MM = 40.0       # = mission.TREE_FACE_TO_CENTRE_MM: the LiDAR sees the trunk's face
ASSOC_MM = 120.0               # a candidate this close to a track is the same object
STATIC_OK_MM = 25.0            # DRIFT (first-half mean -> second-half mean of a track) at/below this = still ...
STATIC_BAD_MM = 70.0           # ... at/above this = moving (offline: a walker at 0.6 m/s drifts 110+ mm in 4 scans)
STILL_MIN = 0.5                # a track less still than this is never M2, whatever the other cues say
MIN_OBS = 3                    # a track needs this many scans before it can be FOUND
STILL_DPS = 15.0               # gyro rate above this = turning: the scan is skewed, skip it
CAM_HALF_FOV_DEG = 30.0        # = ros_node.CAMERA_HFOV_DEG / 2
CAM_MATCH_DEG = 6.0            # = fpms_fusion.CAM_MATCH_DEG (booth 11-20: M2 -0.4/+1.0 deg)
CAM_FRAME_S = 0.7              # a camera frame this close in time to the scan belongs to it
CAM_LABELS = {s.strip().lower() for s in os.environ.get(
    "M2F_CAM_LABELS", "potted plant,vase,person,aryan,tree,plant,m2").split(",") if s.strip()}
CAM_HITS_FULL = 2              # this many matching frames = full camera score
CAM_UNSEEN = 0.4               # camera score when the candidate was never in the camera's view (not a veto)
W_COORD, W_STATIC, W_CAM = 0.4, 0.3, 0.3
ACCEPT = 0.55
LOOK_S = float(os.environ.get("M2F_LOOK_S", "4"))


def scan_points(ranges, angle_min, angle_inc):
    """LaserScan arrays -> [(bearing deg + = left, range mm)] all round, sorted by bearing."""
    out = []
    for i, r in enumerate(ranges):
        if not r or r != r:
            continue
        mm = r * 1000.0
        if RANGE_MIN_MM <= mm <= RANGE_MAX_MM:
            out.append((G.norm_deg(math.degrees(angle_min + i * angle_inc)), mm))
    out.sort(key=lambda q: q[0])
    return out


def clusters(points):
    """[(bearing, range)] sorted -> [(middle bearing, nearest range, n, width mm)] - tree-sized ones only.
    Joins the wrap-around (+180/-180) so a cluster behind the rover is not cut in two."""
    def xy(q):
        return q[1] * math.cos(math.radians(q[0])), q[1] * math.sin(math.radians(q[0]))
    groups, cur = [], []
    for q in points:
        if cur and math.hypot(*(a - b for a, b in zip(xy(cur[-1]), xy(q)))) >= GAP_MM:
            groups.append(cur); cur = []
        cur.append(q)
    if cur:
        groups.append(cur)
    if len(groups) > 1 and math.hypot(*(a - b for a, b in zip(xy(groups[-1][-1]), xy(groups[0][0])))) < GAP_MM:
        groups[0] = groups.pop() + groups[0]
    out = []
    for c in groups:
        if len(c) < MIN_PTS:
            continue
        (xa, ya), (xb, yb) = xy(c[0]), xy(c[-1])
        w = math.hypot(xa - xb, ya - yb)
        if not (W_MIN_MM <= w <= W_MAX_MM):
            continue
        sx = sum(math.cos(math.radians(q[0])) for q in c); sy = sum(math.sin(math.radians(q[0])) for q in c)
        out.append((math.degrees(math.atan2(sy, sx)), min(q[1] for q in c), len(c), w))
    return out


def on_carpet(xy, margin=ARENA_MARGIN_MM):
    return (G.ARENA_X0_MM - margin <= xy[0] <= G.ARENA_X0_MM + G.ARENA_W_MM + margin
            and G.ARENA_Y0_MM - margin <= xy[1] <= G.ARENA_Y0_MM + G.ARENA_H_MM + margin)


class Track:
    def __init__(self, xy, t):
        self.pts = [xy]
        self.t0 = self.t1 = t
        self.cam_hits = 0              # frames with a matching camera box
        self.cam_looks = 0             # frames where it was inside the camera's view
        self.headings = []

    @property
    def xy(self):
        n = len(self.pts)
        return (sum(p[0] for p in self.pts) / n, sum(p[1] for p in self.pts) / n)

    def spread(self):
        c = self.xy
        return max(math.hypot(p[0] - c[0], p[1] - c[1]) for p in self.pts)

    def drift(self):
        """How far the track MOVED: first-half mean -> second-half mean (noise averages out, motion does not)."""
        n = len(self.pts)
        if n < 2:
            return float("inf")
        a, b = self.pts[:n // 2], self.pts[n // 2:]
        ma = (sum(p[0] for p in a) / len(a), sum(p[1] for p in a) / len(a))
        mb = (sum(p[0] for p in b) / len(b), sum(p[1] for p in b) / len(b))
        return math.hypot(ma[0] - mb[0], ma[1] - mb[1])


class M2Fuser:
    """The fusion itself - pure, no ROS (tested offline in test_m2_finder.py)."""

    def __init__(self, prior=M2_PRIOR, m1=M1_XY):
        self.prior, self.m1 = prior, m1
        self.tracks = []
        self.frames = self.skipped = 0

    def update(self, pose, clusters_, dets, gyro_dps=0.0, t=None):
        """pose (x, y, h) from fpms_pose; clusters_ from clusters(); dets = camera detections taken with this scan
        ([{label, bearing_deg, ...}], None = no camera frame); gyro_dps = the IMU yaw rate at the scan."""
        t = time.time() if t is None else t
        if pose is None:
            return
        if abs(gyro_dps) > STILL_DPS:
            self.skipped += 1
            return
        self.frames += 1
        cam = None if dets is None else [d for d in dets if str(d.get("label", "")).lower() in CAM_LABELS]
        for mid, rng, _n, _w in clusters_:
            xy = G.project(pose[:2], G.norm_deg(pose[2] + mid), rng + FACE_TO_CENTRE_MM)
            dp, d1 = G.dist_mm(xy, self.prior), G.dist_mm(xy, self.m1)
            if dp > PRIOR_R_MM or d1 <= dp or not on_carpet(xy):
                continue
            tr = min(self.tracks, key=lambda k: G.dist_mm(k.xy, xy), default=None)
            if tr is None or G.dist_mm(tr.xy, xy) > ASSOC_MM:
                tr = Track(xy, t)
                self.tracks.append(tr)
            else:
                tr.pts.append(xy)
                tr.t1 = t
            tr.headings.append(pose[2])
            if cam is not None and abs(mid) <= CAM_HALF_FOV_DEG:
                tr.cam_looks += 1
                if any(abs(G.norm_deg(float(d.get("bearing_deg", 999.0)) - mid)) <= CAM_MATCH_DEG for d in cam):
                    tr.cam_hits += 1

    def score(self, tr):
        coord = max(0.0, 1.0 - G.dist_mm(tr.xy, self.prior) / COORD_SCALE_MM)
        sp, dr = tr.spread(), tr.drift()
        still = 1.0 if dr <= STATIC_OK_MM else max(0.0, 1.0 - (dr - STATIC_OK_MM) / (STATIC_BAD_MM - STATIC_OK_MM))
        camera = min(1.0, tr.cam_hits / float(CAM_HITS_FULL)) if tr.cam_looks else CAM_UNSEEN
        total = W_COORD * coord + W_STATIC * still + W_CAM * camera
        return total, {"coordinate": round(coord, 2), "still": round(still, 2), "camera": round(camera, 2),
                       "spread_mm": round(sp), "drift_mm": round(dr) if dr != float("inf") else None, "obs": len(tr.pts), "cam": "%d/%d" % (tr.cam_hits, tr.cam_looks)}

    def best(self):
        """(xy, score, parts) of the best track with enough scans, or None."""
        cands = [(self.score(k), k) for k in self.tracks if len(k.pts) >= MIN_OBS]
        if not cands:
            return None
        (s, parts), k = max(cands, key=lambda c: c[0][0] if c[0][1]["still"] >= STILL_MIN else -1.0)
        return k.xy, s, parts

    def verdict(self):
        b = self.best()
        if b is None:
            return None, "no tree-sized object within %.0f mm of M2's coordinate (%.0f, %.0f) in %d scans" % (
                PRIOR_R_MM, self.prior[0], self.prior[1], self.frames)
        xy, s, p = b
        ok = s >= ACCEPT and p["still"] >= STILL_MIN
        txt = ("M2 %s at (%.0f, %.0f), %.0f mm from the coordinate - score %.2f (coordinate %.2f, still %.2f over %d "
               "scans / moved %s mm, camera %.2f [%s])" % (
                   "FOUND" if ok else "NOT SURE", xy[0], xy[1], G.dist_mm(xy, self.prior), s,
                   p["coordinate"], p["still"], p["obs"], p["drift_mm"], p["camera"], p["cam"]))
        return (xy if ok else None), txt


def look(node, chassis, log, look_s=LOOK_S):
    """Watch from where the rover stands for look_s seconds (it never moves). Returns (xy or None, text)."""
    fz = M2Fuser()
    t_end = time.time() + look_s
    while time.time() < t_end:
        sc = chassis.fresh_scan(1.0)
        if sc is None:
            continue
        t = time.time()
        d = node.live
        pose = None
        if d is not None and time.monotonic() - node.live_t <= 2.0:
            placed = (d.get("fix") or {}).get("ok") or isinstance(d.get("fix_age_s"), (int, float))
            if placed:      # a fix, or its wheels+gyro pose since the last one: the rover stands still while it looks
                pose = (float(d["x_mm"]), float(d["y_mm"]), float(d["h_deg"]))
        frames = [f for (ts, f) in list(getattr(node, "cam_hist", [])) if abs(ts - t) <= CAM_FRAME_S]
        dets = None
        if frames:
            dets = [x for f in frames for x in (f.get("detections") or [])]
        fz.update(pose, clusters(scan_points(sc.ranges, sc.angle_min, sc.angle_increment)), dets,
                  getattr(node, "imu_rate_dps", 0.0), t)
    xy, txt = fz.verdict()
    if fz.skipped:
        txt += " - %d scan(s) skipped while the gyro said it was turning" % fz.skipped
    log("  " + txt)
    return xy, txt


def main():
    import argparse
    import rclpy
    from fpms_rover2 import ros_node as R
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--look", type=float, default=LOOK_S, help="seconds to watch (default %.0f)" % LOOK_S)
    a = ap.parse_args()

    def log(*args):
        print(time.strftime("%H:%M:%S"), " ".join(str(x) for x in args), flush=True)

    rclpy.init()
    node = R.RoverNode()
    chassis = R.Chassis(node, log=log)
    try:
        chassis.pump(1.0)
        log("M2 FINDER: looking %.0f s from here (prior (%.0f, %.0f), radius %.0f mm) - nothing moves"
            % (a.look, M2_PRIOR[0], M2_PRIOR[1], PRIOR_R_MM))
        xy, _ = look(node, chassis, log, a.look)
        return 0 if xy is not None else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
