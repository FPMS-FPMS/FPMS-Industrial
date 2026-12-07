#!/usr/bin/env python3
"""Offline test of m2_finder's fusion (no ROS, no rover): synthetic LiDAR scans + camera frames + gyro rates."""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import m2_finder as F  # noqa: E402
from fpms_rover2 import geometry as G  # noqa: E402

N, INC = 720, 2 * math.pi / 720          # 0.5 deg LiDAR
FAILS = []


def check(name, cond, detail=""):
    print("%s  %s %s" % ("PASS" if cond else "FAIL", name, detail))
    if not cond:
        FAILS.append(name)


def scan(pose, objects, walls=True):
    """Ranges (m) seen from pose (x, y, h) of round objects [(x, y, radius)] + the arena walls."""
    r = [float("inf")] * N
    for i in range(N):
        a = math.radians(pose[2]) + (-math.pi + i * INC)
        dx, dy = math.cos(a), math.sin(a)
        best = float("inf")
        for (ox, oy, rad) in objects:
            fx, fy = ox - pose[0], oy - pose[1]
            t = fx * dx + fy * dy
            if t <= 0:
                continue
            d2 = fx * fx + fy * fy - t * t
            if d2 <= rad * rad:
                best = min(best, t - math.sqrt(rad * rad - d2))
        if walls:
            for (wx0, wy0, wx1, wy1) in ((-300, -300, 1400, -300), (1400, -300, 1400, 2200),
                                         (1400, 2200, -300, 2200), (-300, 2200, -300, -300)):
                ex, ey = wx1 - wx0, wy1 - wy0
                den = dx * ey - dy * ex
                if abs(den) < 1e-9:
                    continue
                t = ((wx0 - pose[0]) * ey - (wy0 - pose[1]) * ex) / den
                u = ((wx0 - pose[0]) * dy - (wy0 - pose[1]) * dx) / den
                if t > 0 and 0 <= u <= 1:
                    best = min(best, t)
        r[i] = best / 1000.0 if best < 1e8 else float("inf")
    return r


def bearing_to(pose, xy):
    return G.norm_deg(G.bearing_deg(pose[:2], xy) - pose[2])


def run(frames):
    fz = F.M2Fuser(prior=(1027.0, 1247.0), m1=(460.0, 1740.0))
    for k, (pose, objs, dets, gyro) in enumerate(frames):
        cl = F.clusters(F.scan_points(scan(pose, objs), -math.pi, INC))
        fz.update(pose, cl, dets, gyro, t=k * 0.1)
    return fz


HOME = (842.5, 157.5, 90.0)
TREE = (1100.0, 1330.0, 60.0)            # the real M2: 110 mm off its coordinate (the survey is often 100-250 out)
M1POT = (460.0, 1740.0, 90.0)            # M1 re-measured 12-02 18:3x (the orange tree moved)

def main():
    # 1. Tree + M1 pot, camera sees the tree as 'person' (stock COCO) -> FOUND, at the tree, not M1
    cam = [{"label": "person", "bearing_deg": bearing_to(HOME, TREE[:2]) + 1.0, "conf": 0.4}]
    fz = run([(HOME, [TREE, M1POT], cam, 0.5)] * 6)
    xy, txt = fz.verdict()
    print("   ", txt)
    check("tree found with camera", xy is not None and G.dist_mm(xy, TREE[:2]) < 80, str(xy))

    # 2. Same, camera has no frames (camera node down) -> still FOUND on coordinate + IMU stillness (camera = not looked)
    fz = run([(HOME, [TREE, M1POT], None, 0.5)] * 6)
    xy, txt = fz.verdict()
    print("   ", txt)
    check("tree found without camera", xy is not None and G.dist_mm(xy, TREE[:2]) < 80)

    # 3. A person WALKING near M2 (moves 60 mm per scan) + the tree: the walker's track never holds still
    frames = []
    for k in range(8):
        walker = (900.0 + 60.0 * k, 1150.0, 90.0)
        frames.append((HOME, [TREE, walker], cam, 0.0))
    fz = run(frames)
    xy, txt = fz.verdict()
    print("   ", txt)
    check("walker rejected, tree kept", xy is not None and G.dist_mm(xy, TREE[:2]) < 80)
    walk_tracks = [k for k in fz.tracks if G.dist_mm(k.xy, TREE[:2]) > 80]
    check("walker never FOUND", walk_tracks and all(fz.score(k)[1]["still"] < F.STILL_MIN or len(k.pts) < F.MIN_OBS
                                                    for k in walk_tracks),
          str([(round(fz.score(k)[0], 2), fz.score(k)[1]["drift_mm"]) for k in walk_tracks]))

    # 3b. ONLY a walker near M2 (no tree): nothing FOUND
    fz = run([(HOME, [(900.0 + 60.0 * k, 1150.0, 90.0)], cam, 0.0) for k in range(8)])
    check("walker alone never FOUND", fz.verdict()[0] is None, fz.verdict()[1])

    # 4. Scans taken while the gyro says it is turning are skipped (IMU gate)
    fz = run([(HOME, [TREE], cam, 40.0)] * 5 + [(HOME, [TREE], cam, 0.0)] * 4)
    check("turning scans skipped", fz.skipped == 5 and fz.frames == 4, "%d skipped, %d used" % (fz.skipped, fz.frames))

    # 5. Only M1's pot in view (no M2 tree): nothing FOUND - M1 is nearer to M1 than to M2
    fz = run([(HOME, [M1POT], cam, 0.0)] * 6)
    xy, txt = fz.verdict()
    print("   ", txt)
    check("M1 pot never taken for M2", xy is None)

    # 6. Tree far outside the prior radius (wrong survey): nothing FOUND (it must not chase a random object)
    far = (200.0, 700.0, 60.0)
    fz = run([(HOME, [far], cam, 0.0)] * 6)
    check("object 900 mm off the coordinate ignored", fz.verdict()[0] is None)

    # 7. The rover turning between looks (IMU heading changes 0 -> 30 deg): the tree stays put in the map
    frames = [((842.5, 157.5, 90.0 + 5.0 * k), [TREE, M1POT], cam, 0.0) for k in range(7)]
    fz = run(frames)
    xy, txt = fz.verdict()
    print("   ", txt)
    check("tree still across headings", xy is not None and fz.best()[2]["drift_mm"] <= 25, txt)

    # 8. Wrap-around cluster behind the rover (bearing ~ +-180) is joined, not split
    pose_back = (1100.0, 1800.0, 90.0)    # tree straight behind
    cl = F.clusters(F.scan_points(scan(pose_back, [TREE], walls=False), -math.pi, INC))
    check("cluster behind the rover joined", len(cl) == 1 and abs(abs(cl[0][0]) - 180.0) < 3.0, str(cl))

    # 9. A spectator STANDING STILL just outside the arena, 270 mm from M2's coordinate: never taken (off the carpet)
    spectator = (1250.0, 1300.0, 120.0)
    fz = run([(HOME, [spectator], [{"label": "person", "bearing_deg": bearing_to(HOME, spectator[:2])}], 0.0)] * 6)
    check("still spectator off the carpet ignored", fz.verdict()[0] is None, fz.verdict()[1])

    # 10. 12-02 18:55 LIVE scene (TEST-P4 test 1 failed on it): the rock + bonsai STATUE at (884, 758), 510 mm from the
    #     coordinate, boxed by YOLO as 'person' in every frame; the real tree at (1104, 1107), 160 mm off, never boxed
    statue = (884.0, 758.0, 75.0)
    tree_now = (1104.0, 1107.0, 60.0)
    pose = (855.0, 237.0, 93.3)
    cam_statue = [{"label": "Aryan", "bearing_deg": bearing_to(pose, statue[:2]), "conf": 0.64}]
    fz = run([(pose, [statue, tree_now], cam_statue, 0.0)] * 8)
    xy, txt = fz.verdict()
    check("statue boxed as a person, real tree not boxed -> the TREE", xy is not None and G.dist_mm(xy, tree_now[:2]) < 80, txt)
    # 11. The tree hidden / gone, the statue alone with camera hits: never FOUND (it drives to the coordinate instead)
    fz = run([(pose, [statue], cam_statue, 0.0)] * 8)
    check("statue alone never FOUND", fz.verdict()[0] is None, fz.verdict()[1])
    # 12. The real tree alone, camera never boxes it (as live): still FOUND on coordinate + stillness
    fz = run([(pose, [tree_now], [], 0.0)] * 8)
    xy, txt = fz.verdict()
    check("tree never boxed by the camera still FOUND", xy is not None and G.dist_mm(xy, tree_now[:2]) < 80, txt)

    print("\n%d failure(s)" % len(FAILS))
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
