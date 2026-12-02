#!/usr/bin/env python3
"""Entry point.

    python3 run_mission.py                     pre-flight only, drives nothing
    python3 run_mission.py --plan              pre-flight + solve the route
    python3 run_mission.py --run               actually drive it
    python3 run_mission.py --run --target M1

--run refuses unless pre-flight passes. The bridge boots DISARMED and this
disarms in a finally block, so a crash or Ctrl-C still leaves the wheels gated.
"""
import argparse
import signal
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import time

import rclpy

from fpms_rover2 import geometry as G
from fpms_rover2.estimator import PoseEstimator
from fpms_rover2.mission import Mission
from fpms_rover2 import ros_node as R


def _sigterm_to_interrupt(*_):
    # 2026-11-21 audit: Cortex STOP = SIGTERM. Without this the default handler (or rclpy's) ended the process before the
    # finally sent chassis.stop(), so the bridge kept the last command (a board SPIN) until its 0.7 s deadman.
    # The FIRST STOP stops the run; later ones are ignored so the finally (motor stop, disarm) completes (as m2_run).
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    raise KeyboardInterrupt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="store_true")
    ap.add_argument("--plan", action="store_true")
    ap.add_argument("--target", default="M2", choices=sorted(G.ZONES))
    ap.add_argument("--start-heading", type=float, default=None,
                    metavar="DEG",
                    help="the rover's ACTUAL arena heading right now, if it "
                         "is not the box heading of 90. Position is still "
                         "assumed to be HOME.")
    ap.add_argument("--square-up", action="store_true",
                    help="turn to the box heading and exit, driving nothing "
                         "else. Use after an aborted run so the rover can be "
                         "slid back into the box instead of hand-aligned - "
                         "translation against the box edges is accurate, "
                         "rotation by hand is not.")
    ap.add_argument("--no-return", dest="come_home", action="store_false",
                    help="drive out, dock and spray, then stop there. The "
                         "rover stays at the target.")
    ap.add_argument("--back-to-obstacle", action="store_true",
                    help="after spraying, reverse straight back until the "
                         "obstacle is abeam - at 90 degrees to the rover - "
                         "and stop there.")
    ap.add_argument("--force", action="store_true",
                    help="drive even if pre-flight raised a note. It will "
                         "still refuse on a hard failure.")
    ap.add_argument("--wait-go", default=None,
                    help="2026-11-22 warm start: set everything up, then wait for this file before the PRE-FLIGHT")
    a = ap.parse_args()

    # EVERY LINE TIMESTAMPED, wall clock and seconds since the run began.
    # Operator, run 211: "the turn was delayed for some reason, timestamp all
    # movements from now on." It was - a 12 second camera poll sat between
    # two turns and nothing in the log said so, because none of it carried a
    # time. A log without timestamps cannot answer "what was it doing".
    t0 = time.time()

    def log(*args):
        msg = " ".join(str(a) for a in args)
        stamp = "%s %6.1fs " % (time.strftime("%H:%M:%S"), time.time() - t0)
        for line in msg.split("\n"):
            print(stamp + line, flush=True)

    rclpy.init()
    signal.signal(signal.SIGTERM, _sigterm_to_interrupt)   # AFTER rclpy.init: it installs its own
    node = R.RoverNode()
    chassis = R.Chassis(node, log=log)
    pose = PoseEstimator(heading_deg=a.start_heading)
    perc = R.Perception(node, pose, log=log)
    act = R.Actuators(node, log=log)

    if a.wait_go:
        # 2026-11-22 WARM START: everything above is built (publishers only - nothing has been sent). Wait for the go.
        while not os.path.exists(a.wait_go):
            if os.getppid() == 1:        # the warm M2 that started us is gone - never wait for ever
                return 1
            chassis.pump(0.05)
        try:
            os.remove(a.wait_go)
        except OSError:
            pass
        t0 = time.time()                 # the log clock starts at the go
        node.warm_scans = True           # 2026-12-02: start checks may use the scans received while waiting

    try:
        log("PRE-FLIGHT")
        ok, notes = R.preflight(node, chassis, perc, log=log)
        if notes:
            log("  notes: %s" % "; ".join(notes))
        if not ok:
            log("PRE-FLIGHT FAILED - not driving.")
            return 1
        # 2026-11-21 audit: start from where fpms_pose says the rover IS, not an assumed HOME / heading 90 (it sat at
        # 86.4: the first survey misplaced the maple and a false "something moved" stopped leg 1 at 109 mm).
        if os.environ.get("FPMS_START_LIVE", "1") == "1":
            lp = perc.live_pose()
            if lp is not None:
                pose.xy, pose.heading = (lp[0], lp[1]), lp[2]
                log("START POSE: the LIVE pose (%.0f, %.0f) h %+.1f - not an assumed HOME" % lp)
            else:
                log("START POSE: no live pose - assuming HOME (%.0f, %.0f) h %+.1f"
                    % (pose.xy[0], pose.xy[1], pose.heading))
        # 2026-10-26 operator ("stop all these dumb rules"): a stale CAMERA never blocks
        # M2 - its camera check only logs (CONFIRM_REQUIRED is off). Other notes still do.
        notes = [n for n in notes if not n.startswith("camera")]
        if notes and a.run and not a.force:
            print("\nPre-flight passed with notes - DRIVING ANYWAY (operator 2026-11-29: a warning never blocks the run).")
        if a.square_up:
            from fpms_rover2.motion import StrongTurn
            print()
            if not act.arm(True):
                return 1
            try:
                ok2, got, why = StrongTurn(chassis, pose).to_bearing(
                    G.HOME_HEADING_DEG, "square up")
            finally:
                act.arm(False)
            print("\n%s at heading %+.1f (%s)"
                  % ("SQUARED UP" if ok2 else "COULD NOT SQUARE UP", got, why))
            print("Now slide the rover back into the box without rotating it.")
            return 0 if ok2 else 1

        if not (a.run or a.plan):
            print("\nPre-flight only. --plan to solve a route, --run to drive.")
            return 0

        print()
        m = Mission(chassis, pose, perc, act, log=log)
        res = m.run(target_name=a.target, dry_run=not a.run,
                    come_home=a.come_home,
                    back_to_obstacle=a.back_to_obstacle)
        log("")
        log(res.summary())
        log(pose.describe())
        if a.run and node.estop.blocking():
            # 2026-11-21 audit: this node heard /estop for the WHOLE outbound. Latched now = never let the way home
            # (m2_run) arm: arming clears the bridge's latch.
            log("E-STOP is latched at the end of the outbound (%s) - exit 3, the way home will NOT start"
                % node.estop.why())
            return 3
        return 0 if (res.ok or not a.run) else 1
    finally:
        try:
            chassis.stop()
            act.arm(False)
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
