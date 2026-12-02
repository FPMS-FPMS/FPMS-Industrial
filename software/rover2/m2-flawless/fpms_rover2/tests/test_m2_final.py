"""M2 final approach, no ROS and no motors: stub rover."""
import os, sys
sys.path.insert(0, os.path.expanduser("~/m2-flawless/fpms_rover2"))
from fpms_rover2 import mission as M
M.M2_STOP_MM, M.FINAL_MAX_MM = 350.0, 200.0   # the logic is tested at the 2026-10-30 numbers (live: 200 / 350 since 2026-11-12)
class C:
    def stop(self): pass
    def pump(self, s): pass
class Perc:
    def __init__(self, p): self.p = p
    def live_pose(self): return self.p
class Turn:
    def __init__(self, ok=True): self.calls, self.ok = [], ok
    def by(self, d, label="", force=False): self.calls.append(round(d, 1)); return self.ok, 0.0, "stub"
class Drive:
    def __init__(self, got=None): self.calls, self.got = [], got
    def _go_once(self, mm, reverse=False, label="", stop_when=None):
        self.calls.append(round(mm)); return (self.got is None), (mm if self.got is None else self.got), "stub"
    def go(self, mm, reverse=False, label="", stop_when=None):
        self.calls.append(-round(mm)); return True, mm, "completed"
def rover(p, ok=True, got=None):
    m = M.Mission.__new__(M.Mission)
    m.c, m.perc, m.turn, m.drive, m.log = C(), Perc(p), Turn(ok), Drive(got), lambda *_: None
    return m
T = (842.5, 1357.5); ok = True
def check(name, c):
    global ok; ok &= bool(c); print("PASS" if c else "FAIL", name)
m = rover(None); check("no live pose: stays, no moves", m._final_approach(T, "M2") == (0.0, 0.0) and not m.drive.calls)
m = rover((842.5, 830.0, 90.0)); r = m._final_approach(T, "M2")
check("straight, 527 off -> capped 177 in, no turn", r[0] == 0.0 and round(r[1]) == 178 and not m.turn.calls)
m = rover((842.5, 830.0, 80.0)); r = m._final_approach(T, "M2")
check("10 deg off -> aims +10, then in", r[0] == 10.0 and m.turn.calls == [10.0] and r[1] > 0)
m = rover((842.5, 830.0, 50.0)); r = m._final_approach(T, "M2")
check("40 deg off -> aims +40 then in (2026-11-12: never miss M2)", r[0] == 40.0 and m.turn.calls == [40.0] and r[1] > 0)
m = rover((842.5, 830.0, 20.0)); r = m._final_approach(T, "M2")
check("70 deg off -> pose not trusted, nothing moves", r == (0.0, 0.0) and not m.turn.calls and not m.drive.calls)
m = rover((842.5, 970.0, 90.0)); r = m._final_approach(T, "M2")
check("388 off -> too short to drive, no move", r == (0.0, 0.0) and not m.drive.calls)
m = rover((842.5, 300.0, 90.0)); r = m._final_approach(T, "M2")
check("far off -> capped at 200 mm", r[1] == 200.0 and m.drive.calls == [200])
m = rover((842.5, 830.0, 80.0), ok=False); r = m._final_approach(T, "M2")
check("turn fails -> no move", r == (0.0, 0.0) and not m.drive.calls)
m = rover((842.5, 830.0, 90.0), got=25.0); r = m._final_approach(T, "M2")
check("guard stopped it at 25 -> backs out only 25", r == (0.0, 25.0))
m = rover((0, 0, 0)); m._back_out(60.0)
check("back out: reverses the move, no turn", m.drive.calls == [-60] and not m.turn.calls)
m = rover((0, 0, 0)); m._back_out(0.0)
check("no move in: no reverse", not m.drive.calls)
m = rover((842.5, 941.0, 90.0)); r = m._final_approach(T, "M2")
check("this run: 416 off -> 66 in (over the floor)", round(r[1]) == 66)
# 2026-11-12 live numbers: stop 200 mm from the tree, the final may add up to 350
M.M2_STOP_MM, M.FINAL_MAX_MM = 200.0, 350.0
m = rover((842.5, 900.0, 90.0)); r = m._final_approach(T, "M2")
check("live numbers: 457.5 off -> 257.5 in to 200", r[0] == 0.0 and abs(r[1] - 257.5) < 1.0)
print("ALL PASS" if ok else "SOME FAILED"); sys.exit(0 if ok else 1)
