import ast, math, sys, types
src = open(sys.argv[1]).read(); tree = ast.parse(src)
want = {"line_path", "fillet_path", "_fillet_corner", "hook_home_path"}
consts = {"HOOK_R_MM", "HOOK_MAX_DEG", "ELBOW_Q_FRAC", "SMOOTH_R_MM"}
G = types.SimpleNamespace(dist_mm=lambda a, b: math.hypot(b[0]-a[0], b[1]-a[1]))
ns = {"math": math, "G": G}
for n in tree.body:
    if isinstance(n, ast.FunctionDef) and n.name in want or isinstance(n, ast.Assign) and any(getattr(t, "id", "") in consts for t in n.targets):
        exec(compile(ast.Module([n], []), "m2_run", "exec"), ns)
fails = 0
def check(name, ok):
    global fails; print(("PASS " if ok else "FAIL ") + name); fails += 0 if ok else 1
def heads(path):
    return [math.degrees(math.atan2(path[i+1][1]-path[i][1], path[i+1][0]-path[i][0])) for i in range(len(path)-1)]
home, elbow, q = (842, 158), (475, 663), (626, 874)
hp, sw = ns["hook_home_path"](home, elbow, q)
old = ns["fillet_path"](home, elbow, q, 300.0)
h = heads(hp); ho = heads(old)
check("starts at HOME", math.dist(hp[0], home) < 1)
check("ends at the rover", math.dist(hp[-1], q) < 1)
check("no gaps (max step %.1f mm)" % max(math.dist(hp[i], hp[i+1]) for i in range(len(hp)-1)), max(math.dist(hp[i], hp[i+1]) for i in range(len(hp)-1)) < 15)
check("leaves HOME on the axis: first segment %+.1f deg (want +90)" % h[0], abs(h[0]-90) < 2.5)
check("old path left HOME at %+.1f deg (the 35 deg square-up)" % ho[0], abs(ho[0]-126) < 2)
check("hook swing %.1f deg" % sw, 30 < sw < 50)
# largest heading change per 10 mm = tightest turning
def tight(hh):
    return max(abs((hh[i+1]-hh[i]+180) % 360 - 180) for i in range(len(hh)-1))
check("tightest bend: new %.2f deg/step vs old %.2f (smaller = gentler elbow)" % (tight(h), tight(ho)), tight(h) <= tight(ho) + 0.01)
def offline(a, b):
    return max(min(math.dist(p, r) for r in b) for p in a)
print("   new path is at most %.0f mm from the old one" % offline(hp, old))
check("stays within 90 mm of the old path", offline(hp, old) < 90)
# mirrored: elbow to the RIGHT of HOME
hp2, sw2 = ns["hook_home_path"](home, (1209, 663), (1058, 874))
check("mirrored (elbow right): leaves HOME at %+.1f" % heads(hp2)[0], hp2 is not None and abs(heads(hp2)[0]-90) < 2.5)
hp3, why3 = ns["hook_home_path"](home, (842, 700), (842, 900))
check("elbow straight ahead -> no hook (%s)" % why3, hp3 is None)
hp4, why4 = ns["hook_home_path"](home, (800, 200), (700, 400))
check("elbow right next to HOME -> no hook (%s)" % why4, hp4 is None)
print("ALL PASS" if not fails else "%d FAILED" % fails)
sys.exit(1 if fails else 0)
