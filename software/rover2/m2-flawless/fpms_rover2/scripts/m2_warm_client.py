"""2026-11-22 WARM START client - what "Run M2" runs (~/run-m2step --go). If a pre-loaded M2 is waiting
(~/.m2warm/ready fresh + its pid alive), hand it the go and stream its output until it finishes; exit with its code.
Exit 99 = no warm M2 (or it did not take the go in 2 s): the caller starts M2 the normal (cold) way.
FPMS_M2_COLD=1 forces the cold way."""
import json, os, sys, time

W = os.environ.get("M2WARM_DIR") or os.path.expanduser("~/.m2warm")   # M2WARM_DIR: tests only


def warm_pid():
    try:
        st = os.stat(os.path.join(W, "ready"))
        parts = open(os.path.join(W, "ready")).read().split()
        pid, mode = int(parts[0]), (parts[1] if len(parts) > 1 else "run")
    except (OSError, ValueError, IndexError):
        return None
    if (mode != "run" and os.environ.get("M2WARM_ALLOW_PLAN") != "1") or time.time() - st.st_mtime > 3.0:   # plan: tests only
        return None
    try:
        os.kill(pid, 0)
    except OSError:
        return None
    return pid


def main():
    if os.environ.get("FPMS_M2_COLD") == "1":
        return 99
    pid = warm_pid()
    if pid is None:
        return 99
    out = "/tmp/m2warm-%d.out" % time.time_ns()
    open(out, "w").close()
    env = {k: os.environ[k] for k in ("FPMS_AUTO_REFILL", "FPMS_REFILL_ML", "FPMS_REFILL_MANUAL", "FPMS_RELEASE") if k in os.environ}
    go = os.path.join(W, "go")
    with open(go + ".tmp", "w") as f:
        json.dump({"out": out, "env": env}, f)
    os.replace(go + ".tmp", go)
    t = time.time()
    while os.path.exists(go) and time.time() - t < 2.0:
        time.sleep(0.02)
    if os.path.exists(go):                 # nobody took it: cold start instead
        try:
            os.remove(go)
        except OSError:
            pass
        return 99
    rcf = out + ".rc"
    with open(out) as f:
        while True:
            line = f.readline()
            if line:
                sys.stdout.write(line); sys.stdout.flush()
                continue
            if os.path.exists(rcf):
                sys.stdout.write(f.read()); sys.stdout.flush()
                try:
                    return int(open(rcf).read().strip() or 1)
                except ValueError:
                    return 1
            try:
                os.kill(pid, 0)
            except OSError:                # it died without an exit code (STOP / killed)
                time.sleep(0.3)
                sys.stdout.write(f.read()); sys.stdout.flush()
                return int(open(rcf).read().strip() or 1) if os.path.exists(rcf) else 143
            time.sleep(0.05)


if __name__ == "__main__":
    sys.exit(main())
