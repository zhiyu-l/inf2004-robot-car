#!/usr/bin/env python3
"""INF2004 whole-car integration test runner (laptop side, no firmware changes).

The laptop plays the remote: it sends REST commands to the car and reads the
car's telemetry. Each test crosses subsystem boundaries, for example
  laptop -> S1 (REST) -> controller -> S2 (motors, encoders) -> S1 telemetry.
Wheels must be off the ground. Results go to a log folder and as rows for
testing/integration/TEST_LOG.md; the runner never edits that file or commits.

  python testing/integration/run_integration.py --repo . --host <car ip> --tester 2500648
Options:
  --yes             skip the "wheels raised" prompt
  --include-estop   also run INT-10 (ESTOP latches; the car needs a reset after)
  --only INT-04,INT-05   run only these IDs
  --scale 0.5       multiply every wait (for dry runs only)
  --emit-doc        print the test-case table as Markdown and exit
"""
import argparse, datetime, importlib.util, json, os, subprocess, sys, time
import urllib.error, urllib.request


MIN_MOVE_MM = 30     # forward drive for 3 s must add at least this much distance
MIN_MODE_MM = 10     # every other mode for 2 s
STILL_MM = 10        # "stopped": distance may change by at most this over 1.5 s
KEEPALIVE_S = 0.25   # DRIVE must be re-sent inside the car's 700 ms timeout
THROTTLE = 6

# id, what, interfaces, how, expected
CASES = [
 ("INT-01", "Car is on the network and its telemetry is alive", "IF-01, S1", "GET `/` and `/telemetry` over 3 s", "HTTP 200; frame is 19 bytes; link CONNECTED; WiFi-loss bit clear; `seq` advances"),
 ("INT-02", "Command rules hold over REST: PING 200 with a frame, STOP 204, malformed DRIVE 400", "IF-02", "PING, STOP, then DRIVE with mode 7, STOP+throttle, moving+throttle 0, bit 7 set", "200 + 19-byte frame; 204; 400 for each bad DRIVE"),
 ("INT-03", "A disarmed car ignores DRIVE", "IF-02, controller, S2", "STOP (disarms), then DRIVE forward for 2 s", "distance_mm changes by at most 10 mm"),
 ("INT-04", "START arms the car and DRIVE reaches the wheels (command to motor to encoder to telemetry)", "IF-02, controller, S2, IF-01", "START, then DRIVE forward every 0.25 s for 3 s, read distance_mm before and after", "START 204; owner MANUAL; distance_mm rises by at least 30 mm"),
 ("INT-05", "STOP halts the wheels and disarms", "IF-02, controller, S2", "While driving, send STOP; wait 1.5 s; read distance twice 1.5 s apart; then DRIVE without START", "distance steady within 10 mm; the later DRIVE does not move the wheels"),
 ("INT-06", "Command silence stops the wheels (700 ms DRIVE timeout)", "IF-02, controller, S2", "Drive 2 s, then send nothing", "distance steady within 10 mm over the 1.5 s that starts 1.5 s after the last DRIVE"),
 ("INT-07", "SET_MODE changes the car owner reported in telemetry, and the motors stop", "IF-02, controller, IF-01", "SET_MODE auto, then SET_MODE manual", "state AUTO within 3 s with distance steady; then state MANUAL"),
 ("INT-08", "Ultrasonic reading reaches the telemetry frame (after the car has driven)", "IF-04, S5, IF-01", "Read obstacle_live_cm_x10 from `/telemetry`", "present bit set and value between 30 and 4000 (3 cm to 400 cm)"),
 ("INT-09", "Reverse, forward_left and forward_right move the wheels and the car stays in MANUAL", "IF-02, controller, S2, S5, IF-01", "Armed car, 1 m clear in front and at the sides. Each mode for 2 s", "distance_mm rises by at least 10 mm in each mode; owner is still MANUAL after each"),
 ("INT-10", "ESTOP latches: the car refuses START and DRIVE afterwards (opt-in, runs last, needs car reset afterwards)", "IF-02, IF-03", "ESTOP, then START and DRIVE for 2 s", "ESTOP 204; distance steady; reset the car afterwards"),
]
NEEDS_MANUAL_OWNER = ("INT-03", "INT-04", "INT-05", "INT-06", "INT-07", "INT-09")


def md_table():
    out = ["| ID | What is tested | Requirement / interface | Steps / how | Expected result |",
           "|---|---|---|---|---|"]
    for i, what, ifc, how, exp in CASES:
        out.append(f"| {i} | {what} | {ifc} | {how} | {exp} |")
    return "\n".join(out)


def load_tool(repo):
    for name in ("wifi_tool.py", "wifi_mqtt_tool.py"):
        p = os.path.join(repo, "tools", name)
        if os.path.isfile(p):
            spec = importlib.util.spec_from_file_location("car_tool", p)
            m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
            if all(hasattr(m, x) for x in ("FRAME_FIELDS", "FRAME_BYTES", "unpack_bits", "pack_command", "drive_arg")):
                return m, name
    sys.exit("need tools/wifi_tool.py (with FRAME_FIELDS, unpack_bits, pack_command, drive_arg) under --repo")


class Car:
    def __init__(s, tool, host, port, timeout, scale):
        s.t, s.base, s.timeout, s.scale, s.seq = tool, f"http://{host}:{port}", timeout, scale, 0
    def http(s, method, path, body=None):
        req = urllib.request.Request(s.base + path, data=body, method=method)
        if body is not None: req.add_header("Content-Type", "application/octet-stream")
        try:
            with urllib.request.urlopen(req, timeout=s.timeout) as r: return r.status, r.read()
        except urllib.error.HTTPError as e: return e.code, e.read()
        except (urllib.error.URLError, OSError) as e: return None, str(e).encode()
    def cmd(s, name, arg=None):
        s.seq = (s.seq + 1) % 32
        return s.http("POST", "/cmd", s.t.pack_command(name, s.seq, arg))
    def drive(s, mode, throttle=THROTTLE): return s.cmd("drive", s.t.drive_arg(mode, throttle))
    def frame(s):
        st, body = s.http("GET", "/telemetry")
        if st != 200 or len(body) != s.t.FRAME_BYTES: return None
        f = s.t.unpack_bits(body, s.t.FRAME_FIELDS); f["_raw"] = body; return f
    def val(s, f, name):
        if f is None: return None
        if not f["present"] & (1 << s.t.TOPIC_NAMES.index(name)): return None
        return f[name]
    def dist(s, f=None): return s.val(f if f is not None else s.frame(), "distance_mm")
    def wait(s, secs): time.sleep(secs * s.scale)
    def drive_for(s, mode, secs):
        end = time.time() + secs * s.scale; d0 = s.dist(); last = d0
        while time.time() < end:
            s.drive(mode); d = s.dist()
            if d is not None: last = d
            time.sleep(KEEPALIVE_S)
        return d0, last
    def still(s, window=1.5):
        a = s.dist(); s.wait(window); b = s.dist()
        return a, b, (a is not None and b is not None and abs(b - a) <= STILL_MM)


def run_t(car, name, fn):
    try: ok, note = fn(car)
    except Exception as e: ok, note = False, f"runner error: {e!r}"
    return ok, note


def t01(c):
    st, _ = c.http("GET", "/"); f1 = c.frame(); c.wait(3); f2 = c.frame()
    if st != 200 or f1 is None or f2 is None: return False, f"GET / -> {st}; telemetry missing or wrong length"
    link_ok = f2["link"] == 4
    wifi_clear = not (f2["fault"] & (1 << 15))
    adv = f2["seq"] != f1["seq"]
    return (link_ok and wifi_clear and adv), f"link={f2['link']} (4=CONNECTED), fault=0x{f2['fault']:04x}, seq {f1['seq']}->{f2['seq']}"
def t02(c):
    notes, ok = [], True
    st, body = c.cmd("ping"); good = st == 200 and len(body) == c.t.FRAME_BYTES; ok &= good; notes.append(f"ping {st} ({len(body)} B)")
    st, _ = c.cmd("stop", 7); ok &= st == 204; notes.append(f"stop {st}")
    for label, arg in (("mode7", 7 | (5 << 3)), ("STOP+throttle", 0 | (3 << 3)), ("moving+throttle0", 1), ("bit7", 0x80 | 9)):
        st, _ = c.cmd("drive", arg); ok &= st == 400; notes.append(f"{label} {st}")
    return ok, ", ".join(notes)
def t03(c):
    c.cmd("stop", 7); c.wait(1.0)
    d0, d1 = c.drive_for("forward", 2)
    ok = d0 is not None and d1 is not None and abs(d1 - d0) <= STILL_MM
    return ok, f"distance {d0}->{d1} mm while disarmed"
def t04(c):
    st, _ = c.cmd("start"); f = c.frame(); owner = c.val(f, "state")
    d0, d1 = c.drive_for("forward", 3); owner_end = c.val(c.frame(), "state")
    ok = st == 204 and owner == 1 and owner_end == 1 and d0 is not None and d1 is not None and (d1 - d0) >= MIN_MOVE_MM
    return ok, f"start {st}, owner {owner}->{owner_end} (1=MANUAL, 2=AUTO), distance {d0}->{d1} mm"
def t05(c):
    c.cmd("start"); m0, m1 = c.drive_for("forward", 1.5)
    moved = m0 is not None and m1 is not None and (m1 - m0) >= MIN_MODE_MM
    st, _ = c.cmd("stop", 7); c.wait(1.5)
    a, b, still = c.still(1.5)
    d0, d1 = c.drive_for("forward", 2)
    ignored = d0 is not None and d1 is not None and abs(d1 - d0) <= STILL_MM
    return (moved and st == 204 and still and ignored), f"moved {m0}->{m1} mm before stop; stop {st}, steady {a}->{b} mm, drive after stop {d0}->{d1} mm"
def t06(c):
    c.cmd("start"); m0, m1 = c.drive_for("forward", 2); c.wait(1.5)
    moved = m0 is not None and m1 is not None and (m1 - m0) >= MIN_MODE_MM
    a, b, still = c.still(1.5)
    return (moved and still), f"moved {m0}->{m1} mm while driving; after the last DRIVE {a}->{b} mm"
def t07(c):
    st1, _ = c.cmd("set_mode", 1); c.wait(3)
    f = c.frame(); owner = c.val(f, "state"); a, b, still = c.still(1.5)
    st2, _ = c.cmd("set_mode", 0); c.wait(3); owner2 = c.val(c.frame(), "state")
    ok = st1 == 204 and owner == 2 and still and st2 == 204 and owner2 == 1
    return ok, f"set_mode auto {st1}, owner {owner} (2=AUTO), steady {a}->{b} mm; set_mode manual {st2}, owner {owner2}"
def t08(c):
    live = c.val(c.frame(), "obstacle_live_cm_x10")
    if live is None: return False, "obstacle_live not published (it appears only after the car has driven)"
    return 30 <= live <= 4000, f"obstacle_live_cm_x10 = {live}"
def t09(c):
    res, ok = [], True
    for mode in ("reverse", "forward_left", "forward_right"):
        c.cmd("stop", 7); c.wait(0.8)
        if c.val(c.frame(), "state") != 1: c.cmd("set_mode", 0); c.wait(1.5)
        c.cmd("start")
        d0, d1 = c.drive_for(mode, 2); owner = c.val(c.frame(), "state")
        gain = None if None in (d0, d1) else abs(d1 - d0)
        res.append(f"{mode} {gain} mm, owner {owner}")
        ok &= gain is not None and gain >= MIN_MODE_MM and owner == 1
    return ok, "; ".join(res) + " (owner 1=MANUAL, 2=AUTO means S5 took over)"
def t10(c):
    st, _ = c.cmd("estop"); c.cmd("start"); d0, d1 = c.drive_for("forward", 2)
    ok = st == 204 and d0 is not None and d1 is not None and abs(d1 - d0) <= STILL_MM
    return ok, f"estop {st}; distance {d0}->{d1} mm; RESET THE CAR NOW"


FUNCS = {"INT-01": t01, "INT-02": t02, "INT-03": t03, "INT-04": t04, "INT-05": t05,
         "INT-06": t06, "INT-07": t07, "INT-08": t08, "INT-09": t09, "INT-10": t10}


def git(repo, *a):
    p = subprocess.run(["git", "-C", repo, *a], capture_output=True, text=True)
    return p.stdout.strip() if p.returncode == 0 else "unknown"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--repo", default="."); ap.add_argument("--host"); ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--tester", default=""); ap.add_argument("--yes", action="store_true")
    ap.add_argument("--include-estop", action="store_true"); ap.add_argument("--only")
    ap.add_argument("--scale", type=float, default=1.0); ap.add_argument("--emit-doc", action="store_true")
    a = ap.parse_args()
    if a.emit_doc: print(md_table()); return 0
    if not a.host: ap.error("--host (car IP) is required")
    tool, toolname = load_tool(os.path.abspath(a.repo))
    c = Car(tool, a.host, a.port, 3.0, a.scale); c.repo = os.path.abspath(a.repo)
    if not a.yes and input("Is the car on a stand with all wheels off the ground? Type yes: ").strip().lower() != "yes":
        print("Not running. Raise the wheels first."); return 2
    sha = git(c.repo, "rev-parse", "--short", "HEAD")
    dirty = "dirty" if git(c.repo, "status", "--porcelain") not in ("", "unknown") else "clean"
    c.outdir = os.path.join(c.repo, "testing", "integration", "logs",
                            datetime.datetime.now().strftime("%Y-%m-%d_%H%M%S") + "_int")
    os.makedirs(c.outdir)
    only = set(a.only.split(",")) if a.only else None
    results = []
    try:
        for case in CASES:
            i = case[0]
            if only and i not in only: continue
            if i == "INT-10" and not a.include_estop: continue
            if i in NEEDS_MANUAL_OWNER:
                if c.val(c.frame(), "state") != 1:
                    print("[INT] note: owner was not MANUAL before", i, "- handing back with SET_MODE manual")
                    c.cmd("set_mode", 0); c.wait(1.5)
                c.cmd("stop", 7); c.wait(0.5)
            ok, n = run_t(c, i, FUNCS[i])
            res = "PASS" if ok else "FAIL"
            print(f"[INT] {i} {res}  {n}"); results.append((i, res, " ".join(str(n).split())[:300]))
    finally:
        try:
            c.cmd("stop", 7)
            if c.val(c.frame(), "state") == 2: c.cmd("set_mode", 0)
        except Exception: pass
    date = datetime.date.today().isoformat(); who = a.tester or "?"
    rel = os.path.relpath(c.outdir, c.repo).replace(os.sep, "/")
    rows = [f"| {date} | {i} | `{sha}` | {who} | {r} | `{rel}/results.json` | {n} |" for i, r, n in results]
    json.dump({"commit": sha, "tree": dirty, "host": a.host, "tool": toolname, "results": results},
              open(os.path.join(c.outdir, "results.json"), "w"), indent=1)
    open(os.path.join(c.outdir, "rows.md"), "w").write("\n".join(rows) + "\n")
    p = sum(r == "PASS" for _, r, _ in results); fl = sum(r == "FAIL" for _, r, _ in results)
    print(f"\n[INT] SUMMARY {p} passed, {fl} failed  commit {sha} ({dirty})")
    print(f"Rows to paste into TEST_LOG.md: {rel}/rows.md")
    return 1 if fl else 0


if __name__ == "__main__":
    sys.exit(main())