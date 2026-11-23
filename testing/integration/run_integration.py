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
  --include-estop   also run INT-31 (ESTOP latches; the car needs a reset after)
  --obstacle        also run INT-32 (put a board 10-19 cm in front of the sensor first)
  --manual          also run the prompted physical tests (INT-13 .. INT-22)
  --suite PATH      run INT-10 with PATH/run_repo_tests.py host
  --only INT-26,INT-28   run only these IDs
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

AUTO, MANUAL = "auto", "manual"
# id, method, what, interfaces, how, expected, note ("" = active)
CASES = [
 ("INT-03", AUTO, "Laptop reaches the car REST server", "IF-06, IF-07", "`rest-status`", "HTTP 200", "Superseded by INT-23 (it called a tool that is not on this branch)."),
 ("INT-04", AUTO, "Telemetry frames keep arriving and advance", "IF-06", "`rest-telemetry` twice", "second frame differs", "Superseded by INT-23."),
 ("INT-05", AUTO, "PING is answered with a telemetry frame", "IF-07", "`rest-cmd ping`", "HTTP 200 and a frame", "Superseded by INT-24."),
 ("INT-06", AUTO, "Valid STOP reaches the controller", "IF-07", "`rest-cmd stop --arg 7`", "HTTP 204", "Superseded by INT-24."),
 ("INT-07", AUTO, "Malformed DRIVE is rejected and nothing moves", "IF-07", "four bad DRIVE args", "HTTP 400 each", "Superseded by INT-24 and INT-25."),
 ("INT-08", AUTO, "Valid DRIVE accepted, then STOP (wheels raised)", "IF-07, controller, S2", "DRIVE then STOP", "204 then 204", "Superseded by INT-26 and INT-28."),
 ("INT-09", AUTO, "ESTOP accepted and latches", "IF-07, IF-08", "`rest-cmd estop`", "HTTP 204", "Superseded by INT-31."),
 ("INT-10", AUTO, "Host regression suite (13 harnesses, protocol selftest)", "all host logic", "`run_repo_tests.py host --repo <repo>`", "exit code 0, 16 top-level results pass", ""),
 ("INT-11", AUTO, "Car TEST=1 capture shows subsystem1 27 passed, 0 failed", "S1", "`pico-log --role car`", "exit code 0", "Retired: this is subsystem 1 evidence and belongs in `testing/subsystem1/TEST_LOG.md`."),
 ("INT-12", AUTO, "Remote TEST=1 capture shows subsystem1 26 passed, 0 failed", "S1", "`pico-log --role remote`", "exit code 0", "Retired: subsystem 1 evidence, as INT-11."),
 ("INT-13", MANUAL, "Remote START arms the car and tilts drive the right modes", "IF-07, remote IMU, S2", "Wheels raised. Power car, then remote. Press START, tilt through all 7 modes, small then large", "Car logs MANUAL armed by START; Mode follows each tilt; throttle rises with tilt; wheel directions match the mode", ""),
 ("INT-14", MANUAL, "STOP and ESTOP stop the wheels, including during AUTO", "IF-07, IF-08, IF-09", "Wheels raised. Dashboard STOP while driving; STOP during an AUTO run; ESTOP while driving", "Wheels stop at once; STOP cancels AUTO; ESTOP latches until car reset", ""),
 ("INT-15", MANUAL, "Remote power loss stops the car", "IF-07", "Drive from the remote, unplug it", "Wheels stop within 1 s of the last DRIVE", ""),
 ("INT-16", MANUAL, "Hotspot loss stops the car and both boards reconnect", "IF-08", "Drive, switch hotspot off for 20 s, switch on", "Wheels stop at once; both boards report reconnects=1; car comes back DISARMED", ""),
 ("INT-17", MANUAL, "AUTO takeover and handback", "IF-09, IF-07", "Wheels raised. Drive at an obstacle with the remote", "Car MANUAL -> AUTO takeover; remote DRIVE paused; handback to MANUAL; remote needs neutral then a fresh command", ""),
 ("INT-18", MANUAL, "Obstacle under 20 cm requests a stop that reaches the wheels", "IF-09, S5, S2", "Wheels raised. Drive forward, put a board 15 cm in front of the sensor", "S5 stop request logged; both wheels stop; no restart until a new command", ""),
 ("INT-19", MANUAL, "Encoder stall stops the car", "IF-09, S5, S2", "Wheels raised. Hold one wheel still during motion", "Motors stop after 750 ms without encoder progress; AUTO does not continue", ""),
 ("INT-20", MANUAL, "Left-side bypass completes (5 runs)", "IF-09, S5, S2, S1", "Floor, fixed obstacle, marked line, operator at power cutoff. Record offset and heading each run", "At least 4 of 5 complete; final path offset <= 5 cm; heading error <= 10 deg (proposed limits, team to agree)", ""),
 ("INT-21", MANUAL, "Right-side bypass completes (5 runs)", "IF-09, S5, S2, S1", "As INT-20, obstacle on the other side", "As INT-20", ""),
 ("INT-22", MANUAL, "Blocked route or avoidance fault stops the car and hands control back", "IF-09", "Floor. Block both sides of the obstacle", "Car stops safely, no collision, control returns to MANUAL DISARMED; remote needs neutral then a fresh command", ""),
 ("INT-23", AUTO, "Car is on the network and its telemetry is alive", "IF-06, S1", "GET `/` and `/telemetry` over 3 s", "HTTP 200; frame is 19 bytes; link CONNECTED; WiFi-loss bit clear; `seq` advances", ""),
 ("INT-24", AUTO, "Command rules hold over REST: PING 200 with a frame, STOP 204, malformed DRIVE 400", "IF-07", "PING, STOP, then DRIVE with mode 7, STOP+throttle, moving+throttle 0, bit 7 set", "200 + 19-byte frame; 204; 400 for each bad DRIVE", ""),
 ("INT-25", AUTO, "A disarmed car ignores DRIVE", "IF-07, controller, S2", "STOP (disarms), then DRIVE forward for 2 s", "distance_mm changes by at most 10 mm", ""),
 ("INT-26", AUTO, "START arms the car and DRIVE reaches the wheels (command to motor to encoder to telemetry)", "IF-07, controller, S2, IF-06", "START, then DRIVE forward every 0.25 s for 3 s, read distance_mm before and after", "START 204; owner MANUAL; distance_mm rises by at least 30 mm", ""),
 ("INT-27", AUTO, "Every DRIVE mode moves the wheels", "IF-07, controller, S2, IF-06", "Armed car. Each of reverse, spin_left, spin_right, forward_left, forward_right for 2 s", "distance_mm rises by at least 10 mm in each mode", "Retired: spins cancel out in the distance counter, and S5 took the car over to AUTO during the first runs. Replaced by INT-34."),
 ("INT-28", AUTO, "STOP halts the wheels and disarms", "IF-07, controller, S2", "While driving, send STOP; wait 1.5 s; read distance twice 1.5 s apart; then DRIVE without START", "distance steady within 10 mm; the later DRIVE does not move the wheels", ""),
 ("INT-29", AUTO, "Command silence stops the wheels (700 ms DRIVE timeout)", "IF-07, controller, S2", "Drive 2 s, then send nothing", "distance steady within 10 mm over the 1.5 s that starts 1.5 s after the last DRIVE", ""),
 ("INT-30", AUTO, "SET_MODE changes the car owner reported in telemetry, and the motors stop", "IF-07, controller, IF-06", "SET_MODE auto, then SET_MODE manual", "state AUTO within 3 s with distance steady; then state MANUAL", ""),
 ("INT-31", AUTO, "ESTOP latches: the car refuses START and DRIVE afterwards (opt-in)", "IF-07, IF-08", "ESTOP, then START and DRIVE for 2 s", "ESTOP 204; distance steady; reset the car afterwards", ""),
 ("INT-32", AUTO, "Obstacle in front: S5 detection reaches the controller and telemetry (opt-in)", "IF-09, S5, S2, IF-06", "Board 10-19 cm in front of the sensor. SET_MODE auto, then arm", "live range under 200 (x10); obstacle_status leaves IDLE within 15 s; STOP then holds the wheels still", ""),
 ("INT-33", AUTO, "Ultrasonic reading reaches the telemetry frame", "IF-09, S5, IF-06", "Read obstacle_live_cm_x10 from `/telemetry`", "present bit set and value between 30 and 4000 (3 cm to 400 cm)", ""),
 ("INT-34", AUTO, "Reverse, forward_left and forward_right move the wheels and the car stays in MANUAL", "IF-07, controller, S2, S5, IF-06", "Armed car, 1 m clear in front and at the sides. Each mode for 2 s", "distance_mm rises by at least 10 mm in each mode; owner is still MANUAL after each", ""),
]

def md_table():
    out = ["| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |",
           "|---|---|---|---|---|---|"]
    for i, m, what, ifc, how, exp, note in CASES:
        w = f"**{note.split(':')[0].rstrip('.')}** ({what})" if note.startswith(("Superseded", "Retired")) else what
        if note.startswith("Retired:"):
            w = f"**Retired** ({note.split(': ',1)[1].rstrip('.')}): {what}"
        elif note.startswith("Superseded"):
            w = f"**{note.rstrip('.')}** {what}"
        out.append(f"| {i} | {w} | {ifc} | {m} | {how} | {exp} |")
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
        st, body = s.http("POST", "/cmd", s.t.pack_command(name, s.seq, arg))
        return st, body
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

def t23(c):
    st, _ = c.http("GET", "/"); f1 = c.frame(); c.wait(3); f2 = c.frame()
    if st != 200 or f1 is None or f2 is None: return False, f"GET / -> {st}; telemetry missing or wrong length"
    link_ok = f2["link"] == 4
    wifi_clear = not (f2["fault"] & (1 << 15))
    adv = f2["seq"] != f1["seq"]
    return (link_ok and wifi_clear and adv), f"link={f2['link']} (4=CONNECTED), fault=0x{f2['fault']:04x}, seq {f1['seq']}->{f2['seq']}"
def t24(c):
    notes, ok = [], True
    st, body = c.cmd("ping"); good = st == 200 and len(body) == c.t.FRAME_BYTES; ok &= good; notes.append(f"ping {st} ({len(body)} B)")
    st, _ = c.cmd("stop", 7); ok &= st == 204; notes.append(f"stop {st}")
    for label, arg in (("mode7", 7 | (5 << 3)), ("STOP+throttle", 0 | (3 << 3)), ("moving+throttle0", 1), ("bit7", 0x80 | 9)):
        st, _ = c.cmd("drive", arg); ok &= st == 400; notes.append(f"{label} {st}")
    return ok, ", ".join(notes)
def t25(c):
    c.cmd("stop", 7); c.wait(1.0)
    d0, d1 = c.drive_for("forward", 2)
    ok = d0 is not None and d1 is not None and abs(d1 - d0) <= STILL_MM
    return ok, f"distance {d0}->{d1} mm while disarmed"
def t26(c):
    st, _ = c.cmd("start"); f = c.frame(); owner = c.val(f, "state")
    d0, d1 = c.drive_for("forward", 3); owner_end = c.val(c.frame(), "state")
    ok = st == 204 and owner == 1 and owner_end == 1 and d0 is not None and d1 is not None and (d1 - d0) >= MIN_MOVE_MM
    return ok, f"start {st}, owner {owner}->{owner_end} (1=MANUAL, 2=AUTO), distance {d0}->{d1} mm"
def t27(c):
    c.cmd("start"); res, ok = [], True
    for mode in ("reverse", "spin_left", "spin_right", "forward_left", "forward_right"):
        d0, d1 = c.drive_for(mode, 2); gain = None if None in (d0, d1) else abs(d1 - d0)
        res.append(f"{mode} {gain}"); ok &= gain is not None and gain >= MIN_MODE_MM
        c.cmd("stop", 7); c.wait(0.8); c.cmd("start")
    return ok, "mm gained: " + ", ".join(res)
def t28(c):
    c.cmd("start"); m0, m1 = c.drive_for("forward", 1.5)
    moved = m0 is not None and m1 is not None and (m1 - m0) >= MIN_MODE_MM
    st, _ = c.cmd("stop", 7); c.wait(1.5)
    a, b, still = c.still(1.5)
    d0, d1 = c.drive_for("forward", 2)
    ignored = d0 is not None and d1 is not None and abs(d1 - d0) <= STILL_MM
    return (moved and st == 204 and still and ignored), f"moved {m0}->{m1} mm before stop; stop {st}, steady {a}->{b} mm, drive after stop {d0}->{d1} mm"
def t29(c):
    c.cmd("start"); m0, m1 = c.drive_for("forward", 2); c.wait(1.5)
    moved = m0 is not None and m1 is not None and (m1 - m0) >= MIN_MODE_MM
    a, b, still = c.still(1.5)
    return (moved and still), f"moved {m0}->{m1} mm while driving; after the last DRIVE {a}->{b} mm"
def t30(c):
    st1, _ = c.cmd("set_mode", 1); c.wait(3)
    f = c.frame(); owner = c.val(f, "state"); a, b, still = c.still(1.5)
    st2, _ = c.cmd("set_mode", 0); c.wait(3); owner2 = c.val(c.frame(), "state")
    ok = st1 == 204 and owner == 2 and still and st2 == 204 and owner2 == 1
    return ok, f"set_mode auto {st1}, owner {owner} (2=AUTO), steady {a}->{b} mm; set_mode manual {st2}, owner {owner2}"
def t31(c):
    st, _ = c.cmd("estop"); c.cmd("start"); d0, d1 = c.drive_for("forward", 2)
    ok = st == 204 and d0 is not None and d1 is not None and abs(d1 - d0) <= STILL_MM
    return ok, f"estop {st}; distance {d0}->{d1} mm; RESET THE CAR NOW"
def t32(c):
    f = c.frame(); live = c.val(f, "obstacle_live_cm_x10")
    if live is None or live >= 200: return False, f"precondition failed: live range {live} (x10 cm), board not 10-19 cm in front"
    c.cmd("set_mode", 1); c.wait(1); c.cmd("set_mode", 2)
    seen, end = None, time.time() + 15 * c.scale
    while time.time() < end:
        s = c.val(c.frame(), "obstacle_status")
        if s not in (None, 0): seen = s; break
        time.sleep(0.5)
    c.cmd("stop", 7); c.wait(1.5); a, b, still = c.still(1.5)
    names = getattr(c.t, "OBSTACLE_STATUS_NAMES", [])
    label = names[seen] if seen is not None and seen < len(names) else seen
    return (seen is not None and still), f"live range {live} (x10 cm); obstacle_status {label}; after STOP {a}->{b} mm"
def t33(c):
    live = c.val(c.frame(), "obstacle_live_cm_x10")
    if live is None: return False, "obstacle_live not published (check BENCH_WIFI_ENABLE and that Buddy 5 is running)"
    return 30 <= live <= 4000, f"obstacle_live_cm_x10 = {live}"
def t10(c):
    if not c.suite: return None, "skipped (use --suite)"
    p = subprocess.run([sys.executable, os.path.join(c.suite, "run_repo_tests.py"), "host", "--repo", c.repo,
                        "--out", os.path.join(c.outdir, "host_suite")], capture_output=True, text=True, timeout=900)
    return p.returncode == 0, (p.stdout + p.stderr)[-1500:]

def t34(c):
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

FUNCS = {"INT-10": t10, "INT-23": t23, "INT-24": t24, "INT-25": t25, "INT-26": t26, "INT-27": t27,
         "INT-28": t28, "INT-29": t29, "INT-34": t34, "INT-30": t30, "INT-31": t31, "INT-32": t32, "INT-33": t33}

def manual(case):
    i, _, what, ifc, how, exp, _n = case
    print(f"\n=== {i}: {what}\nSteps   : {how}\nExpected: {exp}")
    while True:
        v = input("Result [p]ass / [f]ail / [s]kip: ").strip().lower()[:1]
        if v in ("p", "f", "s"): break
    return {"p": True, "f": False, "s": None}[v], input("Note (measurements, what happened): ").strip()

def git(repo, *a):
    p = subprocess.run(["git", "-C", repo, *a], capture_output=True, text=True)
    return p.stdout.strip() if p.returncode == 0 else "unknown"

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--repo", default="."); ap.add_argument("--host"); ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--tester", default=""); ap.add_argument("--yes", action="store_true")
    ap.add_argument("--manual", action="store_true"); ap.add_argument("--include-estop", action="store_true")
    ap.add_argument("--obstacle", action="store_true"); ap.add_argument("--suite"); ap.add_argument("--only")
    ap.add_argument("--scale", type=float, default=1.0); ap.add_argument("--emit-doc", action="store_true")
    a = ap.parse_args()
    if a.emit_doc: print(md_table()); return 0
    if not a.host: ap.error("--host (car IP) is required")
    tool, toolname = load_tool(os.path.abspath(a.repo))
    c = Car(tool, a.host, a.port, 3.0, a.scale); c.repo = os.path.abspath(a.repo); c.suite = a.suite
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
            i, m, note = case[0], case[1], case[6]
            if note or (only and i not in only): continue
            if m == MANUAL and not a.manual: continue
            if i == "INT-31" and not a.include_estop: continue
            if i == "INT-32" and not a.obstacle: continue
            if m == AUTO and i in ("INT-25", "INT-26", "INT-28", "INT-29", "INT-30", "INT-34"):
                if c.val(c.frame(), "state") != 1:
                    print("[INT] note: owner was not MANUAL before", i, "- handing back with SET_MODE manual")
                    c.cmd("set_mode", 0); c.wait(1.5)
                c.cmd("stop", 7); c.wait(0.5)
            ok, n = run_t(c, i, FUNCS[i]) if m == AUTO else manual(case)
            res = "SKIP" if ok is None else ("PASS" if ok else "FAIL")
            print(f"[INT] {i} {res}  {n}"); results.append((i, res, " ".join(str(n).split())[:300]))
    finally:
        try:
            c.cmd("stop", 7)
            if c.val(c.frame(), "state") == 2: c.cmd("set_mode", 0)
        except Exception: pass
    date = datetime.date.today().isoformat(); who = a.tester or "?"
    rel = os.path.relpath(c.outdir, c.repo).replace(os.sep, "/")
    rows = [f"| {date} | {i} | `{sha}` | {who} | {r} | `{rel}/results.json` | {n} |" for i, r, n in results if r != "SKIP"]
    json.dump({"commit": sha, "tree": dirty, "host": a.host, "tool": toolname, "results": results},
              open(os.path.join(c.outdir, "results.json"), "w"), indent=1)
    open(os.path.join(c.outdir, "rows.md"), "w").write("\n".join(rows) + "\n")
    p = sum(r == "PASS" for _, r, _ in results); fl = sum(r == "FAIL" for _, r, _ in results)
    print(f"\n[INT] SUMMARY {p} passed, {fl} failed, {len(results)-p-fl} skipped  commit {sha} ({dirty})")
    print(f"Rows to paste into TEST_LOG.md: {rel}/rows.md")
    return 1 if fl else 0

if __name__ == "__main__":
    sys.exit(main())
