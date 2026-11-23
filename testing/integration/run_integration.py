#!/usr/bin/env python3
"""INF2004 group integration test runner (laptop side, no firmware changes).

Drives the car's REST interface through tools/wifi_mqtt_tool.py (the same tool
S1-I07 uses), checks the replies automatically, and walks the operator through
the physical checks. Results are written to a log and as rows for
testing/integration/TEST_LOG.md. It never edits TEST_LOG.md or commits.

  python testing/integration/run_integration.py --repo . --host 192.168.x.x --tester raidev
Options:
  --manual            also run the prompted physical tests (INT-13 .. INT-22)
  --include-estop     also send ESTOP (latches the car until it is reset)
  --suite PATH        run INT-10 with PATH/run_repo_tests.py host
  --car-log FILE      validate a saved car TEST=1 capture (INT-11)
  --remote-log FILE   validate a saved remote TEST=1 capture (INT-12)
  --only INT-05,INT-07  run only these IDs
  --emit-doc          print the test-case table as Markdown and exit
"""
import argparse, datetime, json, os, re, subprocess, sys, time

AUTO, MANUAL = "auto", "manual"
CASES = [
 ("INT-03", AUTO, "Laptop reaches the car REST server", "IF-06, IF-07",
  "`rest-status --host <ip>`", "Command succeeds and prints a status"),
 ("INT-04", AUTO, "Telemetry frames keep arriving and advance", "IF-06",
  "`rest-telemetry` twice, 2.5 s apart", "Both replies non-empty; second differs from first (seq or distance moved)"),
 ("INT-05", AUTO, "PING is answered with a telemetry frame", "IF-07",
  "`rest-cmd ping`", "HTTP 200 and a frame in the reply"),
 ("INT-06", AUTO, "Valid STOP reaches the controller", "IF-07",
  "`rest-cmd stop --arg 7`", "HTTP 204"),
 ("INT-07", AUTO, "Malformed DRIVE is rejected and nothing moves", "IF-07",
  "DRIVE args: mode 7; STOP with throttle; mode 1 with throttle 0; bit 7 set", "Each answered HTTP 400; telemetry still advances afterwards"),
 ("INT-08", AUTO, "Valid DRIVE accepted, then STOP (wheels raised)", "IF-07, controller, S2",
  "DRIVE mode 1 throttle 1, wait 1 s, STOP", "DRIVE answered 200 or 204, STOP answered 204; operator confirms wheels turned then stopped"),
 ("INT-09", AUTO, "ESTOP accepted and latches (opt-in, needs car reset afterwards)", "IF-07, IF-08",
  "`rest-cmd estop`", "HTTP 204; a later DRIVE has no effect on the wheels until the car is reset"),
 ("INT-10", AUTO, "Host regression suite (13 harnesses, protocol selftest)", "all host logic",
  "`run_repo_tests.py host --repo <repo>`", "Exit code 0, 16 top-level results pass"),
 ("INT-11", AUTO, "Car TEST=1 capture shows subsystem1 27 passed, 0 failed", "S1",
  "`run_repo_tests.py pico-log --role car --log <file>`", "Exit code 0"),
 ("INT-12", AUTO, "Remote TEST=1 capture shows subsystem1 26 passed, 0 failed", "S1",
  "`run_repo_tests.py pico-log --role remote --log <file>`", "Exit code 0, capture shows link CONNECTED first"),
 ("INT-13", MANUAL, "Remote START arms the car and tilts drive the right modes", "IF-07, remote IMU, S2",
  "Wheels raised. Power car, then remote. Press START, tilt through all 7 modes, small then large", "Car logs MANUAL armed by START; Mode follows each tilt; throttle rises with tilt; wheel directions match the mode"),
 ("INT-14", MANUAL, "STOP and ESTOP stop the wheels, including during AUTO", "IF-07, IF-08, IF-09",
  "Wheels raised. Dashboard STOP while driving; STOP during an AUTO run; ESTOP while driving", "Wheels stop at once; STOP cancels AUTO; ESTOP latches until car reset"),
 ("INT-15", MANUAL, "Remote power loss stops the car", "IF-07",
  "Drive from the remote, unplug it", "Wheels stop within 1 s of the last DRIVE"),
 ("INT-16", MANUAL, "Hotspot loss stops the car and both boards reconnect", "IF-08",
  "Drive, switch hotspot off for 20 s, switch on", "Wheels stop at once; both boards report reconnects=1; car comes back DISARMED"),
 ("INT-17", MANUAL, "AUTO takeover and handback", "IF-09, IF-07",
  "Wheels raised. Drive at an obstacle with the remote", "Car MANUAL -> AUTO takeover; remote DRIVE paused; handback to MANUAL; remote needs neutral then a fresh command"),
 ("INT-18", MANUAL, "Obstacle under 20 cm requests a stop that reaches the wheels", "IF-09, S5, S2",
  "Wheels raised. Drive forward, put a board 15 cm in front of the sensor", "S5 stop request logged; both wheels stop; no restart until a new command"),
 ("INT-19", MANUAL, "Encoder stall stops the car", "IF-09, S5, S2",
  "Wheels raised. Hold one wheel still during motion", "Motors stop after 750 ms without encoder progress; AUTO does not continue"),
 ("INT-20", MANUAL, "Left-side bypass completes (5 runs)", "IF-09, S5, S2, S1",
  "Floor, fixed obstacle, marked line, operator at power cutoff. Record offset and heading each run", "At least 4 of 5 complete; final path offset <= 5 cm; heading error <= 10 deg (proposed limits, team to agree)"),
 ("INT-21", MANUAL, "Right-side bypass completes (5 runs)", "IF-09, S5, S2, S1",
  "As INT-20, obstacle on the other side", "As INT-20"),
 ("INT-22", MANUAL, "Blocked route or avoidance fault stops the car and hands control back", "IF-09",
  "Floor. Block both sides of the obstacle", "Car stops safely, no collision, control returns to MANUAL DISARMED; remote needs neutral then a fresh command"),
]

def md_table():
    out = ["| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |",
           "|---|---|---|---|---|---|"]
    for i, m, what, ifc, how, exp in CASES:
        out.append(f"| {i} | {what} | {ifc} | {m} | {how} | {exp} |")
    return "\n".join(out)

STATUS_RE = re.compile(r"(?<![\d.])([1-5]\d\d)(?![\d.])")

class Ctx:
    pass

def run(cmd, timeout=20):
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return p.returncode, (p.stdout or "") + (p.stderr or "")
    except subprocess.TimeoutExpired:
        return 124, "timeout after %ds" % timeout
    except OSError as e:
        return 127, str(e)

def tool(c, *args):
    return run([sys.executable, c.tool, *args, "--host", c.host])

def status(c, out):
    m = STATUS_RE.search(out.replace(c.host, ""))
    return int(m.group(1)) if m else None

def seq_of(out):
    m = re.search(r"seq\D{0,3}(\d+)", out)
    return int(m.group(1)) if m else None

def cmd(c, name, *extra):
    rc, out = tool(c, "rest-cmd", name, *extra)
    return rc, out, status(c, out)

def t_int03(c):
    rc, out = tool(c, "rest-status")
    return (rc == 0 and out.strip() != ""), out
def t_int04(c):
    rc1, a = tool(c, "rest-telemetry"); time.sleep(2.5); rc2, b = tool(c, "rest-telemetry")
    ok = rc1 == 0 and rc2 == 0 and a.strip() and b.strip() and (a != b)
    s1, s2 = seq_of(a), seq_of(b)
    if s1 is not None and s2 is not None: ok = ok and s2 > s1
    return bool(ok), f"first: {a}\nsecond: {b}"
def t_int05(c):
    rc, out, st = cmd(c, "ping"); return st == 200 and len(out.strip()) > 3, out
def t_int06(c):
    rc, out, st = cmd(c, "stop", "--arg", "7"); return st == 204, out
def t_int07(c):
    bad = {"mode 7": 7, "STOP+throttle": 8, "mode1 throttle0": 1, "bit7 set": 128 | 9}
    notes, ok = [], True
    for name, arg in bad.items():
        rc, out, st = cmd(c, "drive", "--arg", str(arg))
        notes.append(f"{name} arg={arg}: status={st}")
        ok = ok and st == 400
    ok = ok and t_int04(c)[0]
    return ok, "\n".join(notes)
def t_int08(c):
    if not ask_yes("Wheels raised and chassis secure? [y/n] "): return None, "operator declined"
    rc, out, st = cmd(c, "drive", "--arg", str(1 | (1 << 3)))
    time.sleep(1.0)
    rc2, out2, st2 = cmd(c, "stop", "--arg", "7")
    seen = ask_yes("Did the wheels turn and then stop? [y/n] ")
    return (st in (200, 204) and st2 == 204 and seen), f"drive: {out}\nstop: {out2}"
def t_int09(c):
    if not c.estop: return None, "skipped (use --include-estop)"
    rc, out, st = cmd(c, "estop")
    return st == 204, out
def t_int10(c):
    if not c.suite: return None, "skipped (use --suite)"
    rc, out = run([sys.executable, os.path.join(c.suite, "run_repo_tests.py"), "host", "--repo", c.repo,
                   "--out", os.path.join(c.outdir, "host_suite")], timeout=600)
    return rc == 0, out[-2000:]
def pico(c, role, log):
    if not log: return None, f"skipped (use --{role}-log)"
    if not c.suite: return None, "skipped (needs --suite)"
    rc, out = run([sys.executable, os.path.join(c.suite, "run_repo_tests.py"), "pico-log", "--role", role,
                   "--log", log, "--out", os.path.join(c.outdir, f"{role}_log_check")])
    return rc == 0, out[-2000:]
def t_int11(c): return pico(c, "car", c.car_log)
def t_int12(c): return pico(c, "remote", c.remote_log)

AUTO_FUNCS = {"INT-03": t_int03, "INT-04": t_int04, "INT-05": t_int05, "INT-06": t_int06, "INT-07": t_int07,
              "INT-08": t_int08, "INT-09": t_int09, "INT-10": t_int10, "INT-11": t_int11, "INT-12": t_int12}

def ask_yes(q):
    return input(q).strip().lower().startswith("y")

def manual(case):
    i, _, what, ifc, how, exp = case
    print(f"\n=== {i}: {what}\nSteps   : {how}\nExpected: {exp}")
    while True:
        v = input("Result [p]ass / [f]ail / [s]kip: ").strip().lower()[:1]
        if v in ("p", "f", "s"): break
    note = input("Note (measurements, what happened): ").strip()
    return {"p": True, "f": False, "s": None}[v], note

def git(repo, *a):
    rc, out = run(["git", "-C", repo, *a]); return out.strip() if rc == 0 else "unknown"

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--repo", default="."); ap.add_argument("--host"); ap.add_argument("--tester", default="")
    ap.add_argument("--manual", action="store_true"); ap.add_argument("--include-estop", action="store_true")
    ap.add_argument("--suite"); ap.add_argument("--car-log"); ap.add_argument("--remote-log")
    ap.add_argument("--only"); ap.add_argument("--emit-doc", action="store_true")
    a = ap.parse_args()
    if a.emit_doc: print(md_table()); return 0
    if not a.host: ap.error("--host (car IP) is required")
    c = Ctx(); c.repo = os.path.abspath(a.repo); c.host = a.host; c.estop = a.include_estop
    c.suite = a.suite; c.car_log = a.car_log; c.remote_log = a.remote_log
    c.tool = os.path.join(c.repo, "tools", "wifi_mqtt_tool.py")
    if not os.path.isfile(c.tool): ap.error("tools/wifi_mqtt_tool.py not found under --repo")
    sha = git(c.repo, "rev-parse", "--short", "HEAD")
    dirty = "dirty" if git(c.repo, "status", "--porcelain") not in ("", "unknown") else "clean"
    stamp = datetime.datetime.now().strftime("%Y-%m-%d_%H%M%S")
    c.outdir = os.path.join(c.repo, "testing", "integration", "logs", f"{stamp}_int")
    os.makedirs(c.outdir)
    only = set(a.only.split(",")) if a.only else None
    results = []
    for case in CASES:
        i, m = case[0], case[1]
        if only and i not in only: continue
        if m == MANUAL and not a.manual: continue
        try:
            ok, note = AUTO_FUNCS[i](c) if m == AUTO else manual(case)
        except Exception as e:
            ok, note = False, f"runner error: {e!r}"
        res = "SKIP" if ok is None else ("PASS" if ok else "FAIL")
        print(f"[INT] {i} {res}"); results.append((i, res, " ".join(str(note).split())[:300]))
    date = datetime.date.today().isoformat(); who = a.tester or "?"
    rel = os.path.relpath(c.outdir, c.repo).replace(os.sep, "/")
    rows = [f"| {date} | {i} | `{sha}` | {who} | {r} | `{rel}/results.json` | {n} |" for i, r, n in results if r != "SKIP"]
    with open(os.path.join(c.outdir, "results.json"), "w") as f:
        json.dump({"commit": sha, "tree": dirty, "host": c.host, "results": results}, f, indent=1)
    with open(os.path.join(c.outdir, "rows.md"), "w") as f: f.write("\n".join(rows) + "\n")
    p = sum(r == "PASS" for _, r, _ in results); fl = sum(r == "FAIL" for _, r, _ in results)
    print(f"\n[INT] SUMMARY {p} passed, {fl} failed, {len(results)-p-fl} skipped  commit {sha} ({dirty})")
    print(f"Rows to paste into TEST_LOG.md: {rel}/rows.md")
    return 1 if fl else 0

if __name__ == "__main__":
    sys.exit(main())
