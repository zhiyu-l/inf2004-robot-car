#!/usr/bin/env python3
"""
pico_dashboard.py - one window for the car and the remote Pico W.

Replaces the terminal routine of reading IPs out of netlog_listen.py,
editing config/wifi_secrets.h and guessing which Pico is where:

  * Car and Remote cards: IP, last heard, WiFi and link state, REST state,
    who the remote is talking to, restarts and lost packets.  Filled live
    from the NETLOG wireless console (UDP 5140) and the car's discovery
    beacon (UDP 5141).
  * IP check banner: red when the remote is talking to an address that is
    not the car, with the fix (and copy buttons) in plain words.
  * Car state bar: owner (MANUAL / AUTO), ARMED / DISARMED, ESTOP and what
    to press next, read from the car's own console lines.
  * Laptop -> car controls: START, STOP [Space], ESTOP [Esc], Go AUTO
    (SET_MODE AUTO then ARM) and Back to MANUAL.  Buttons that the car
    would ignore right now are greyed out, and every command reports
    whether the car actually acted on it (204 only means "queued").
    Laptop driving: hold a pad button or the arrow / WASD keys; release
    stops.  The remote must be off: the car obeys the latest DRIVE.
    "Show advanced": status, telemetry (once or live), PING, AUTO / ARM
    on their own and copy buttons for the official builds.
  * Console: both Picos' output merged, colour-coded and filterable, plus a
    line for everything the dashboard itself sends.  Routine chatter is
    hidden by default; "key events only" leaves mode changes, AUTO runs
    and errors (errors in red).  Save to a file.
  * Layout: drag the bars between the sections (and between Car|Remote,
    Controls|Telemetry) to resize them.  Each section re-arranges itself
    to fit: one column, then side-by-side columns, then wrapped, and a
    section can't be dragged smaller than its most compact layout, so
    nothing is cut off.  The console always keeps about 8 lines.  Only if
    the screen is too short for all of that does a section get a small
    scrollbar.  "Compact top" squeezes the top sections to give the
    console the most room; "Reset layout" puts everything back.  Window
    size and bar positions are remembered in ~/.pico_dashboard_layout.json
    (--reset-layout forgets them).

Run on a laptop joined to the same hotspot as the Picos:

    python tools/pico_dashboard.py

Only the Python standard library is used (Tkinter ships with Python on
Windows).  Close tools/netlog_listen.py first: only one program can own
UDP port 5140.  Start the dashboard before powering the Picos to catch
their boot lines (it still works if started later, with fewer details).

First run on Windows: allow Python through the firewall when asked
("Private networks"), or no packets will arrive.

The bit layouts and packet parsing are imported from netlog_listen.py and
wifi_mqtt_tool.py, so there is still only one copy of each.
"""

import argparse
import collections
import datetime
import json
import os
import queue
import re
import socket
import sys
import threading
import time
import urllib.error
import urllib.request

import tkinter as tk
from tkinter import filedialog, ttk

TOOL_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TOOL_DIR)
import netlog_listen as nl      # noqa: E402  parse_packet, handle
import wifi_mqtt_tool as wt     # noqa: E402  pack_command, unpack_bits, ...

NETLOG_PORT = nl.DEFAULT_PORT   # NETLOG_PORT in netlog_utk.h
BEACON_PORT = 5141              # REST_DISC_PORT in rest_utk.h
BEACON_ID = 22                  # REST_DISC_ID: the whole 1-byte beacon
REST_PORT = 8080                # REST_PORT in wifi_secrets.h
STALE_S = 3.0                   # "last heard" older than this = offline
REST_TIMEOUT_S = 3.0
SECRETS_PATH = os.path.join(TOOL_DIR, "..", "config", "wifi_secrets.h")
# Official builds (README section 4).  PICO_SDK_PATH comes from your shell.
REMOTE_BUILD = ("make -j8 WIFI=cyw43 NET=lwip MQTT=0 REST=client WIFI_ONLY=1 "
                "REMOTE_DRIVE_TEST=0 TEST=0 SMP=0")
CAR_BUILD = ("make -j8 WIFI=cyw43 NET=lwip MQTT=0 REST=server WIFI_ONLY=0 "
             "REMOTE_DRIVE_TEST=1 TEST=0 SMP=0")
# The car stops if no DRIVE arrives for 700 ms (ROBOT_CMD_TIMEOUT_MS), so
# "hold to drive" resends well inside that.
DRIVE_RESEND_MS = 250
DRIVE_TIMEOUT_S = 0.6   # a DRIVE older than this is useless (car stops at 0.7 s)
MAX_CONSOLE_LINES = 5000
# Window size and divider positions, saved on close and restored next run.
# Kept in your home folder, not the repo, so git never sees it.
LAYOUT_FILE = os.path.join(os.path.expanduser("~"), ".pico_dashboard_layout.json")
SASH = dict(sashwidth=7, sashrelief="raised", sashpad=1, bd=0, opaqueresize=True)

# Colours (dark console, light window).
COL = {
    "car": "#4fc3f7", "remote": "#ffb74d", "other": "#ce93d8",
    "dash": "#a5d6a7", "note": "#ff6b6b", "time": "#78909c",
    "console_bg": "#1e1e1e", "console_fg": "#d4d4d4",
    "ok": "#2e7d32", "warn": "#ef6c00", "bad": "#c62828", "wait": "#546e7a",
    "online": "#2e7d32", "offline": "#9e9e9e",
}
FONT_MONO = ("Consolas", 10) if os.name == "nt" else ("DejaVu Sans Mono", 10)


# ---------------------------------------------------------------------------
#  What we know about each Pico
# ---------------------------------------------------------------------------

class Pico:
    """Live state of one Pico, rebuilt from its console lines."""

    def __init__(self, name):
        self.name = name
        self.ip = None              # from NETLOG packets / beacon
        self.last_heard = None      # time.time() of the last packet
        self.restarts = 0
        self.lost_packets = 0
        self.dropped_bytes = 0
        self.reset_boot()

    def reset_boot(self):
        """Forget everything that only holds until the next reboot."""
        self.wifi = "?"             # radio: UP / JOINING / link status text
        self.link = "?"             # subsystem 1 state: CONNECTED, ...
        # car
        self.listening = None       # REST server port, once seen
        self.beacon_line = False    # car printed its "beacon ..." line
        self.last_request = "-"
        # remote
        self.target = None          # car IP the remote is talking to
        self.target_how = ""        # where we learned it
        self.reachable = None       # True / False / None (unknown)
        self.discovery = None       # True once its beacon listener is seen
        self.last_cmd = "-"
        self.last_tel = "-"

    def online(self, now):
        return self.last_heard is not None and now - self.last_heard < STALE_S


# Console lines -> state.  Patterns match the tm_printf() calls in
# cyw43_utk.c, subsystem1.c and rest_utk_*.c.
RE_LINK_UP = re.compile(r"^wifi: link up, ip=(\S+)")
RE_LINK_STATUS = re.compile(r"^wifi: link status -> (\S+)")
RE_JOINING = re.compile(r"^wifi: joining ")
RE_STATE = re.compile(r"^wifi: state \S+ -> (\S+)")
RE_REPORT = re.compile(r"^wifi: ([A-Z_]+) published=")
RE_LISTEN = re.compile(r"^rest: server listening on http://\S+:(\d+)")
RE_BEACON = re.compile(r"^rest: beacon id=\d+ to ")
RE_RX = re.compile(r"^rest: RX (\S+) (\S+) from (\S+) \(\d+ B body\) -> replied (\d+)")
RE_CLIENT = re.compile(r"^rest: client -> http://([\d.]+):")
RE_WAITING = re.compile(r"^rest: client waiting for the car's beacon")
RE_DISC_ON = re.compile(r"^rest: listening for car beacon")
RE_FOUND = re.compile(r"^rest: found car at ([\d.]+)")
RE_REACH = re.compile(r"^rest: server ([\d.]+) (reachable|unreachable)")
RE_TXCMD = re.compile(r"^rest: TX POST /cmd (\S+) seq=(\d+) -> (.*)")
RE_TXFAIL = re.compile(r"^rest: TX request to \S+ (failed|timed out)")
# The per-poll telemetry print is disabled (#if 0 in subsystem1.c), so
# RE_TXTEL no longer matches today's firmware; it is kept for builds that
# turn it back on.  RE_CARMODE is what the remote prints instead, when the
# car's reported owner changes.
RE_TXTEL = re.compile(r"^rest: TX GET /telemetry -> car replied 200: (.*)")
RE_CARMODE = re.compile(r"^\[IMU MODE\] car=(\S+); (.*)")
# Console filters.  ROUTINE = high-rate chatter hidden by default;
# KEY = what "key events only" keeps; ALERT / GOOD = red / green text.
RE_ROUTINE = re.compile(
    r"^(rest: (TX|RX) GET /telemetry|rest: RX POST /cmd|rest: TX POST /cmd DRIVE"
    r"|\[ROBOT DEBUG\]|\[ROBOT\] Mode=|\[CONTROL\] Mode:|\[PROTO TEST\]"
    r"|\[S5 SCAN\] pulse=|wifi: CONNECTED published=|\*\*\* \d+ packet\(s\) lost)")
RE_KEY = re.compile(
    r"\[(AUTO|AUTO HEADING|IMU MODE|S5 MANUAL|S5 PLAN)\]|\[CONTROL\] (?!Mode:)"
    r"|\[IMU\] (Car confirmed|Implausible)|heading correction|compass correction"
    r"|restarted|first packet")
RE_ALERT = re.compile(r"(?i)incomplete|ignored|rejected|failed(?!=)|ESTOP latched"
                      r"|implausible|no answer|unavailable|error(?!=)|didn't")
RE_GOOD = re.compile(r"armed by START|\[AUTO\] ARMED|[Bb]ypass complete"
                     r"|owner=MANUAL; ARMED|DRIVE resumed|^OK:")

# The car's own lines (app_main.c) that tell us who owns the motors.
RE_DEBUG = re.compile(r"^\[ROBOT DEBUG\] Owner=(\d+) Armed=(\d+)")
OWNER_NAMES = {0: "NONE", 1: "MANUAL", 2: "AUTO"}
# Lines the car prints only while an AUTO run is moving or scanning.  The
# car sends no [ROBOT DEBUG] status during a run, and one lost UDP packet
# can drop its single "takeover" line, so these keep the state bar right.
RE_AUTO_ACTIVE = re.compile(
    r"^\[(S5 SCAN|S5 SCAN REFINE|S5 SCAN RESCAN|S5 PLAN|S5 CLEARANCE|S5 CLEAR SCAN"
    r"|S5 TIMING|S5 TURN|S5 PREFERENCE|S5 ROUTE SELECT|S5 EDGE SELECT|BENCH"
    r"|AUTO HEADING)\]")
# What the car prints when it acts on (or ignores) each laptop command:
# (text in the line, acted on?, what to tell the user).
CMD_EXPECT = {
    "start": [("MANUAL armed by START", True, "car is MANUAL and ARMED"),
              ("START ignored", False, "car ignored START (not MANUAL, ESTOP, "
                                       "fault or WiFi down)")],
    "stop": [("STOP: disarmed", True, "car stopped and DISARMED")],
    "estop": [("ESTOP latched", True, "ESTOP latched; reset the car to clear it")],
    "set_mode:manual": [("owner=MANUAL; ARMED", True, "car is MANUAL and ARMED"),
                        ("MANUAL selected but DISARMED", True,
                         "car is MANUAL but DISARMED; press START")],
    "set_mode:auto": [("owner=AUTO; DISARMED", True, "car is AUTO, not armed yet")],
    "set_mode:arm": [("[AUTO] ARMED", True, "AUTO armed; navigation started"),
                     ("ARM ignored", False, "car ignored ARM (needs AUTO selected, "
                                            "not armed, no fault)")],
}
# Console lines travel as UDP and can be lost, so the car's periodic
# "[ROBOT DEBUG] Owner= Armed=" line (every ~3 s) also confirms a command
# when it shows the state the command leads to: (owner, armed); None = any.
CMD_STATE = {
    "start": ("MANUAL", True), "stop": (None, False), "estop": ("NONE", False),
    "set_mode:manual": ("MANUAL", None), "set_mode:auto": ("AUTO", None),
    "set_mode:arm": ("AUTO", True),
}
CMD_CONFIRM_S = 4.0
CAR_SILENT_S = 8.0      # no console line for this long = state unknown
# Laptop driving pad: (row, column, label, DRIVE mode).
PAD = [(0, 0, "\u2196", "forward_left"), (0, 1, "\u2191", "forward"),
       (0, 2, "\u2197", "forward_right"), (1, 0, "\u21ba", "spin_left"),
       (1, 1, "\u25a0", "stop"), (1, 2, "\u21bb", "spin_right"),
       (2, 1, "\u2193", "reverse")]
KEY_RELEASE_MS = 80     # ignore auto-repeat release/press pairs
DRIVE_KEYS = {"Up": "f", "w": "f", "Down": "b", "s": "b",
              "Left": "l", "a": "l", "Right": "r", "d": "r"}

RE_NOTE_RESTART = re.compile(r"\*\*\* \S+ restarted \*\*\*")
RE_NOTE_LOST = re.compile(r"\*\*\* (\d+) packet\(s\) lost")
RE_NOTE_DROP = re.compile(r"dropped (\d+) byte\(s\)")


def apply_line(p, text, car):
    """Update Pico p from one console line.  car = the car's Pico object
    (used when the car's log tells us about the remote)."""
    m = RE_LINK_UP.match(text)
    if m:
        p.wifi = "UP"
        p.ip = p.ip or m.group(1)
        return
    m = RE_LINK_STATUS.match(text)
    if m:
        p.wifi = m.group(1)
        return
    if RE_JOINING.match(text):
        p.wifi = "JOINING"
        return
    m = RE_STATE.match(text) or RE_REPORT.match(text)
    if m:
        p.link = m.group(1)
        return
    m = RE_LISTEN.match(text)
    if m:
        p.listening = int(m.group(1))
        return
    if RE_BEACON.match(text):
        p.beacon_line = True
        return
    m = RE_RX.match(text)
    if m:
        method, path, src, code = m.groups()
        p.last_request = f"{method} {path} from {src} -> {code}"
        p.rx_from = src
        return
    m = RE_CLIENT.match(text)
    if m:
        p.target, p.target_how = m.group(1), "built-in IP"
        p.discovery = False     # new firmware says "listening..." next
        return
    if RE_WAITING.match(text):
        p.target, p.target_how, p.discovery = None, "", True
        return
    if RE_DISC_ON.match(text):
        p.discovery = True
        return
    m = RE_FOUND.match(text)
    if m:
        p.target, p.target_how, p.discovery = m.group(1), "beacon", True
        p.reachable = None
        return
    m = RE_REACH.match(text)
    if m:
        p.target = m.group(1)
        p.target_how = p.target_how or "its log"
        p.reachable = (m.group(2) == "reachable")
        return
    if RE_TXFAIL.match(text):
        p.reachable = False
        return
    m = RE_TXCMD.match(text)
    if m:
        p.last_cmd = f"{m.group(1)} seq={m.group(2)}: {m.group(3)}"
        return
    m = RE_TXTEL.match(text)
    if m:
        p.last_tel = m.group(1)
        p.reachable = True
        return
    m = RE_CARMODE.match(text)
    if m:
        p.last_tel = f"car {m.group(1)} ({m.group(2)})"
        return


def read_secrets(path):
    """(REST_SERVER_IP, NETLOG_HOST_IP) as defined (not commented out) in
    wifi_secrets.h, or None for each one that is not set."""
    found = {"REST_SERVER_IP": None, "NETLOG_HOST_IP": None}
    try:
        with open(path, encoding="utf-8", errors="replace") as fh:
            text = fh.read()
    except OSError:
        return None, None
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)   # drop /* */ comments
    for line in text.splitlines():
        line = line.split("//", 1)[0]
        m = re.match(r'\s*#\s*define\s+(REST_SERVER_IP|NETLOG_HOST_IP)\s+"([^"]*)"', line)
        if m:
            found[m.group(1)] = m.group(2)
    return found["REST_SERVER_IP"], found["NETLOG_HOST_IP"]


def laptop_ip(towards):
    """This laptop's IP on the route to `towards` (no packet is sent)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((towards, 9))
        return s.getsockname()[0]
    except OSError:
        return None
    finally:
        s.close()


def udp_socket(port):
    """Bound UDP socket.  On Windows, exclusive: a second listener (say
    netlog_listen.py) fails loudly instead of silently splitting packets."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    if os.name == "nt" and hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
        s.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
    s.bind(("", port))
    s.settimeout(0.5)
    return s


# ---------------------------------------------------------------------------
#  Background threads.  They never touch the window: they put messages on
#  one queue, and the window's own thread reads it every 100 ms.
# ---------------------------------------------------------------------------

class QueuePrinter:
    """Stands in for netlog_listen's Printer: handle() calls .line()."""

    def __init__(self, q):
        self.q = q

    def line(self, name, text, note=False):
        self.q.put(("line", name, text, note, time.time()))


def netlog_thread(q, port, stop):
    try:
        sock = udp_socket(port)
    except OSError as e:
        q.put(("listen", "netlog", f"UDP {port} busy ({e.strerror or e}); "
               "close netlog_listen.py and restart"))
        return
    q.put(("listen", "netlog", None))
    sources, printer = {}, QueuePrinter(q)
    while not stop.is_set():
        try:
            data, addr = sock.recvfrom(2048)
        except socket.timeout:
            continue
        except OSError:
            continue
        parsed = nl.parse_packet(data)
        if parsed is None:
            continue
        q.put(("seen", parsed[0], addr[0], time.time()))
        nl.handle(sources, printer, data, addr, None)
    sock.close()


def beacon_thread(q, port, stop):
    try:
        sock = udp_socket(port)
    except OSError as e:
        q.put(("listen", "beacon", f"UDP {port} busy ({e.strerror or e})"))
        return
    q.put(("listen", "beacon", None))
    while not stop.is_set():
        try:
            data, addr = sock.recvfrom(64)
        except (socket.timeout, OSError):
            continue
        if data == bytes([BEACON_ID]):
            q.put(("beacon", addr[0], time.time()))
    sock.close()


def rest_thread(q, jobs, stop):
    """Runs laptop -> car requests one at a time, so a slow car (3 s
    timeout) can never freeze the window."""
    while not stop.is_set():
        try:
            job = jobs.get(timeout=0.5)
        except queue.Empty:
            continue
        http_request(q, job, REST_TIMEOUT_S)


def http_request(q, job, timeout):
    """One laptop -> car request; the result goes back on q."""
    kind, host, method, path, body, info = job
    url = f"http://{host}:{REST_PORT}{path}"
    req = urllib.request.Request(url, data=body, method=method)
    if body is not None:
        req.add_header("Content-Type", "application/octet-stream")
    status, reply, err = None, b"", None
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            status, reply = r.status, r.read()
    except urllib.error.HTTPError as e:     # 4xx / 5xx still answered
        status, reply = e.code, e.read()
    except (urllib.error.URLError, OSError) as e:
        err = str(getattr(e, "reason", e))
    q.put(("rest", kind, host, method, path, info, status, reply, err))


# ---------------------------------------------------------------------------
#  Layouts that re-arrange to fit their space, instead of cutting things off
# ---------------------------------------------------------------------------

class _Scrolls:
    """Last resort for a screen too short for everything: if a section's
    content is taller than the section, show a thin scrollbar on its right
    edge (and scroll with the mouse wheel) instead of cutting rows off.
    Subclasses call _show(placements, content_height) from relayout()."""

    SB_W = 12

    def _init_scroll(self):
        self.offset = 0
        self.content_h = 0
        self.sb = ttk.Scrollbar(self, orient="vertical", command=self._scroll)
        self.sb_on = False
        self.bind("<MouseWheel>", self._wheel)            # Windows / macOS
        self.bind("<Button-4>", lambda e: self._scroll("scroll", -1, "units"))
        self.bind("<Button-5>", lambda e: self._scroll("scroll", 1, "units"))

    def _bind_wheel(self, w):
        w.bind("<MouseWheel>", self._wheel, add="+")
        w.bind("<Button-4>", lambda e: self._scroll("scroll", -1, "units"), add="+")
        w.bind("<Button-5>", lambda e: self._scroll("scroll", 1, "units"), add="+")

    def _wheel(self, e):
        if self.sb_on:
            self._scroll("scroll", -1 if e.delta > 0 else 1, "units")

    def _scroll(self, *args):
        h = self.winfo_height()
        if args[0] == "moveto":
            self.offset = float(args[1]) * self.content_h
        else:
            self.offset += int(args[1]) * (24 if args[2] == "units" else h)
        self.relayout()

    def _needs_sb(self, content_h):
        return content_h > self.winfo_height() + 1

    def _show(self, placements, content_h):
        h = self.winfo_height()
        if getattr(self, "auto_height", False):
            h = content_h                           # resizes itself instead
        self.content_h = content_h
        self.offset = max(0, min(self.offset, content_h - h)) if content_h > h else 0
        for w, x, y, wide in placements:
            if wide:
                w.place(x=x, y=y - self.offset, width=wide)
            else:
                w.place(x=x, y=y - self.offset)
        if content_h > h + 1:
            self.sb.place(relx=1.0, x=-self.SB_W, y=0, width=self.SB_W, relheight=1.0)
            self.sb.lift()
            self.sb.set(self.offset / content_h, (self.offset + h) / content_h)
            self.sb_on = True
        elif self.sb_on:
            self.sb.place_forget()
            self.sb_on = False


class ResponsiveKV(_Scrolls, ttk.Frame):
    """Labelled values ("IP  10.140.224.58") that re-arrange themselves to
    fit whatever space the frame is given:

      1. one column, like a form, when there is room;
      2. 2, 3, ... columns side by side when it gets shorter;
      3. a wrapped flow of "key value" pairs when even that won't fit.

    Widgets are positioned with place(), so their positions are worked out
    here rather than by grid.  compact_height(width) is the height layout 3
    needs: the dashboard never lets the section get smaller than that."""

    GAP_X = 22          # between columns / pairs
    GAP_KV = 10         # between a key and its value
    PAD_Y = 3           # between rows

    def __init__(self, parent, rows):
        super().__init__(parent)
        self.order = [k for k, _ in rows]
        self.key_w, self.val_w = {}, {}
        self._init_scroll()
        for key, label in rows:
            self.key_w[key] = ttk.Label(self, text=label, style="Key.TLabel")
            self.val_w[key] = ttk.Label(self, text="-", style="Val.TLabel")
            self._bind_wheel(self.key_w[key])
            self._bind_wheel(self.val_w[key])
        self._pending = False
        self.bind("<Configure>", lambda e: self.relayout())

    def set(self, key, text, fg=""):
        w = self.val_w[key]
        if w.cget("text") != text or str(w.cget("foreground")) != fg:
            w.configure(text=text, foreground=fg)
            self.relayout_soon()

    def relayout_soon(self):
        if not self._pending:
            self._pending = True
            self.after_idle(self.relayout)

    def _sizes(self):
        """One-line sizes of every key and value.  Long values may be
        wrapped right now (flow layout): unwrap them just to measure, then
        put the wrapping back, so measuring never changes what is shown."""
        wrapped = {k: w.cget("wraplength") for k, w in self.val_w.items()
                   if int(w.cget("wraplength") or 0)}
        for k in wrapped:
            self.val_w[k].configure(wraplength=0)
        kw = {k: self.key_w[k].winfo_reqwidth() for k in self.order}
        vw = {k: self.val_w[k].winfo_reqwidth() for k in self.order}
        rh = max(max(w.winfo_reqheight() for w in self.key_w.values()),
                 max(w.winfo_reqheight() for w in self.val_w.values())) + self.PAD_Y
        for k, wl in wrapped.items():
            self.val_w[k].configure(wraplength=wl)
        return kw, vw, rh

    def _clear_wraps(self):
        for w in self.val_w.values():
            if int(w.cget("wraplength") or 0):
                w.configure(wraplength=0)

    def _columns(self, width, height, kw, vw, rh):
        """Fewest columns that fit both ways, as [(key, kx, vx, y)], or None."""
        n = len(self.order)
        for ncols in range(1, n + 1):
            per_col = -(-n // ncols)                    # ceil
            if per_col * rh > height:
                continue
            cols = [self.order[i:i + per_col] for i in range(0, n, per_col)]
            x, out = 0, []
            for col in cols:
                kmax = max(kw[k] for k in col)
                vmax = max(vw[k] for k in col)
                for row, k in enumerate(col):
                    out.append((k, x, x + kmax + self.GAP_KV, row * rh))
                x += kmax + self.GAP_KV + vmax + self.GAP_X
            if x - self.GAP_X <= width:
                return out
        return None

    def _flow(self, width, kw, vw, rh):
        """Pairs left to right, wrapping like text.  A value too long for
        the whole width wraps onto extra lines.  Returns (placements,
        height); may set wraplength on those long values."""
        self._clear_wraps()
        x = y = line_h = 0
        out = []
        for k in self.order:
            w = kw[k] + self.GAP_KV + vw[k]
            if x > 0 and x + w > width:
                x, y, line_h = 0, y + line_h, 0
            h = rh
            room = width - x - kw[k] - self.GAP_KV
            if vw[k] > room:                            # alone and still too long
                # -4: a label is drawn 2 px wider than its wraplength
                self.val_w[k].configure(wraplength=max(40, room - 4))
                h = self.val_w[k].winfo_reqheight() + self.PAD_Y
                w = width
            out.append((k, x, x + kw[k] + self.GAP_KV, y))
            x += w + self.GAP_X
            line_h = max(line_h, h)
        return out, y + line_h

    def natural_height(self):
        return len(self.order) * self._sizes()[2]

    def compact_height(self, width):
        kw, vw, rh = self._sizes()
        h = self._flow(max(width, 50), kw, vw, rh)[1]
        self.relayout()                 # put back what is really shown
        return h

    def min_width(self):
        """Widest key plus a short value: below this nothing is readable."""
        kw, _, _ = self._sizes()
        return max(kw.values()) + self.GAP_KV + 90

    def relayout(self):
        self._pending = False
        width, height = self.winfo_width(), self.winfo_height()
        if width <= 1:
            return
        kw, vw, rh = self._sizes()
        placed = self._columns(width, height, kw, vw, rh)
        if placed is not None:
            self._clear_wraps()
            content_h = max(y for *_, y in placed) + rh
        else:
            placed, content_h = self._flow(width, kw, vw, rh)
            if content_h > height + 1:          # will need the scrollbar:
                placed, content_h = self._flow(width - self.SB_W - 4, kw, vw, rh)
        out = []
        for k, kx, vx, y in placed:
            out += [(self.key_w[k], kx, y, None), (self.val_w[k], vx, y, None)]
        self._show(out, content_h)


class Flow(_Scrolls, ttk.Frame):
    """Groups of controls laid out like words in a paragraph: as many per
    line as the width allows.  An item added with fill=True (the reply
    line) always gets a whole line and wraps its text to it."""

    GAP_X, GAP_Y = 14, 8

    def __init__(self, parent, auto_height=False):
        super().__init__(parent)
        self.items = []             # (widget, fill)
        self.right = set()          # widgets pushed to the right edge
        self.hidden = set()         # widgets not shown (see hide())
        self.auto_height = auto_height  # grow/shrink to fit (no scrollbar)
        self._init_scroll()
        self.bind("<Configure>", lambda e: self.relayout())

    def add(self, widget, fill=False, right=False):
        self.items.append((widget, fill))
        if right:
            self.right.add(widget)
        self._bind_wheel(widget)

    def hide(self, widget, hidden=True):
        if hidden:
            self.hidden.add(widget)
            widget.place_forget()
        else:
            self.hidden.discard(widget)
        self.relayout()

    def _plan(self, width):
        x = y = line_h = 0
        out = []
        for w, fill in self.items:
            if w in self.hidden:
                continue
            if fill:
                if x > 0:
                    x, y, line_h = 0, y + line_h + self.GAP_Y, 0
                w.configure(wraplength=max(100, width - 4))
                out.append((w, 0, y, width))
                y += w.winfo_reqheight() + self.GAP_Y
                continue
            rw, rh = w.winfo_reqwidth(), w.winfo_reqheight()
            if x > 0 and x + rw > width:
                x, y, line_h = 0, y + line_h + self.GAP_Y, 0
            if w in self.right:
                x = max(x, width - rw)
            out.append((w, x, y, None))
            x += rw + self.GAP_X
            line_h = max(line_h, rh)
        return out, y + line_h

    def needed_height(self, width):
        return self._plan(max(width, 50))[1]

    def min_width(self):
        return max(w.winfo_reqwidth() for w, fill in self.items
                   if not fill and w not in self.hidden)

    def relayout(self):
        width = self.winfo_width()
        if width <= 1:
            return
        placed, content_h = self._plan(width)
        if self.auto_height:
            if abs(self.winfo_height() - content_h) > 1:
                self.configure(height=content_h)    # pack gives us that much
        elif content_h > self.winfo_height() + 1:   # will need the scrollbar
            placed, content_h = self._plan(width - self.SB_W - 4)
        self._show(placed, content_h)


# ---------------------------------------------------------------------------
#  The window
# ---------------------------------------------------------------------------

CAR_ROWS = [("ip", "IP"), ("heard", "Last heard"), ("wifi", "WiFi"),
            ("link", "Link state"), ("server", "REST server"),
            ("beacon", "Beacon"), ("request", "Last request"),
            ("health", "Restarts / lost")]
REMOTE_ROWS = [("ip", "IP"), ("heard", "Last heard"), ("wifi", "WiFi"),
               ("link", "Link state"), ("target", "Talking to"),
               ("reach", "Car answers"), ("disc", "Discovery"),
               ("cmd", "Last command"), ("health", "Restarts / lost")]
TEL_ROWS = [("seq", "seq"), ("link", "link"), ("state", "state"),
            ("distance_mm", "session distance"), ("move_mm", "move distance"),
            ("bypass_mm", "bypass distance"),
            ("obstacle_cm_x10", "obstacle (detected)"),
            ("obstacle_live_cm_x10", "obstacle (live)"),
            ("obstacle_width_cm", "obstacle width"),
            ("obstacle_status", "bypass phase"),
            ("bypass_side", "bypass side / offset"),
            ("bypass_result", "bypass result"),
            ("heading_err_x10", "compass error"),
            ("fault", "fault"), ("age", "received")]


class Dashboard:
    def __init__(self, root, args):
        self.root = root
        self.args = args
        self.live_log = None
        if getattr(args, "log", None):
            # buffering=1: line-buffered, each line reaches the file at once.
            self.live_log = open(args.log, "a", encoding="utf-8", buffering=1)
        self.q = queue.Queue()
        self.jobs = queue.Queue()
        self.drive_inflight = 0             # DRIVE requests still in the air
        self.drive_lock = threading.Lock()
        self.stop = threading.Event()
        self.car = Pico("car")
        self.remote = Pico("remote")
        self.others = {}
        self.car.rx_from = None
        self.beacon_ip = None
        self.beacon_heard = None
        self.listen_status = {"netlog": "starting", "beacon": "starting"}
        self.secrets = (None, None)
        self.secrets_mtime = None
        self.my_ip = None
        self.cmd_seq = 0
        self.hold_job = None        # root.after id while laptop driving runs
        self.drive_mode = None      # DRIVE mode being held, or None
        self.scroll_due = False     # console has new lines to scroll to
        # Every console line (shown or not): (stamp, label, key, text,
        # routine, plain, colour tags).  Filters rebuild the view from it,
        # so hidden lines are never in the Text widget (elided text makes
        # Tk's scrolling very slow).
        self.lines = collections.deque(maxlen=MAX_CONSOLE_LINES)
        self.keys_down = set()      # f / b / l / r from the arrow / WASD keys
        self.key_release_jobs = {}  # key -> after() id of a pending release
        # Car state, from its console (None = not seen yet).
        self.owner = None           # "MANUAL" / "AUTO" / "NONE"
        self.armed = None
        self.estop = False
        self.state_time = None
        self.state_event = ""       # last state-changing line, shown in the bar
        self.pending = None         # (key, info, deadline) awaiting the car's line
        self.resolved_info = None   # command whose verdict is already shown
        self.auto_arm_by = None     # Go AUTO: send ARM once AUTO is selected
        self.tel_pending = False
        self.tel_failing = False    # live telemetry timing out (logged once)
        self.tel_time = None
        self.copy_payloads = ("", "")

        root.title("Pico dashboard - car22")
        root.geometry("1180x860")
        root.minsize(980, 700)
        self._style()
        self._build()

        for target, extra in ((netlog_thread, args.port),
                              (beacon_thread, args.beacon_port)):
            threading.Thread(target=target, args=(self.q, extra, self.stop),
                             daemon=True).start()
        threading.Thread(target=rest_thread, args=(self.q, self.jobs, self.stop),
                         daemon=True).start()


        self.log("dash", f"dashboard started; NETLOG on UDP {args.port}, "
                         f"car beacon on UDP {args.beacon_port}")
        root.bind("<KeyPress>", self.on_key)
        root.bind("<KeyRelease>", self.on_key_up)
        root.bind("<FocusOut>", lambda e: self.root.after(50, self.focus_check))
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(100, self.drain)
        root.after(500, self.refresh)
        root.after(200, self.check_secrets)

    # ---- layout ----------------------------------------------------------

    def _style(self):
        st = ttk.Style(self.root)
        if "clam" in st.theme_names():
            st.theme_use("clam")
        st.configure("Key.TLabel", foreground="#555")
        st.configure("Card.TFrame", relief="groove", borderwidth=2)
        st.configure("Val.TLabel", font=("Segoe UI", 10, "bold") if os.name == "nt"
                     else ("DejaVu Sans", 10, "bold"))
        st.configure("Head.TLabel", font=("Segoe UI", 12, "bold") if os.name == "nt"
                     else ("DejaVu Sans", 12, "bold"))

    def _build(self):
        r = self.root
        outer = ttk.Frame(r, padding=8)
        outer.pack(fill="both", expand=True)

        # Banner
        self.banner = tk.Frame(outer, bg=COL["wait"], padx=10, pady=8)
        self.banner.pack(fill="x")
        self.banner_text = tk.Label(self.banner, bg=COL["wait"], fg="white",
                                    anchor="w", justify="left",
                                    font=("Segoe UI", 11, "bold") if os.name == "nt"
                                    else ("DejaVu Sans", 11, "bold"))
        self.copy_build = ttk.Button(self.banner, text="Copy build command",
                                     command=lambda: self.copy(self.copy_payloads[1]))
        self.copy_define = ttk.Button(self.banner, text="Copy #define",
                                      command=lambda: self.copy(self.copy_payloads[0]))
        self.banner_text.pack(side="left", fill="x", expand=True)
        self.banner_text.bind("<Configure>", lambda e: self.banner_text.configure(
            wraplength=max(200, e.width - 8)))

        # Car state bar: who owns the motors, armed or not, and what to do.
        bold = (("Segoe UI", 11, "bold") if os.name == "nt"
                else ("DejaVu Sans", 11, "bold"))
        self.statebar = tk.Frame(outer, bg="#eceff1", padx=8, pady=5)
        self.statebar.pack(fill="x", pady=(4, 0))
        tk.Label(self.statebar, text="CAR", bg="#eceff1", fg="#555",
                 font=bold).pack(side="left", padx=(0, 8))
        self.pill_owner = tk.Label(self.statebar, text="?", width=8, font=bold,
                                   fg="white", bg=COL["offline"])
        self.pill_owner.pack(side="left", padx=(0, 4))
        self.pill_armed = tk.Label(self.statebar, text="?", width=10, font=bold,
                                   fg="white", bg=COL["offline"])
        self.pill_armed.pack(side="left", padx=(0, 4))
        self.pill_estop = tk.Label(self.statebar, text="ESTOP LATCHED", font=bold,
                                   fg="white", bg=COL["bad"], padx=6)
        self.state_hint = tk.Label(self.statebar, bg="#eceff1", anchor="w",
                                   justify="left", font=bold)
        self.state_hint.pack(side="left", fill="x", expand=True, padx=(8, 0))
        self.state_hint.bind("<Configure>", lambda e: self.state_hint.configure(
            wraplength=max(200, e.width - 8)))
        # Warnings under the banner: only shown while there is one, so an
        # empty line never pushes the cards down.
        self.notes = ttk.Label(outer, foreground=COL["warn"], anchor="w",
                               justify="left")

        # Status bar: packed (at the bottom) before the split view, so
        # dragging the dividers can never squeeze it out of the window.
        self.status = ttk.Label(outer, anchor="w", foreground="#555")
        self.status.pack(side="bottom", fill="x", pady=(4, 0))

        # The three sections sit in a vertical split view: drag the bars
        # between them to resize.  Only the console grows when the window
        # does ("stretch"); every section keeps a minimum height so its
        # title stays visible.
        self.vsplit = tk.PanedWindow(outer, orient="vertical", bg="#b0b0b0", **SASH)
        self.vsplit.pack(fill="both", expand=True, pady=(4, 0))

        # 1. Cards: Car | Remote, with their own left/right divider.
        self.hcards = tk.PanedWindow(self.vsplit, orient="horizontal", bg="#b0b0b0",
                                     **SASH)
        self.car_card = self._card(self.hcards, "Car  (REST server)", CAR_ROWS,
                                   COL["car"])
        self.remote_card = self._card(self.hcards, "Remote  (REST client)",
                                      REMOTE_ROWS, COL["remote"])
        self.hcards.add(self.car_card["frame"], minsize=220, stretch="always")
        self.hcards.add(self.remote_card["frame"], minsize=220, stretch="always")

        # 2. Laptop -> car controls | telemetry.
        self.hmid = tk.PanedWindow(self.vsplit, orient="horizontal", bg="#b0b0b0",
                                   **SASH)
        self.hmid.add(self._controls(self.hmid), minsize=260, stretch="always")
        self.hmid.add(self._telemetry(self.hmid), minsize=200, stretch="always")

        # 3. Console.
        console = self._console(self.vsplit)

        self.vsplit.add(self.hcards, minsize=34, stretch="never")
        self.vsplit.add(self.hmid, minsize=34, stretch="never")
        self.vsplit.add(console, minsize=self.CONSOLE_MIN, stretch="always")
        for pw in (self.vsplit, self.hcards, self.hmid):
            pw.configure(bg="#c8c8c8")
            for child in pw.panes():
                pw.paneconfigure(child, padx=0, pady=0)
        self.saved_sash = None          # positions before "Compact top"
        self._balanced = False          # widths evened out for a short screen
        self.root.after(300, self.restore_layout)

    def _card(self, parent, title, rows, colour):
        # A plain bordered frame: an untitled LabelFrame still reserves room
        # for a title, which left a gap above the card.
        frame = ttk.Frame(parent, style="Card.TFrame", padding=(10, 6))
        head = ttk.Frame(frame)
        head.pack(fill="x", pady=(0, 2))
        dot = tk.Canvas(head, width=14, height=14, highlightthickness=0,
                        bg=self.root.cget("bg"))
        oval = dot.create_oval(2, 2, 12, 12, fill=COL["offline"], outline="")
        dot.pack(side="left", padx=(0, 6))
        tk.Frame(head, bg=colour, width=4, height=16).pack(side="left", padx=(0, 6))
        ttk.Label(head, text=title, style="Head.TLabel").pack(side="left")
        state = ttk.Label(head, text="  not heard yet", foreground=COL["offline"])
        state.pack(side="left")
        kv = ResponsiveKV(frame, rows)
        kv.pack(fill="both", expand=True)
        return {"frame": frame, "dot": dot, "oval": oval, "state": state, "kv": kv,
                "head": head}
    def _controls(self, parent):
        f = ttk.LabelFrame(parent, text="Laptop -> car (REST, port 8080)",
                           padding=8)
        flow = Flow(f)
        flow.pack(fill="both", expand=True)
        self.controls_flow = flow
        self.gated = {}         # buttons greyed out by update_controls()

        g = ttk.Frame(flow)
        ttk.Label(g, text="Car IP").pack(side="left")
        self.host = tk.StringVar()
        ttk.Entry(g, textvariable=self.host, width=16).pack(side="left", padx=6)
        self.follow = tk.BooleanVar(value=True)
        ttk.Checkbutton(g, text="follow the car automatically", takefocus=False,
                        variable=self.follow).pack(side="left")
        flow.add(g)

        # The everyday buttons.
        g = ttk.Frame(flow)
        b = ttk.Button(g, text="START", width=8, takefocus=False,
                       command=lambda: self.do_cmd("start"))
        b.pack(side="left", padx=(0, 6))
        self.gated["start"] = b
        ttk.Button(g, text="STOP [Space]", takefocus=False,
                   command=lambda: self.do_cmd("stop")).pack(side="left", padx=(0, 6))
        tk.Button(g, text="ESTOP [Esc]", bg=COL["bad"], fg="white", takefocus=0,
                  activebackground="#b71c1c", activeforeground="white",
                  relief="flat", padx=8,
                  command=lambda: self.do_cmd("estop")).pack(side="left")
        flow.add(g)

        g = ttk.Frame(flow)
        b = ttk.Button(g, text="Go AUTO", width=10, takefocus=False,
                       command=self.go_auto)
        b.pack(side="left", padx=(0, 6))
        self.gated["go_auto"] = b
        b = ttk.Button(g, text="Back to MANUAL", takefocus=False,
                       command=lambda: self.do_cmd("set_mode", to="manual"))
        b.pack(side="left")
        self.gated["manual"] = b
        flow.add(g)

        # Laptop driving: pad + throttle + what is stopping it.
        g = ttk.Frame(flow)
        self.laptop_drive = tk.BooleanVar(value=False)
        ttk.Checkbutton(g, text="Laptop driving (hold a button, or arrow / WASD keys)",
                        variable=self.laptop_drive, takefocus=False,
                        command=self.on_laptop_drive).pack(anchor="w")
        row = ttk.Frame(g)
        row.pack(anchor="w", pady=(4, 0))
        pad = ttk.Frame(row)
        pad.pack(side="left")
        self.pad_buttons = []
        for r, c, label, mode in PAD:
            b = ttk.Button(pad, text=label, width=3, takefocus=False)
            b.grid(row=r, column=c, padx=1, pady=1)
            if mode == "stop":
                b.configure(command=self.drive_stop_once)
            else:
                b.bind("<ButtonPress-1>", lambda e, m=mode: self.pad_press(e, m))
                b.bind("<ButtonRelease-1>", self.pad_release)
            self.pad_buttons.append(b)
        self.throttle = tk.IntVar(value=8)
        tk.Scale(row, from_=1, to=wt.THROTTLE_MAX, orient="horizontal",
                 variable=self.throttle, label="throttle", length=140,
                 takefocus=0, highlightthickness=0).pack(side="left", padx=(12, 0))
        self.drive_hint = ttk.Label(g, anchor="w", justify="left", wraplength=360)
        self.drive_hint.pack(anchor="w", pady=(4, 0))
        flow.add(g)

        self.reply = ttk.Label(flow, text="Last reply: -", anchor="w",
                               justify="left")
        flow.add(self.reply, fill=True)

        g = ttk.Frame(flow)
        self.show_adv = tk.BooleanVar(value=False)
        ttk.Checkbutton(g, text="Show advanced", variable=self.show_adv,
                        takefocus=False, command=self.toggle_advanced).pack(side="left")
        flow.add(g)

        # Advanced: hidden until "Show advanced" is ticked.
        self.adv = []
        g = ttk.Frame(flow)
        ttk.Button(g, text="Status  GET /", takefocus=False,
                   command=self.do_status).pack(side="left")
        ttk.Button(g, text="Telemetry once", takefocus=False,
                   command=self.do_tel_once).pack(side="left", padx=6)
        # Live telemetry is on by default; untick to stop polling.
        self.watch = tk.BooleanVar(value=True)
        self.watch_running = False
        ttk.Checkbutton(g, text="live telemetry (1 s)", variable=self.watch,
                        takefocus=False, command=self.watch_start).pack(side="left")
        self.root.after(1000, self.watch_start)
        ttk.Button(g, text="PING", width=6, takefocus=False,
                   command=lambda: self.do_cmd("ping")).pack(side="left", padx=(6, 0))
        self.adv.append(g)
        g = ttk.Frame(flow)
        ttk.Label(g, text="SET_MODE").pack(side="left", padx=(0, 4))
        b = ttk.Button(g, text="AUTO only", takefocus=False,
                       command=lambda: self.do_cmd("set_mode", to="auto"))
        b.pack(side="left", padx=(0, 6))
        self.gated["auto_only"] = b
        b = ttk.Button(g, text="ARM AUTO", takefocus=False,
                       command=lambda: self.do_cmd("set_mode", to="arm"))
        b.pack(side="left")
        self.gated["arm"] = b
        self.adv.append(g)
        g = ttk.Frame(flow)
        ttk.Label(g, text="Builds").pack(side="left", padx=(0, 4))
        ttk.Button(g, text="Copy remote build", takefocus=False,
                   command=lambda: self.copy(REMOTE_BUILD)).pack(side="left", padx=(0, 6))
        ttk.Button(g, text="Copy car build", takefocus=False,
                   command=lambda: self.copy(CAR_BUILD)).pack(side="left")
        self.adv.append(g)
        for g in self.adv:
            flow.add(g)
            flow.hidden.add(g)
        return f

    def toggle_advanced(self):
        for g in self.adv:
            self.controls_flow.hide(g, not self.show_adv.get())
        self.update_min_sizes()

    def _telemetry(self, parent):
        f = ttk.LabelFrame(parent, text=f"Car telemetry ({wt.FRAME_BYTES}-byte frame, decoded)",
                           padding=8)
        self.tel = ResponsiveKV(f, TEL_ROWS + [("raw", "raw")])
        self.tel.val_w["raw"].configure(font=FONT_MONO)
        self.tel.pack(fill="both", expand=True)
        return f
    def _console(self, parent):
        f = ttk.LabelFrame(parent, text="Console (both Picos, over WiFi)", padding=6)
        # Toolbar groups wrap onto a second line when the window is narrow.
        bar = Flow(f, auto_height=True)
        bar.pack(fill="x")
        self.console_bar = bar
        self.show = {}
        g = ttk.Frame(bar)
        for key, label in (("car", "car"), ("remote", "remote"),
                           ("other", "other Picos"), ("dash", "dashboard")):
            v = tk.BooleanVar(value=True)
            ttk.Checkbutton(g, text=label, variable=v,
                            command=self.apply_filter).pack(side="left", padx=(0, 8))
            self.show[key] = v
        bar.add(g)
        g = ttk.Frame(bar)
        self.hide_tel = tk.BooleanVar(value=True)
        ttk.Checkbutton(g, text="hide routine chatter", takefocus=False,
                        variable=self.hide_tel,
                        command=self.apply_filter).pack(side="left", padx=(0, 8))
        self.key_only = tk.BooleanVar(value=False)
        ttk.Checkbutton(g, text="key events only", takefocus=False,
                        variable=self.key_only,
                        command=self.apply_filter).pack(side="left", padx=(0, 8))
        self.autoscroll = tk.BooleanVar(value=True)
        ttk.Checkbutton(g, text="auto-scroll",
                        variable=self.autoscroll).pack(side="left")
        bar.add(g)
        g = ttk.Frame(bar)
        self.max_btn = ttk.Button(g, text="Compact top", command=self.toggle_console)
        self.max_btn.pack(side="left")
        ttk.Button(g, text="Reset layout", command=self.reset_layout).pack(
            side="left", padx=(6, 0))
        ttk.Button(g, text="Clear", command=self.clear_log).pack(side="left", padx=6)
        ttk.Button(g, text="Save...", command=self.save_log).pack(side="left")
        bar.add(g, right=True)

        body = ttk.Frame(f)
        body.pack(fill="both", expand=True, pady=(6, 0))
        self.text = tk.Text(body, bg=COL["console_bg"], fg=COL["console_fg"],
                            insertbackground="white", font=FONT_MONO, wrap="none",
                            height=14, borderwidth=0, state="disabled")
        ys = ttk.Scrollbar(body, orient="vertical", command=self.text.yview)
        xs = ttk.Scrollbar(body, orient="horizontal", command=self.text.xview)
        self.text.configure(yscrollcommand=ys.set, xscrollcommand=xs.set)
        self.text.grid(row=0, column=0, sticky="nsew")
        ys.grid(row=0, column=1, sticky="ns")
        xs.grid(row=1, column=0, sticky="ew")
        body.rowconfigure(0, weight=1)
        body.columnconfigure(0, weight=1)
        for key in ("car", "remote", "other", "dash"):
            self.text.tag_configure("n_" + key, foreground=COL[key])
        self.text.tag_configure("time", foreground=COL["time"])
        self.text.tag_configure("note", foreground=COL["note"])
        self.text.tag_configure("alert", foreground="#ff8a80")
        self.text.tag_configure("good", foreground="#81c784")
        return f

    # ---- console -----------------------------------------------------------

    def log(self, source, text, note=False, when=None):
        key = source if source in ("car", "remote", "dash") else "other"
        stamp = datetime.datetime.fromtimestamp(when or time.time()).strftime(
            "%H:%M:%S.%f")[:-3]
        label = {"dash": "laptop"}.get(source, source)
        routine = bool(RE_ROUTINE.search(text))
        plain = routine or not (source == "dash" or RE_KEY.search(text) or
                                (note and not RE_NOTE_LOST.search(text)))
        colour = (("alert",) if RE_ALERT.search(text) else
                  ("good",) if RE_GOOD.search(text) else
                  ("note",) if note else ())
        entry = (stamp, label, key, text, routine, plain, colour)
        self.lines.append(entry)
        if self.live_log is not None:       # --log FILE: every line, as it arrives
            try:
                self.live_log.write(f"{stamp} {label:<6} | {text}\n")
            except OSError:
                self.live_log = None
        if self.visible(entry):
            t = self.text
            t.configure(state="normal")
            self._insert(entry)
            lines = int(t.index("end-1c").split(".")[0])
            if lines > MAX_CONSOLE_LINES:
                t.delete("1.0", f"{lines - MAX_CONSOLE_LINES + 1}.0")
            t.configure(state="disabled")
            self.scroll_due = True  # scrolled once per drain tick, not per line

    def visible(self, entry):
        _, _, key, _, routine, plain, _ = entry
        return (self.show[key].get()
                and not (routine and self.hide_tel.get())
                and not (plain and self.key_only.get()))

    def _insert(self, entry):
        stamp, label, key, text, _, _, colour = entry
        t = self.text
        t.insert("end", stamp + " ", ("time",))
        t.insert("end", f"{label:<6} | ", ("n_" + key,))
        t.insert("end", text + "\n", colour)

    def apply_filter(self):
        """Rebuild the console from every kept line, showing only those the
        checkboxes allow."""
        t = self.text
        t.configure(state="normal")
        t.delete("1.0", "end")
        for entry in self.lines:
            if self.visible(entry):
                self._insert(entry)
        t.configure(state="disabled")
        t.see("end")

    def save_log(self):
        """Saves every kept line, including the ones hidden by the filters."""
        name = filedialog.asksaveasfilename(
            defaultextension=".log", initialfile=time.strftime("picos_%H%M%S.log"),
            filetypes=[("Log files", "*.log"), ("All files", "*.*")])
        if name:
            with open(name, "w", encoding="utf-8") as fh:
                for stamp, label, _, text, _, _, _ in self.lines:
                    fh.write(f"{stamp} {label:<6} | {text}\n")
            self.log("dash", f"console saved to {name}")

    def clear_log(self):
        self.lines.clear()
        self.text.configure(state="normal")
        self.text.delete("1.0", "end")
        self.text.configure(state="disabled")

    def copy(self, s):
        self.root.clipboard_clear()
        self.root.clipboard_append(s)
        self.log("dash", f"copied to clipboard: {s}")

    # ---- incoming messages -------------------------------------------------

    def pico(self, name):
        if name == "car":
            return self.car
        if name == "remote":
            return self.remote
        return self.others.setdefault(name, Pico(name))

    def drain(self):
        for _ in range(500):            # cap work per tick: keep the UI live
            try:
                msg = self.q.get_nowait()
            except queue.Empty:
                break
            kind = msg[0]
            if kind == "line":
                _, name, text, note, when = msg
                p = self.pico(name)
                if note:
                    self.on_note(p, text)
                else:
                    apply_line(p, text, self.car)
                    if p is self.car:
                        self.car_state_line(text, when)
                    elif p is self.remote:
                        self.remote_state_line(text)
                    if p is self.car and getattr(self.car, "rx_from", None):
                        self.car_saw_request(self.car.rx_from)
                        self.car.rx_from = None
                self.log(name, text, note, when)
            elif kind == "seen":
                _, name, ip, when = msg
                p = self.pico(name)
                p.last_heard = when
                if p is not self.car or not self.beacon_fresh(when):
                    p.ip = ip
                if p.wifi in ("?", "JOINING"):
                    p.wifi = "UP"       # it is sending over WiFi, so yes
            elif kind == "beacon":
                _, ip, when = msg
                if self.beacon_ip != ip:
                    self.log("dash", f"car beacon from {ip}")
                self.beacon_ip, self.beacon_heard = ip, when
                self.car.ip = ip
            elif kind == "listen":
                _, which, err = msg
                self.listen_status[which] = err or "ok"
                if err:
                    self.log("dash", f"cannot listen: {err}", note=True)
            elif kind == "rest":
                self.on_rest(*msg[1:])
        if self.scroll_due and self.autoscroll.get():
            self.text.see("end")    # see() is slow with many hidden lines
        self.scroll_due = False
        self.root.after(100, self.drain)

    def beacon_fresh(self, now):
        return self.beacon_heard is not None and now - self.beacon_heard < STALE_S

    def on_note(self, p, text):
        if RE_NOTE_RESTART.search(text):
            p.restarts += 1
            p.reset_boot()
            if p is self.car:           # a reset clears ESTOP; boots disarmed
                self.set_state("MANUAL", False, "car restarted", estop=False)
        m = RE_NOTE_LOST.search(text)
        if m:
            p.lost_packets += int(m.group(1))
        m = RE_NOTE_DROP.search(text)
        if m:
            p.dropped_bytes += int(m.group(1))

    def car_saw_request(self, src):
        """The car logged a request from src.  If src is the remote, that
        proves where the remote is talking to, even if we missed its boot
        lines."""
        if self.remote.ip and src == self.remote.ip and self.car.ip:
            self.remote.target = self.car.ip
            self.remote.target_how = self.remote.target_how or "car's log"
            self.remote.reachable = True

    # ---- laptop -> car -----------------------------------------------------

    def car_host(self):
        h = self.host.get().strip()
        if not h:
            self.reply.configure(text="Last reply: no car IP yet (waiting for "
                                      "its beacon or console, or type it in)")
        return h

    def do_status(self):
        h = self.car_host()
        if h:
            self.jobs.put(("status", h, "GET", "/", None, ""))

    def do_tel_once(self):
        h = self.car_host()
        if h and not self.tel_pending:
            self.tel_pending = True
            self.jobs.put(("tel", h, "GET", "/telemetry", None, ""))

    def watch_start(self):
        """Start the 1 s poll unless one is already running, so ticking the
        box off and on again quickly cannot start a second loop."""
        if self.watch.get() and not self.watch_running:
            self.watch_running = True
            self.watch_tick()

    def watch_tick(self):
        if not self.watch.get():
            self.watch_running = False
            return
        if self.host.get().strip():
            self.do_tel_once()
        self.root.after(1000, self.watch_tick)

    def do_cmd(self, name, to=None, mode=None, quiet=False):
        """POST one command.  drive sends `mode` (default stop) at the
        throttle slider; set_mode needs to = manual/auto/arm.  quiet skips
        the console line (laptop-driving resends)."""
        h = self.car_host()
        if not h:
            return
        try:
            if name == "drive":
                mode = mode or "stop"
                throttle = 0 if mode == "stop" else int(self.throttle.get())
                arg = wt.drive_arg(mode, throttle)
                extra = f" {mode} throttle={throttle}"
            elif name == "set_mode":
                arg = wt.set_mode_arg(to)
                extra = f" {to.upper()}"
            else:
                arg, extra = None, ""
            seq = self.cmd_seq
            payload = wt.pack_command(name, seq, arg)
        except (ValueError, KeyError, tk.TclError) as e:
            self.reply.configure(text=f"Last reply: {e}", foreground=COL["bad"])
            return
        self.cmd_seq = (self.cmd_seq + 1) % 32
        info = name.upper() + extra + f" seq={seq}"
        if not quiet:
            self.log("dash", f"POST /cmd {info} ({payload.hex()}) -> {h}")
        key = name + (f":{to}" if to else "")
        if key in CMD_EXPECT:
            # Deadline set when the car's 204 arrives (a request can wait
            # behind slow ones for several seconds before it even goes out).
            self.pending = (key, info, None)
            self.resolved_info = None
        job = ("cmd", h, "POST", "/cmd", payload, info)
        if name == "drive":
            self.send_drive(job, must=(mode == "stop"))
        else:
            self.jobs.put(job)

    def send_drive(self, job, must=False):
        """Laptop driving: each DRIVE goes out on its own short-lived
        thread with a short timeout, so one slow request (seen live on the
        hotspot) can't hold up the next and trip the car's 700 ms stop.
        Resends are skipped while 3 are already in the air; stops never."""
        with self.drive_lock:
            if self.drive_inflight >= 3 and not must:
                return
            self.drive_inflight += 1

        def run():
            try:
                http_request(self.q, job, DRIVE_TIMEOUT_S)
            finally:
                with self.drive_lock:
                    self.drive_inflight -= 1
        threading.Thread(target=run, daemon=True).start()

    # ---- what the car says about itself ------------------------------------

    def set_state(self, owner, armed, event, estop=None):
        if owner is not None:
            self.owner = owner
        if armed is not None:
            self.armed = armed
        if estop is not None:
            self.estop = estop
        self.state_time = time.time()
        if event:
            self.state_event = event

    def car_state_line(self, text, when):
        """Track owner / armed / ESTOP from the car's console, and settle
        the verdict of the last laptop command."""
        before = (self.owner, self.armed, self.estop)
        m = RE_DEBUG.match(text)
        if m:
            owner = OWNER_NAMES.get(int(m.group(1)), m.group(1))
            # No owner on two status lines in a row (~6 s) is not a switch
            # in progress: it is ESTOP (e.g. the dashboard started after it).
            estop = (False if owner != "NONE" else
                     True if self.owner == "NONE" else None)
            self.set_state(owner, m.group(2) == "1", "", estop=estop)
            if owner == "AUTO" and not self.armed:
                self.maybe_auto_arm()
            if self.confirm_by_state("its status line"):
                return
        elif "MANUAL armed by START" in text or "owner=MANUAL; ARMED" in text:
            self.set_state("MANUAL", True, "armed in MANUAL")
        elif "Bypass complete; returned to MANUAL" in text:
            self.set_state("MANUAL", True, "AUTO bypass finished; back to MANUAL")
        elif "ESTOP latched" in text:
            self.set_state("NONE", False, "ESTOP", estop=True)
        elif "STOP: disarmed" in text:
            self.set_state(None, False, "STOP pressed")
        elif "MANUAL selected but DISARMED" in text or "Initial owner=MANUAL" in text:
            self.set_state("MANUAL", False, "MANUAL, disarmed", estop=False)
        elif "owner=AUTO; DISARMED" in text:
            self.set_state("AUTO", False, "AUTO selected")
            self.maybe_auto_arm()
        elif text.startswith("[AUTO] ARMED") or "MANUAL -> AUTO takeover" in text:
            self.set_state("AUTO", True, "AUTO running")
        elif "Incomplete; motors stopped; owner=MANUAL" in text:
            self.set_state("MANUAL", False, "AUTO bypass did NOT finish")
        elif "staying DISARMED" in text or text.endswith("; DISARMED"):
            self.set_state(None, False, "")
        elif (RE_AUTO_ACTIVE.match(text) and not self.estop and
              not (self.owner == "AUTO" and self.armed)):
            self.set_state("AUTO", True, "AUTO running")

        if self.pending:
            key, info, _ = self.pending
            for needle, ok, meaning in CMD_EXPECT[key]:
                if needle in text:
                    self.pending = None
                    self.resolved_info = info
                    self.verdict(info, ok, meaning)
                    break
        # The command's own line may be lost; a state change seen another
        # way (e.g. AUTO scan lines after ARM) settles it too.
        if self.pending and (self.owner, self.armed, self.estop) != before:
            self.confirm_by_state("what the car is doing")

    def confirm_by_state(self, source):
        """OK the waiting command if the tracked state is what it leads to."""
        if not self.pending:
            return False
        key, info, _ = self.pending
        want_owner, want_armed = CMD_STATE.get(key, ("?", None))
        if ((want_owner is None or want_owner == self.owner) and
                (want_armed is None or want_armed == self.armed)):
            self.pending = None
            self.resolved_info = info
            self.verdict(info, True, f"car now {self.owner}, "
                         f"{'ARMED' if self.armed else 'DISARMED'} (from {source})")
            return True
        return False

    def remote_state_line(self, text):
        """The remote prints the owner it reads from the car's telemetry
        ([IMU MODE] car=...), a second path besides the car's own log."""
        m = RE_CARMODE.match(text)
        if not m or self.estop:
            return
        owner = m.group(1)
        if owner == "AUTO" and self.owner != "AUTO":
            self.set_state("AUTO", None, "AUTO (reported by the remote)")
        elif owner == "MANUAL" and self.owner != "MANUAL":
            self.set_state("MANUAL", None, "MANUAL (reported by the remote)")

    def verdict(self, info, ok, meaning):
        msg = f"{'OK' if ok else 'IGNORED'}: {info} -> {meaning}"
        self.reply.configure(text="Last reply: " + msg,
                             foreground=COL["ok"] if ok else COL["bad"])
        self.log("dash", msg)

    def maybe_auto_arm(self):
        """Go AUTO's second step: ARM once the car reports AUTO selected
        (from its [CONTROL] line, or its status line if that was lost)."""
        if self.auto_arm_by and time.time() < self.auto_arm_by:
            self.auto_arm_by = None
            self.do_cmd("set_mode", to="arm")

    def go_auto(self):
        """SET_MODE AUTO, then ARM as soon as the car says AUTO is selected
        (ARM is ignored while the owner switch is still running)."""
        if self.owner == "AUTO" and self.armed is False:
            self.do_cmd("set_mode", to="arm")
            return
        self.auto_arm_by = time.time() + 8.0    # status line comes every ~3 s
        self.do_cmd("set_mode", to="auto")

    def blocked_reason(self):
        """Why the car would ignore a DRIVE right now, or "" (also "" when
        the dashboard has not seen the car's state yet)."""
        if self.estop:
            return "ESTOP is latched (reset the car)"
        if self.owner == "AUTO":
            return "the car is in AUTO (press Back to MANUAL)"
        if self.owner == "MANUAL" and self.armed is False:
            return "the car is DISARMED (press START)"
        return ""

    def update_controls(self, now):
        known = self.owner is not None
        busy_auto = self.owner == "AUTO" and self.armed
        want = {
            "start": not self.estop and self.owner != "AUTO",
            "go_auto": not self.estop and not busy_auto,
            "manual": not self.estop and (not known or self.owner != "MANUAL"),
            "auto_only": not self.estop and (not known or self.owner != "AUTO"),
            "arm": not self.estop and (not known or
                                       (self.owner == "AUTO" and not self.armed)),
        }
        for name, ok in want.items():
            self.gated[name].state(["!disabled"] if ok else ["disabled"])
        blocked = self.blocked_reason()
        driving = self.laptop_drive.get()
        for b in self.pad_buttons:
            b.state(["!disabled"] if driving and not blocked else ["disabled"])
        remote_on = self.remote.online(now)
        if not driving:
            hint, col = ("Tick to drive from the laptop. Turn the remote off first: "
                         "the car obeys whichever DRIVE arrived last."), "#555"
        elif blocked:
            hint, col = f"The car ignores DRIVE: {blocked}.", COL["bad"]
        elif remote_on:
            hint, col = ("The remote is still on and will override the laptop. "
                         "Switch it off."), COL["warn"]
        else:
            hint, col = "Ready: hold a pad button or arrow / WASD keys.", COL["ok"]
        if self.drive_hint.cget("text") != hint:
            self.drive_hint.configure(text=hint, foreground=col)
        if self.drive_mode and blocked:
            self.drive_stop()

        # The state bar.  Car not heard for a while: its last state is
        # stale (it may have rebooted), so show "?" rather than old news.
        car_silent = (self.car.last_heard is None or
                      now - self.car.last_heard > CAR_SILENT_S)
        if self.owner is None or car_silent:
            self.pill_owner.configure(text="?", bg=COL["offline"])
            self.pill_armed.configure(text="?", bg=COL["offline"])
        else:
            self.pill_owner.configure(text=self.owner, bg={
                "MANUAL": COL["ok"], "AUTO": "#1565c0"}.get(self.owner, COL["wait"]))
            self.pill_armed.configure(text="ARMED" if self.armed else "DISARMED",
                                      bg=COL["ok"] if self.armed else COL["warn"])
        if self.estop:
            self.pill_estop.pack(side="left", padx=(0, 4), before=self.state_hint)
        else:
            self.pill_estop.pack_forget()
        if car_silent and self.car.last_heard is not None:
            hint = (f"No word from the car for {now - self.car.last_heard:.0f} s "
                    f"(last known: {self.owner or '?'}"
                    f"{', ARMED' if self.armed else ', DISARMED' if self.armed is False else ''}"
                    "). Rebooting, off, or the laptop left the hotspot?")
        elif self.estop:
            hint = "ESTOP latched: press the car's reset button (or power-cycle it)."
        elif self.owner is None:
            hint = "Waiting for the car's console (a status line arrives every few s)."
        elif self.owner == "AUTO" and self.armed:
            hint = "AUTO is driving round the obstacle. STOP or ESTOP to abort."
        elif self.owner == "AUTO":
            hint = "AUTO selected but not armed: press Go AUTO, or Back to MANUAL."
        elif self.armed:
            hint = "Ready: the remote (or laptop driving) can drive."
        elif "did NOT finish" in self.state_event:
            hint = "AUTO couldn't finish the bypass, so the car disarmed. Press START."
        elif self.owner == "MANUAL":
            hint = "Disarmed: press START to drive."
        else:
            hint = "Switching owner..."
        if self.state_event and not car_silent:
            hint += f"   (last: {self.state_event})"
        if self.state_time and now - self.state_time > 8:
            hint += f"   [state {now - self.state_time:.0f} s old]"
        if self.state_hint.cget("text") != hint:
            self.state_hint.configure(text=hint)

        if self.pending and self.pending[2] is not None and now > self.pending[2]:
            key, info, _ = self.pending
            self.pending = None
            msg = (f"NOT CONFIRMED: {info} was accepted, but the car didn't say it "
                   f"acted on it within {CMD_CONFIRM_S:.0f} s (probably ignored, "
                   "e.g. during ESTOP or an owner switch)")
            self.reply.configure(text="Last reply: " + msg, foreground=COL["warn"])
            self.log("dash", msg)

    # ---- laptop driving -----------------------------------------------------

    def on_laptop_drive(self):
        if not self.laptop_drive.get():
            self.keys_down.clear()
            self.drive_stop()
        self.update_controls(time.time())

    def drive_start(self, mode):
        """Drive `mode` until drive_stop(): resend every DRIVE_RESEND_MS
        (the car stops 700 ms after the last DRIVE)."""
        if not self.laptop_drive.get():
            return
        blocked = self.blocked_reason()
        if blocked:
            self.reply.configure(text=f"Last reply: not sent; {blocked}",
                                 foreground=COL["bad"])
            return
        if mode != self.drive_mode:
            self.log("dash", f"laptop driving: {mode} throttle={self.throttle.get()}")
        self.drive_mode = mode
        self.do_cmd("drive", mode=mode, quiet=True)
        if self.hold_job is None:
            self.hold_job = self.root.after(DRIVE_RESEND_MS, self.hold_tick)

    def hold_tick(self):
        self.hold_job = None
        if self.drive_mode:
            # The drive sender keeps only the newest request, so resends
            # can't pile up behind a slow one.
            self.do_cmd("drive", mode=self.drive_mode, quiet=True)
            self.hold_job = self.root.after(DRIVE_RESEND_MS, self.hold_tick)

    def drive_stop(self):
        if self.hold_job is not None:
            self.root.after_cancel(self.hold_job)
            self.hold_job = None
        if self.drive_mode:
            self.drive_mode = None
            self.do_cmd("drive", mode="stop")
            # A slow earlier DRIVE can still land after this stop, so say
            # stop again once every earlier request has timed out.
            for ms in (300, int(DRIVE_TIMEOUT_S * 1000) + 100):
                self.root.after(ms, self.repeat_stop)

    def repeat_stop(self):
        if self.drive_mode is None:     # not driving again since
            self.do_cmd("drive", mode="stop", quiet=True)

    def drive_stop_once(self):
        self.keys_down.clear()
        self.drive_mode = self.drive_mode or "stop"     # always send one stop
        self.drive_stop()

    def pad_press(self, event, mode):
        if "disabled" not in event.widget.state():
            self.drive_start(mode)

    def pad_release(self, _event=None):
        if not self.keys_down:
            self.drive_stop()

    def on_key(self, e):
        if e.keysym == "Escape":            # ESTOP works from anywhere
            self.do_cmd("estop")
            return "break"
        if isinstance(e.widget, (tk.Entry, ttk.Entry, ttk.Spinbox, ttk.Combobox)):
            return None
        if e.keysym == "space":
            self.keys_down.clear()
            self.drive_stop()
            self.do_cmd("stop")
            return "break"
        k = DRIVE_KEYS.get(e.keysym if len(e.keysym) > 1 else e.keysym.lower())
        if k and self.laptop_drive.get():
            job = self.key_release_jobs.pop(k, None)
            if job is not None:             # auto-repeat: the key never went up
                self.root.after_cancel(job)
            if k not in self.keys_down:
                self.keys_down.add(k)
                self.keys_changed()
            return "break"
        return None

    def on_key_up(self, e):
        """Holding a key makes Windows send release/press pairs (auto-
        repeat), so a release only counts once no press follows within
        KEY_RELEASE_MS; otherwise the car would stutter."""
        k = DRIVE_KEYS.get(e.keysym if len(e.keysym) > 1 else e.keysym.lower())
        if k and k in self.keys_down and k not in self.key_release_jobs:
            self.key_release_jobs[k] = self.root.after(
                KEY_RELEASE_MS, lambda: self.key_released(k))

    def key_released(self, k):
        self.key_release_jobs.pop(k, None)
        if k in self.keys_down:
            self.keys_down.discard(k)
            self.keys_changed()

    def keys_changed(self):
        d = self.keys_down
        f, b, l, r = ("f" in d), ("b" in d), ("l" in d), ("r" in d)
        mode = ("forward_left" if f and l and not r else
                "forward_right" if f and r and not l else
                "forward" if f and not b else
                "reverse" if b and not f else
                "spin_left" if l and not r else
                "spin_right" if r and not l else None)
        if mode:
            self.drive_start(mode)
        else:
            self.drive_stop()

    def focus_check(self):
        """Window lost focus: release keys (their key-up never arrives)."""
        if self.root.focus_get() is None and self.keys_down:
            self.keys_down.clear()
            self.drive_stop()

    def on_rest(self, kind, host, method, path, info, status, body, err):
        what = f"{method} {path}" + (f" {info}" if info else "")
        if kind == "tel":
            self.tel_pending = False
        if err and info.startswith("DRIVE") and "stop" not in info:
            return      # a lost driving resend: the next one follows in 250 ms
        if err:
            msg = f"{what} to {host}: no answer ({err})"
            self.reply.configure(text="Last reply: " + msg, foreground=COL["bad"])
            if self.pending and self.pending[1] == info:
                self.pending = None     # never reached the car: nothing to confirm
            if kind == "tel":           # live telemetry: log once per outage
                if self.tel_failing:
                    return
                self.tel_failing = True
                msg += "; further telemetry timeouts not logged until it answers"
            self.log("dash", msg, note=True)
            return
        if kind == "tel" and self.tel_failing:
            self.tel_failing = False
            self.log("dash", "telemetry answering again")
        meaning = {200: "OK", 204: "accepted", 400: "rejected: bad command",
                   404: "unknown path", 405: "wrong method",
                   503: "car's command queue full"}.get(status, "")
        colour = COL["ok"] if status in (200, 204) else COL["bad"]
        if kind == "status":
            text = f"{what} -> {status}: {body.decode(errors='replace').strip()}"
        elif kind == "tel":
            text = f"{what} -> {status} {meaning}"
            if status == 200:
                self.show_frame(body)
        else:
            text = f"{what} -> {status} {meaning}"
            if status == 200 and body:
                self.show_frame(body)
                text += " (PING answered with a frame)"
            if status in (200, 204) and info == self.resolved_info:
                self.log("dash", text)      # the car already confirmed it
                return
            if (status in (200, 204) and self.pending
                    and self.pending[1] == info):
                text += "; waiting for the car to confirm..."
                self.pending = (self.pending[0], info, time.time() + CMD_CONFIRM_S)
                colour = COL["wait"]
            elif status not in (200, 204) and self.pending \
                    and self.pending[1] == info:
                self.pending = None
            if path == "/cmd" and info.startswith("DRIVE") and status in (200, 204):
                return                      # laptop-driving resends: no noise
        self.reply.configure(text="Last reply: " + text, foreground=colour)
        if kind != "tel" or status != 200:
            self.log("dash", text, note=(colour == COL["bad"]))

    def show_frame(self, data):
        if len(data) != wt.FRAME_BYTES:
            self.tel.set("seq", f"bad frame: {len(data)} bytes, "
                                f"expected {wt.FRAME_BYTES}")
            return
        f = wt.unpack_bits(data, wt.FRAME_FIELDS)
        present = {n: bool(f["present"] & (1 << i))
                   for i, n in enumerate(wt.TOPIC_NAMES)}

        def val(name, fmt):
            return fmt(f[name]) if present.get(name, True) else "- (not published yet)"

        link = f["link"]
        self.tel.set("seq", str(f["seq"]))
        self.tel.set("link", wt.LINK_NAMES[link]
                     if link < len(wt.LINK_NAMES) else str(link))
        self.tel.set("state", val("state", lambda v: (
            f"{wt.STATE_NAMES[v]} ({v})" if v < len(wt.STATE_NAMES) else f"? ({v})")))
        self.tel.set("distance_mm", val("distance_mm", lambda v: f"{v} mm"))
        self.tel.set("move_mm", val("move_mm", lambda v: f"{v} mm"))
        self.tel.set("bypass_mm", val("bypass_mm", lambda v: f"{v} mm"))
        cm = lambda v: f"{v // 10}.{v % 10} cm"
        self.tel.set("obstacle_cm_x10", val("obstacle_cm_x10", cm))
        self.tel.set("obstacle_live_cm_x10", val("obstacle_live_cm_x10", cm))

        def width(v):
            if v == 0:
                return "not measured"
            edges = f["obstacle_edges"] if present.get("obstacle_edges") else 0
            if edges == 3:
                return f"{v} cm"
            seen = {1: "left edge only", 2: "right edge only"}.get(edges, "no edges")
            return f">= {v} cm ({seen})"
        self.tel.set("obstacle_width_cm", val("obstacle_width_cm", width))
        self.tel.set("obstacle_status", val("obstacle_status", lambda v: (
            f"{wt.OBSTACLE_STATUS_NAMES[v]} ({v})")))

        def side(v):
            name = wt.SIDE_NAMES[v] if v < len(wt.SIDE_NAMES) else f"? ({v})"
            if present.get("bypass_offset_cm_x10") and v:
                o = f["bypass_offset_cm_x10"]
                return f"{name}, {o // 10}.{o % 10} cm"
            return name
        self.tel.set("bypass_side", val("bypass_side", side))
        res = f["bypass_result"]
        self.tel.set("bypass_result", val("bypass_result", lambda v: (
            f"{wt.BYPASS_RESULT_NAMES[v]} ({v})")),
            COL["ok"] if present.get("bypass_result") and res == 2 else
            COL["bad"] if present.get("bypass_result") and res >= 3 else "")
        self.tel.set("heading_err_x10", val("heading_err_x10", lambda v: (
            f"{(v - wt.HEADING_BIAS) / 10:+.1f} deg (limit 5.0)")))
        fault = f["fault"]
        bits = [("WIFI_LOSS" if b == 15 else f"bit {b}")
                for b in range(16) if fault & (1 << b)]
        self.tel.set("fault",
                     f"0x{fault:04x}" + (f"  ({', '.join(bits)})" if bits else "  (none)"),
                     COL["bad"] if fault else COL["ok"])
        self.tel_time = time.time()
        self.tel.set("raw", data.hex(" "))

    # ---- periodic refresh --------------------------------------------------

    def check_secrets(self):
        path = self.args.secrets
        try:
            mtime = os.path.getmtime(path)
        except OSError:
            mtime = None
        if mtime != self.secrets_mtime:
            self.secrets_mtime = mtime
            self.secrets = read_secrets(path) if mtime else (None, None)
        self.root.after(2000, self.check_secrets)

    def refresh(self):
        now = time.time()
        car_ip = self.beacon_ip if self.beacon_fresh(now) else self.car.ip
        if car_ip and self.follow.get() and self.host.get() != car_ip:
            self.host.set(car_ip)
        if car_ip and self.my_ip is None:
            self.my_ip = laptop_ip(car_ip)

        self.fill_card(self.car_card, self.car, now, self.car_rows(now))
        self.fill_card(self.remote_card, self.remote, now, self.remote_rows(car_ip))
        self.update_banner(car_ip, now)
        self.update_controls(now)

        if self.tel_time:
            self.tel.set("age", f"{now - self.tel_time:.0f} s ago")
        self.update_min_sizes()   # content may now need more or less room
        rest_ip, netlog_ip = self.secrets
        ls = self.listen_status
        self.status.configure(text=(
            f"NETLOG UDP {self.args.port}: {ls['netlog']}    "
            f"beacon UDP {self.args.beacon_port}: {ls['beacon']}    "
            f"laptop IP: {self.my_ip or '?'}    "
            f"wifi_secrets.h: REST_SERVER_IP={rest_ip or '(not set)'}  "
            f"NETLOG_HOST_IP={netlog_ip or '(not set, broadcast)'}"))
        self.root.after(500, self.refresh)

    @staticmethod
    def ago(t, now):
        if t is None:
            return "never"
        d = now - t
        return f"{d:.1f} s ago" if d < 60 else f"{int(d // 60)} min ago"

    @staticmethod
    def health(p):
        s = f"{p.restarts} restart(s), {p.lost_packets} packet(s) lost"
        if p.dropped_bytes:
            s += f", {p.dropped_bytes} B dropped on the Pico"
        return s

    def car_rows(self, now):
        c = self.car
        if self.beacon_fresh(now):
            beacon = f"heard {self.ago(self.beacon_heard, now)}"
        elif self.beacon_heard:
            beacon = f"stopped ({self.ago(self.beacon_heard, now)})"
        else:
            beacon = "not heard (old firmware, or hotspot blocks broadcast)"
        return {
            "ip": c.ip or "?",
            "heard": self.ago(c.last_heard, now),
            "wifi": c.wifi, "link": c.link,
            # The car only beacons once its server is listening, so a
            # beacon proves it even if we missed the boot line.
            "server": (f"listening on :{c.listening}" if c.listening else
                       "listening (it is sending beacons)" if self.beacon_fresh(now)
                       else "?"),
            "beacon": beacon,
            "request": c.last_request,
            "health": self.health(c),
        }

    def remote_rows(self, car_ip):
        r = self.remote
        target = r.target or "?"
        if r.target and r.target_how:
            target += f"  (from {r.target_how})"
        if r.target and car_ip and r.target != car_ip:
            target = f"{r.target}  NOT THE CAR ({r.target_how})"
        reach = {True: "yes", False: "no", None: "?"}[r.reachable]
        if r.last_tel != "-":
            reach += f"   last: {r.last_tel}"
        return {
            "ip": r.ip or "?",
            "heard": self.ago(r.last_heard, time.time()),
            "wifi": r.wifi, "link": r.link,
            "target": target, "reach": reach,
            "disc": {True: "on (follows the car's beacon)",
                     False: "off (fixed IP built in)",
                     None: "? (missed its boot lines)"}[r.discovery],
            "cmd": r.last_cmd,
            "health": self.health(r),
        }

    def fill_card(self, card, p, now, rows):
        online = p.online(now) or (p is self.car and self.beacon_fresh(now))
        card["dot"].itemconfigure(card["oval"],
                                  fill=COL["online"] if online else COL["offline"])
        card["state"].configure(
            text="  online" if online else
            ("  offline" if p.last_heard or (p is self.car and self.beacon_heard)
             else "  not heard yet"),
            foreground=COL["online"] if online else COL["offline"])
        for key, value in rows.items():
            if not online and key not in ("heard", "health"):
                fg = COL["offline"]     # last known value, may be stale
            elif "NOT THE CAR" in value:
                fg = COL["bad"]
            else:
                fg = ""
            card["kv"].set(key, value, fg)

    def update_banner(self, car_ip, now):
        r = self.remote
        rest_ip, netlog_ip = self.secrets
        show_copy = False
        car_on = self.car.online(now) or self.beacon_fresh(now)
        car_last = max([t for t in (self.car.last_heard, self.beacon_heard) if t],
                       default=None)
        if car_ip and not car_on:
            level, msg = "wait", (
                f"Car not heard for {now - car_last:.0f} s (last at {car_ip}). "
                "Powered off, rebooting, or off the hotspot?")
        elif r.ip and not self.remote.online(now) and r.last_heard:
            level, msg = "wait", (
                f"Remote not heard for {now - r.last_heard:.0f} s (last at {r.ip}). "
                "Powered off, rebooting, or off the hotspot?")
        elif not car_ip:
            level, msg = "wait", ("Waiting for the car: no console (UDP "
                                  f"{self.args.port}) or beacon (UDP "
                                  f"{self.args.beacon_port}) yet.")
        elif r.ip is None:
            level, msg = "wait", f"Car at {car_ip}. Remote not heard yet."
        elif r.target and r.target != car_ip:
            if r.discovery:
                level, msg = "warn", (
                    f"Remote is talking to {r.target}, but the car is at {car_ip}. "
                    "Discovery is on, so it should switch at the next beacon "
                    "(1 s). If it doesn't, the hotspot may be blocking broadcast.")
            else:
                level, msg = "bad", (
                    f"Remote is talking to {r.target}, but the car is at {car_ip}. "
                    f"Fix: set REST_SERVER_IP \"{car_ip}\" in config/wifi_secrets.h, "
                    "then rebuild and reflash the remote.")
                show_copy = True
        elif r.target == car_ip:
            if r.reachable:
                level, msg = "ok", f"Remote -> car {car_ip}: connected."
            else:
                level, msg = "warn", (f"Remote -> car {car_ip}: right address, "
                                      "but the car is not answering yet.")
        else:
            level, msg = "wait", (
                f"Car at {car_ip}, remote at {r.ip}. Not yet known who the "
                "remote is talking to: it prints that at boot and when the car "
                "starts or stops answering.")


        bg = COL[level]
        self.banner.configure(bg=bg)
        self.banner_text.configure(text=msg, bg=bg)
        self.copy_payloads = (f'#define REST_SERVER_IP "{car_ip}"', REMOTE_BUILD)
        if show_copy and not self.copy_build.winfo_ismapped():
            self.copy_build.pack(side="right", padx=(6, 0), before=self.banner_text)
            self.copy_define.pack(side="right", padx=(6, 0), before=self.banner_text)
        elif not show_copy:
            self.copy_build.pack_forget()
            self.copy_define.pack_forget()

        notes = []
        if rest_ip and car_ip and rest_ip != car_ip and r.discovery:
            notes.append(f"wifi_secrets.h still says REST_SERVER_IP \"{rest_ip}\". "
                         "With discovery that is only a starting guess, so this "
                         "is harmless.")
        if netlog_ip and self.my_ip and netlog_ip != self.my_ip:
            notes.append(f"NETLOG_HOST_IP is \"{netlog_ip}\" but this laptop is "
                         f"{self.my_ip}: consoles built with it will not reach "
                         "you. Delete that line to broadcast instead.")
        text = "\n".join(notes)
        if text != self.notes.cget("text"):
            self.notes.configure(text=text)
            if text:
                self.notes.pack(fill="x", pady=(4, 0), after=self.banner)
            else:
                self.notes.pack_forget()

    # ---- layout (dividers) -------------------------------------------------

    def sashes(self):
        """Current divider positions: [cards|mid y, mid|console y,
        car|remote x, controls|telemetry x]."""
        return [self.vsplit.sash_coord(0)[1], self.vsplit.sash_coord(1)[1],
                self.hcards.sash_coord(0)[0], self.hmid.sash_coord(0)[0]]

    def place_sashes(self, pos):
        y0, y1, xc, xm = pos
        # Upper divider first: moving it down pushes the lower one along,
        # then the lower one is put exactly where it belongs.
        self.vsplit.sash_place(0, 0, y0)
        self.root.update_idletasks()
        self.vsplit.sash_place(1, 0, y1)
        self.hcards.sash_place(0, xc, 0)
        self.hmid.sash_place(0, xm, 0)

    GAP = 9                             # one divider: sash + padding
    CONSOLE_MIN = 230                   # console at start: toolbar + 8 lines
    TEXT_MIN = 140                      # console text area: about 8 lines

    def section_heights(self, compact):
        """Height each top section needs: (cards, controls/telemetry).
        compact=True: their tightest layout at the current widths, which
        is also the smallest the divider can be dragged to."""
        self.root.update_idletasks()

        def need(frame, inner, inner_h):
            # frame chrome (title, border, padding) + what the content needs
            return frame.winfo_height() - inner.winfo_height() + inner_h

        cards = []
        for card in (self.car_card, self.remote_card):
            kv = card["kv"]
            h = kv.compact_height(kv.winfo_width()) if compact else kv.natural_height()
            cards.append(need(card["frame"], kv, h))
        tel = self.tel
        tel_h = tel.compact_height(tel.winfo_width()) if compact else tel.natural_height()
        flow = self.controls_flow
        mid = [need(self.tel.master, tel, tel_h),
               need(flow.master, flow, flow.needed_height(flow.winfo_width()))]
        return max(cards) + 2, max(mid) + 2

    def update_min_sizes(self):
        """Keep every section at least as big as its most compact layout,
        so nothing in it is cut off, while the console always keeps
        CONSOLE_MIN.  Runs every 500 ms (contents and widths change)."""
        try:
            self._update_min_sizes()
        except tk.TclError:
            pass

    def _update_min_sizes(self):
        chrome = 24                     # frame border + padding, both sides
        # Widths: each card at least as wide as its title line, the
        # controls as wide as their widest button row.
        for card in (self.car_card, self.remote_card):
            self.hcards.paneconfigure(card["frame"], minsize=max(
                card["head"].winfo_reqwidth(), card["kv"].min_width()) + chrome)
        self.hmid.paneconfigure(self.controls_flow.master,
                                minsize=self.controls_flow.min_width() + chrome)
        self.hmid.paneconfigure(self.tel.master, minsize=self.tel.min_width() + chrome)
        for pw in (self.hcards, self.hmid):
            self.fit_divider(pw)

        c, m = self.section_heights(compact=True)
        # Console: its frame and toolbar (1 or 2 lines) plus ~8 text lines.
        console = self.text.master.master
        cmin = (console.winfo_height() - self.text.winfo_height()
                + self.TEXT_MIN)
        self.vsplit.paneconfigure(console, minsize=cmin)
        extra_h = self.root.winfo_height() - self.vsplit.winfo_height()
        extra_w = self.root.winfo_width() - self.vsplit.winfo_width()
        max_h = self.root.winfo_screenheight() - 80          # tallest window
        fixed = cmin + 2 * self.GAP + extra_h

        if c + m + fixed > max_h and not self._balanced:
            # The screen is too short for this arrangement.  Narrow
            # columns are what make sections tall, so even out the widths.
            self._balanced = True
            self.hcards.sash_place(0, self.hcards.winfo_width() // 2, 0)
            self.hmid.sash_place(0, self.hmid.winfo_width() * 3 // 5, 0)
            c, m = self.section_heights(compact=True)
        elif c + m + fixed <= max_h:
            self._balanced = False
        if c + m + fixed > max_h:
            # Still too tall: the top sections give way, never the console.
            room = max(80, max_h - fixed)
            c, m = c * room // (c + m), m * room // (c + m)

        self.vsplit.paneconfigure(self.hcards, minsize=c)
        self.vsplit.paneconfigure(self.hmid, minsize=m)
        panes = lambda pw: sum(int(pw.panecget(p, "minsize")) for p in pw.panes())
        need_w = max(panes(self.hcards), panes(self.hmid)) + self.GAP + extra_w
        self.root.minsize(min(need_w, self.root.winfo_screenwidth() - 40),
                          min(c + m + fixed, max_h))

        # Use the real on-screen heights: after a minsize change Tk already
        # *reports* the divider at the new place but leaves the pane at its
        # old height until a divider is actually moved.
        h0, h1 = self.hcards.winfo_height(), self.hmid.winfo_height()
        if h0 < c or h1 < m:
            y0 = max(h0, c)
            y1 = y0 + self.GAP + max(h1, m)
            limit = self.vsplit.winfo_height() - cmin - self.GAP
            if y1 > limit:                      # leave the console its room
                y1 = max(limit, c + self.GAP + m)
                y0 = min(y0, y1 - self.GAP - m)
            self.place_sashes([y0, y1, self.hcards.sash_coord(0)[0],
                               self.hmid.sash_coord(0)[0]])

    def fit_divider(self, pw):
        """Same Tk quirk as heights: a new minsize is only applied once the
        divider moves, so move it if either side is too narrow."""
        left, right = pw.panes()
        lmin = int(pw.panecget(left, "minsize"))
        rmin = int(pw.panecget(right, "minsize"))
        lw = self.root.nametowidget(left).winfo_width()
        rw = self.root.nametowidget(right).winfo_width()
        if lw < lmin:
            pw.sash_place(0, lmin, 0)
        elif rw < rmin:
            pw.sash_place(0, max(lmin, pw.winfo_width() - rmin - self.GAP), 0)

    def natural_sashes(self):
        """Every section at its natural (one column) height."""
        c, m = self.section_heights(compact=False)
        return [c, c + self.GAP + m, self.hcards.winfo_width() // 2,
                self.hmid.winfo_width() * 3 // 5]

    def reset_layout(self):
        self.saved_sash = None
        self.max_btn.configure(text="Compact top")
        self.place_sashes(self.natural_sashes())

    def toggle_console(self):
        """Squeeze the top sections to their tightest layout (everything
        still shown) so the console gets the rest, or put them back."""
        if self.saved_sash is None:
            self.saved_sash = self.sashes()
            c, m = self.section_heights(compact=True)
            xc, xm = self.saved_sash[2:]
            self.place_sashes([c, c + self.GAP + m, xc, xm])
            self.max_btn.configure(text="Restore sections")
        else:
            pos, self.saved_sash = self.saved_sash, None
            self.place_sashes(pos)
            self.max_btn.configure(text="Compact top")

    def restore_layout(self):
        try:
            with open(LAYOUT_FILE, encoding="utf-8") as fh:
                saved = json.load(fh)
            self.root.geometry(saved["geometry"])
            self.root.update_idletasks()
            self.place_sashes(saved["sash"])
        except (OSError, ValueError, KeyError, TypeError, tk.TclError):
            self.place_sashes(self.natural_sashes())

    def save_layout(self):
        try:
            sash = self.saved_sash or self.sashes()   # don't save "maximised"
            with open(LAYOUT_FILE, "w", encoding="utf-8") as fh:
                json.dump({"geometry": self.root.geometry(), "sash": sash}, fh)
        except (OSError, tk.TclError):
            pass

    def close(self):
        self.save_layout()
        self.stop.set()
        self.root.after(200, self.root.destroy)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--port", type=int, default=NETLOG_PORT,
                    help=f"NETLOG UDP port (default {NETLOG_PORT})")
    ap.add_argument("--beacon-port", type=int, default=BEACON_PORT,
                    help=f"car beacon UDP port (default {BEACON_PORT})")
    ap.add_argument("--secrets", default=SECRETS_PATH,
                    help="path to config/wifi_secrets.h")
    ap.add_argument("--log", metavar="FILE",
                    help="also append every console line to FILE as it arrives "
                         "(line-buffered, so another program can follow it)")
    ap.add_argument("--reset-layout", action="store_true",
                    help="ignore the saved window size and divider positions")
    args = ap.parse_args()
    if args.reset_layout and os.path.exists(LAYOUT_FILE):
        os.remove(LAYOUT_FILE)
    root = tk.Tk()
    Dashboard(root, args)
    root.mainloop()


if __name__ == "__main__":
    main()
