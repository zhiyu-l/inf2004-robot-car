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
  * Laptop -> car controls: status, telemetry (once or live), STOP, START,
    PING, ESTOP, MANUAL / AUTO / ARM AUTO (SET_MODE) and DRIVE (mode +
    throttle 1-15, once or "hold to drive"), decoded the same way as
    wifi_mqtt_tool.py.  Copy buttons for the official remote and car builds.
  * Console: both Picos' output merged, colour-coded and filterable, plus a
    line for everything the dashboard itself sends.  Save to a file.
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
        kind, host, method, path, body, info = job
        url = f"http://{host}:{REST_PORT}{path}"
        req = urllib.request.Request(url, data=body, method=method)
        if body is not None:
            req.add_header("Content-Type", "application/octet-stream")
        status, reply, err = None, b"", None
        try:
            with urllib.request.urlopen(req, timeout=REST_TIMEOUT_S) as r:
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
        self.auto_height = auto_height  # grow/shrink to fit (no scrollbar)
        self._init_scroll()
        self.bind("<Configure>", lambda e: self.relayout())

    def add(self, widget, fill=False, right=False):
        self.items.append((widget, fill))
        if right:
            self.right.add(widget)
        self._bind_wheel(widget)

    def _plan(self, width):
        x = y = line_h = 0
        out = []
        for w, fill in self.items:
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
        return max(w.winfo_reqwidth() for w, fill in self.items if not fill)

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
            ("distance_mm", "distance"), ("hump_peak_mm", "hump peak"),
            ("obstacle_cm_x10", "obstacle"), ("fault", "fault"),
            ("age", "received")]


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
        self.hold_job = None        # root.after id while "hold to drive" runs
        self.tel_pending = False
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

        g = ttk.Frame(flow)
        ttk.Label(g, text="Car IP").pack(side="left")
        self.host = tk.StringVar()
        ttk.Entry(g, textvariable=self.host, width=16).pack(side="left", padx=6)
        self.follow = tk.BooleanVar(value=True)
        ttk.Checkbutton(g, text="follow the car automatically",
                        variable=self.follow).pack(side="left")
        flow.add(g)

        g = ttk.Frame(flow)
        ttk.Button(g, text="Status  GET /", command=self.do_status).pack(side="left")
        ttk.Button(g, text="Telemetry once", command=self.do_tel_once).pack(
            side="left", padx=6)
        self.watch = tk.BooleanVar(value=False)
        ttk.Checkbutton(g, text="live telemetry (1 s)", variable=self.watch,
                        command=self.watch_tick).pack(side="left")
        flow.add(g)

        g = ttk.Frame(flow)
        for name in ("stop", "start", "ping"):
            ttk.Button(g, text=name.upper(), width=8,
                       command=lambda n=name: self.do_cmd(n)).pack(side="left",
                                                                   padx=(0, 6))
        tk.Button(g, text="ESTOP", width=8, bg="#c62828", fg="white",
                  activebackground="#b71c1c", activeforeground="white",
                  relief="flat", command=lambda: self.do_cmd("estop")).pack(
            side="left", padx=(6, 0))
        flow.add(g)

        g = ttk.Frame(flow)
        ttk.Label(g, text="Owner").pack(side="left", padx=(0, 4))
        for label, to in (("MANUAL", "manual"), ("AUTO", "auto"),
                          ("ARM AUTO", "arm")):
            ttk.Button(g, text=label, width=9,
                       command=lambda t=to: self.do_cmd("set_mode", to=t)).pack(
                side="left", padx=(0, 6))
        flow.add(g)

        g = ttk.Frame(flow)
        ttk.Label(g, text="DRIVE  mode").pack(side="left")
        self.mode = tk.StringVar(value="forward")
        ttk.Combobox(g, textvariable=self.mode,
                     values=[m for m in wt.DRIVE_MODES if m != "stop"],
                     width=13, state="readonly").pack(side="left", padx=4)
        ttk.Label(g, text="throttle").pack(side="left")
        self.throttle = tk.IntVar(value=8)
        ttk.Spinbox(g, from_=1, to=wt.THROTTLE_MAX, textvariable=self.throttle,
                    width=4, state="readonly").pack(side="left", padx=4)
        ttk.Button(g, text="Send once", command=lambda: self.do_cmd("drive")).pack(
            side="left", padx=4)
        hold = ttk.Button(g, text="Hold to drive")
        hold.pack(side="left", padx=4)
        hold.bind("<ButtonPress-1>", self.hold_start)
        hold.bind("<ButtonRelease-1>", self.hold_stop)
        hold.bind("<Leave>", self.hold_stop)
        flow.add(g)

        g = ttk.Frame(flow)
        ttk.Label(g, text="Builds").pack(side="left", padx=(0, 4))
        ttk.Button(g, text="Copy remote build",
                   command=lambda: self.copy(REMOTE_BUILD)).pack(side="left", padx=(0, 6))
        ttk.Button(g, text="Copy car build",
                   command=lambda: self.copy(CAR_BUILD)).pack(side="left")
        flow.add(g)

        self.reply = ttk.Label(flow, text="Last reply: -", anchor="w",
                               justify="left")
        flow.add(self.reply, fill=True)
        return f
    def _telemetry(self, parent):
        f = ttk.LabelFrame(parent, text="Car telemetry (9-byte frame, decoded)",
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
        self.hide_tel = tk.BooleanVar(value=False)
        ttk.Checkbutton(g, text="hide routine telemetry lines",
                        variable=self.hide_tel,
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
            self.text.tag_configure("s_" + key)          # for hiding
        self.text.tag_configure("time", foreground=COL["time"])
        self.text.tag_configure("note", foreground=COL["note"])
        self.text.tag_configure("routine")
        return f

    # ---- console -----------------------------------------------------------

    def log(self, source, text, note=False, when=None):
        key = source if source in ("car", "remote", "dash") else "other"
        stamp = datetime.datetime.fromtimestamp(when or time.time()).strftime(
            "%H:%M:%S.%f")[:-3]
        label = {"dash": "laptop"}.get(source, source)
        tags = ("s_" + key,)
        if RE_TXTEL.match(text) or text.startswith("rest: RX GET /telemetry"):
            tags = tags + ("routine",)
        t = self.text
        t.configure(state="normal")
        t.insert("end", stamp + " ", tags + ("time",))
        t.insert("end", f"{label:<6} | ", tags + ("n_" + key,))
        t.insert("end", text + "\n", tags + (("note",) if note else ()))
        if self.live_log is not None:       # --log FILE: every line, as it arrives
            try:
                self.live_log.write(f"{stamp} {label:<6} | {text}\n")
            except OSError:
                self.live_log = None
        lines = int(t.index("end-1c").split(".")[0])
        if lines > MAX_CONSOLE_LINES:
            t.delete("1.0", f"{lines - MAX_CONSOLE_LINES + 1}.0")
        t.configure(state="disabled")
        if self.autoscroll.get():
            t.see("end")

    def apply_filter(self):
        # Tk uses the highest-priority tag that *sets* elide.  "routine" is
        # raised above the source tags, so it only sets elide while hiding
        # ("" = unset), or it would un-hide lines of a hidden source.
        for key, var in self.show.items():
            self.text.tag_configure("s_" + key, elide=not var.get())
        self.text.tag_configure("routine", elide=True if self.hide_tel.get() else "")
        self.text.tag_raise("routine")

    def save_log(self):
        name = filedialog.asksaveasfilename(
            defaultextension=".log", initialfile=time.strftime("picos_%H%M%S.log"),
            filetypes=[("Log files", "*.log"), ("All files", "*.*")])
        if name:
            with open(name, "w", encoding="utf-8") as fh:
                fh.write(self.text.get("1.0", "end-1c"))
            self.log("dash", f"console saved to {name}")

    def clear_log(self):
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
        self.root.after(100, self.drain)

    def beacon_fresh(self, now):
        return self.beacon_heard is not None and now - self.beacon_heard < STALE_S

    def on_note(self, p, text):
        if RE_NOTE_RESTART.search(text):
            p.restarts += 1
            p.reset_boot()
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

    def watch_tick(self):
        if not self.watch.get():
            return
        if self.host.get().strip():
            self.do_tel_once()
        self.root.after(1000, self.watch_tick)

    def do_cmd(self, name, to=None, stop=False, quiet=False):
        """POST one command.  drive uses the mode/throttle controls (or
        STOP when stop=True); set_mode needs to = manual/auto/arm.
        quiet skips the console line (hold-to-drive resends)."""
        h = self.car_host()
        if not h:
            return
        try:
            if name == "drive":
                mode = "stop" if stop else self.mode.get()
                throttle = 0 if stop else int(self.throttle.get())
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
        self.jobs.put(("cmd", h, "POST", "/cmd", payload, info))

    # Hold to drive: resend DRIVE every DRIVE_RESEND_MS while the button is
    # held, then one DRIVE STOP.  (The car also stops by itself 700 ms after
    # the last DRIVE.)  Needs MANUAL armed with START first.
    def hold_start(self, _event=None):
        if self.hold_job is not None:
            return
        self.log("dash", f"hold to drive: {self.mode.get()} "
                         f"throttle={self.throttle.get()}, every {DRIVE_RESEND_MS} ms")
        self.do_cmd("drive")
        self.hold_job = self.root.after(DRIVE_RESEND_MS, self.hold_tick)

    def hold_tick(self):
        self.do_cmd("drive", quiet=True)
        self.hold_job = self.root.after(DRIVE_RESEND_MS, self.hold_tick)

    def hold_stop(self, _event=None):
        if self.hold_job is None:
            return
        self.root.after_cancel(self.hold_job)
        self.hold_job = None
        self.do_cmd("drive", stop=True)

    def on_rest(self, kind, host, method, path, info, status, body, err):
        what = f"{method} {path}" + (f" {info}" if info else "")
        if kind == "tel":
            self.tel_pending = False
        if err:
            msg = f"{what} to {host}: no answer ({err})"
            self.reply.configure(text="Last reply: " + msg, foreground=COL["bad"])
            self.log("dash", msg, note=True)
            return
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
        self.tel.set("hump_peak_mm", val("hump_peak_mm", lambda v: f"{v} mm"))
        self.tel.set("obstacle_cm_x10",
                     val("obstacle_cm_x10", lambda v: f"{v // 10}.{v % 10} cm"))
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
