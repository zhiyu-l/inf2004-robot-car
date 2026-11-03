#!/usr/bin/env python3
"""
netlog_listen.py - read the car's and the remote's console over WiFi.

Both Picos (built with NET=lwip, NETLOG=1 is the default) send a copy of
everything they print as UDP packets.  Run this on a laptop joined to the
same WiFi / hotspot and you get both consoles in one window, no USB cable:

    python tools/netlog_listen.py                 # both Picos
    python tools/netlog_listen.py --only car      # just the car
    python tools/netlog_listen.py --save run1.log # also write to a file

First run on Windows: allow Python through the firewall when asked
("Private networks"), or no packets will arrive.

Packet format (lib/liblwip/sysdepend/pico_rp2040/netlog_utk.h):
    "NL1 <name> <packet-seq> <bytes-lost>\\n" + raw console bytes
Only the Python standard library is used.
"""

import argparse
import datetime
import os
import socket
import sys

DEFAULT_PORT = 5140             # NETLOG_PORT in netlog_utk.h

# ANSI colours per Pico name; anything else gets the fallback.
COLOURS = {"car": "\033[96m", "remote": "\033[93m"}
FALLBACK_COLOUR = "\033[95m"
NOTE_COLOUR = "\033[91m"        # red, for gaps / restarts
RESET = "\033[0m"


class Source:
    """What we know about one Pico, keyed by its name."""

    def __init__(self, name, addr):
        self.name = name
        self.addr = addr
        self.next_seq = None    # packet-seq we expect next
        self.lost = 0           # last bytes-lost total we reported
        self.partial = ""       # text after the last newline, not yet printed


class Printer:
    def __init__(self, use_colour, save_file, width):
        self.use_colour = use_colour
        self.save_file = save_file
        self.width = width

    def line(self, name, text, note=False):
        stamp = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
        label = name.ljust(self.width)
        if self.use_colour:
            colour = NOTE_COLOUR if note else COLOURS.get(name, FALLBACK_COLOUR)
            print(f"{stamp} {colour}{label} |{RESET} {text}", flush=True)
        else:
            print(f"{stamp} {label} | {text}", flush=True)
        if self.save_file:
            self.save_file.write(f"{stamp} {label} | {text}\n")
            self.save_file.flush()


def parse_packet(data):
    """Split a datagram into (name, seq, lost, text), or None if not ours."""
    newline = data.find(b"\n")
    if newline < 0:
        return None
    fields = data[:newline].split(b" ")
    if len(fields) != 4 or fields[0] != b"NL1":
        return None
    try:
        name = fields[1].decode("ascii")
        seq = int(fields[2])
        lost = int(fields[3])
    except ValueError:
        return None
    text = data[newline + 1:].decode("utf-8", errors="replace")
    return name, seq, lost, text


def handle(sources, printer, data, addr, only):
    parsed = parse_packet(data)
    if parsed is None:
        return
    name, seq, lost, text = parsed
    if only and name not in only:
        return

    src = sources.get(name)
    if src is None:
        src = sources[name] = Source(name, addr)
        printer.line(name, f"*** first packet from {name} at {addr[0]} ***",
                     note=True)
    elif addr[0] != src.addr[0]:
        printer.line(name, f"*** {name} moved {src.addr[0]} -> {addr[0]} ***",
                     note=True)
        src.addr = addr

    # Sequence number: tells us about lost packets and restarts.
    if src.next_seq is not None:
        if seq == src.next_seq - 1:
            return                      # same packet twice: ignore
        if seq < src.next_seq:          # counter went backwards: rebooted
            if src.partial:
                printer.line(name, src.partial)
            src.partial = ""
            src.lost = 0
            printer.line(name, f"*** {name} restarted ***", note=True)
        elif seq > src.next_seq:
            if src.partial:
                printer.line(name, src.partial + "  [line cut off]")
                src.partial = ""
            printer.line(name, f"*** {seq - src.next_seq} packet(s) lost "
                               f"on WiFi ***", note=True)
    src.next_seq = seq + 1

    # Bytes the Pico itself dropped (ring full, or lwIP out of memory).
    if lost > src.lost:
        if src.partial:
            printer.line(name, src.partial + "  [line cut off]")
            src.partial = ""
        printer.line(name, f"*** {name} dropped {lost - src.lost} byte(s) "
                           f"before sending ***", note=True)
    src.lost = lost

    # Join with the previous packet's unfinished line, print whole lines.
    text = (src.partial + text).replace("\r", "")
    *lines, src.partial = text.split("\n")
    for ln in lines:
        printer.line(name, ln)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--port", type=int, default=DEFAULT_PORT,
                    help=f"UDP port (default {DEFAULT_PORT}, NETLOG_PORT)")
    ap.add_argument("--only", action="append", metavar="NAME",
                    help="show only this Pico (car, remote); repeatable")
    ap.add_argument("--save", metavar="FILE",
                    help="also append every line to FILE")
    ap.add_argument("--no-colour", action="store_true",
                    help="plain text (for old terminals)")
    args = ap.parse_args()

    if os.name == "nt":
        os.system("")           # turns on ANSI colours in Windows consoles

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("", args.port))  # all interfaces: catches unicast + broadcast
    sock.settimeout(0.5)        # so Ctrl+C works on Windows

    save_file = open(args.save, "a", encoding="utf-8") if args.save else None
    printer = Printer(not args.no_colour and sys.stdout.isatty(),
                      save_file, width=6)
    sources = {}

    print(f"Listening for Pico consoles on UDP port {args.port} "
          f"(Ctrl+C to stop) ...", flush=True)
    try:
        while True:
            try:
                data, addr = sock.recvfrom(2048)
            except socket.timeout:
                continue
            handle(sources, printer, data, addr, args.only)
    except KeyboardInterrupt:
        pass
    finally:
        for src in sources.values():
            if src.partial:
                printer.line(src.name, src.partial)
        sock.close()
        if save_file:
            save_file.close()


if __name__ == "__main__":
    main()
