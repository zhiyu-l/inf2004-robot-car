#!/usr/bin/env python3
"""
wifi_tool.py - laptop side of the Buddy 1 WiFi link (car22), over REST.

The car sends and expects compact BINARY payloads.  This tool packs
commands and unpacks telemetry using the same bit layout as
app_program/subsystem1/subsystem1.h.  If you change a WIFI_BITS_* value
there, change FRAME_FIELDS here too.  pico_dashboard.py imports it.
(MQTT was removed on 20 Nov; this file used to be the MQTT tool.)

Standard library only.  The car runs REST=server on port 8080; the laptop
acts as the REST client, so the car can be tested on its own before the
second Pico is involved:
    python tools/wifi_tool.py rest-cmd stop --arg 7 --host <car-ip>
    python tools/wifi_tool.py rest-cmd start --host <car-ip>
    python tools/wifi_tool.py rest-cmd drive --mode forward_left --throttle 8 --host <car-ip>
    python tools/wifi_tool.py rest-cmd set_mode --to auto --host <car-ip>
    python tools/wifi_tool.py rest-telemetry --host <car-ip> --watch
    python tools/wifi_tool.py rest-status --host <car-ip>

Decode one telemetry frame by hand:
    python tools/wifi_tool.py decode --hex 0c08...

Check the packer and unpacker agree with each other:
    python tools/wifi_tool.py selftest
"""

import argparse
import sys
import time
import urllib.error
import urllib.request


# ---- Telemetry frame: (name, bits), in wire order, LSB first -------------
# Mirrors the table in subsystem1.h.  14 "present" bits = WIFI_TOPIC_COUNT.  Fields follow WIFI_TOPIC order.
# 20 Nov: hump_peak_mm removed; distances, live range, width and bypass
# details added (149 bits = 19 bytes).
FRAME_FIELDS = [
    ("seq", 8),
    ("link", 3),
    ("present", 14),
    ("state", 3),
    ("distance_mm", 14),            # session: START..STOP
    ("move_mm", 14),                # current/last move
    ("bypass_mm", 14),              # current/last AUTO bypass
    ("obstacle_cm_x10", 12),        # range at detection
    ("obstacle_live_cm_x10", 12),   # latest live ultrasonic range
    ("obstacle_width_cm", 8),       # 0 = not measured
    ("obstacle_edges", 2),          # bit0 left edge seen, bit1 right
    ("obstacle_status", 3),
    ("bypass_side", 2),
    ("bypass_offset_cm_x10", 10),
    ("bypass_result", 3),
    ("heading_err_x10", 11),        # + HEADING_BIAS
    ("fault", 16),
]
FRAME_BITS = sum(b for _, b in FRAME_FIELDS)        # 149
FRAME_BYTES = (FRAME_BITS + 7) // 8                 # 19

# Order of the "present" bits = WIFI_TOPIC enum order.
TOPIC_NAMES = ["state", "distance_mm", "move_mm", "bypass_mm",
               "obstacle_cm_x10", "obstacle_live_cm_x10",
               "obstacle_width_cm", "obstacle_edges", "obstacle_status",
               "bypass_side", "bypass_offset_cm_x10", "bypass_result",
               "heading_err_x10", "fault"]

HEADING_BIAS = 1024                                 # WIFI_HEADING_BIAS
SIDE_NAMES = ["NONE", "LEFT", "RIGHT"]              # WIFI_SIDE_*
BYPASS_RESULT_NAMES = ["NONE", "RUNNING", "COMPLETE", "STALL", "HEADING",
                       "NO_PLAN", "CANCELLED", "OTHER"]  # WIFI_BYPASS_*

# STATE field = car's motor owner (WIFI_CAR_MODE_* in subsystem1.h).
STATE_NAMES = ["UNKNOWN", "MANUAL", "AUTO"]

OBSTACLE_STATUS_NAMES = [
    "IDLE", "STOPPED", "OFFSET", "SIDE_PRESENT",
    "SIDE_UNOBSERVED", "VERIFYING", "RETURNING", "CLEARANCE_CLEAR",
]

LINK_NAMES = ["INIT", "JOINING", "WAIT_IP", "CONNECTING",
              "CONNECTED", "RECOVERING", "RADIO_FAULT"]

FAULT_WIFI_LOSS = 1 << 15                           # WIFI_FAULT_WIFI_LOSS

# ---- Commands: byte 0 = id (bits 0-2) | seq (bits 3-7) -------------------
CMD_IDS = {"stop": 1, "start": 2, "ping": 3, "estop": 4, "drive": 5,
           "set_mode": 6}                                 # WIFI_CMD_*

# DRIVE arg (WIFI_DRIVE_ARG in subsystem1.h): bits 0-2 mode, bits 3-6
# throttle 0..15, bit 7 zero.  STOP needs throttle 0, every other mode 1..15.
DRIVE_MODES = {"stop": 0, "forward": 1, "spin_left": 2, "forward_left": 3,
               "spin_right": 4, "forward_right": 5, "reverse": 6}
THROTTLE_MAX = 15

# SET_MODE arg (WIFI_CONTROL_* in subsystem1.h).
SET_MODES = {"manual": 0, "auto": 1, "arm": 2}


def drive_arg(mode="stop", throttle=0):
    """Pack a DRIVE argument; raises ValueError for what the car rejects."""
    m = DRIVE_MODES[mode]
    if not 0 <= throttle <= THROTTLE_MAX:
        raise ValueError(f"throttle must be 0..{THROTTLE_MAX}")
    if m == 0 and throttle != 0:
        raise ValueError("drive stop needs throttle 0")
    if m != 0 and throttle == 0:
        raise ValueError(f"drive {mode} needs throttle 1..{THROTTLE_MAX}")
    return m | (throttle << 3)


def set_mode_arg(to):
    return SET_MODES[to]


def command_arg(a):
    """--arg as given; for drive/set_mode, built from --mode/--throttle or
    --to unless --arg is set."""
    if a.arg is not None:
        return a.arg
    if a.name == "drive":
        throttle = a.throttle
        if throttle is None:
            throttle = 0 if a.mode == "stop" else 8
        return drive_arg(a.mode, throttle)
    if a.name == "set_mode":
        if a.to is None:
            raise ValueError("set_mode needs --to manual|auto|arm")
        return set_mode_arg(a.to)
    return None


def pack_bits(values, fields):
    """Pack {name: value} into bytes, LSB first, like put_bits() in C."""
    out = 0
    pos = 0
    for name, bits in fields:
        v = values.get(name, 0)
        if v < 0 or v >= (1 << bits):
            raise ValueError(f"{name}={v} does not fit in {bits} bits")
        out |= v << pos
        pos += bits
    return out.to_bytes((pos + 7) // 8, "little")


def unpack_bits(data, fields):
    """Inverse of pack_bits()."""
    n = int.from_bytes(data, "little")
    out = {}
    pos = 0
    for name, bits in fields:
        out[name] = (n >> pos) & ((1 << bits) - 1)
        pos += bits
    return out


def pack_command(name, seq=0, arg=None):
    if name not in CMD_IDS:
        raise ValueError(f"unknown command {name!r}; use one of {list(CMD_IDS)}")
    if not 0 <= seq <= 31:
        raise ValueError("seq must be 0..31 (5 bits)")
    first = CMD_IDS[name] | (seq << 3)
    if arg is None:
        return bytes([first])
    if not -32768 <= arg <= 32767:
        raise ValueError("arg must fit in a signed 16-bit value")
    return bytes([first]) + (arg & 0xFFFF).to_bytes(2, "little")


def describe_frame(data):
    if len(data) != FRAME_BYTES:
        return f"not a telemetry frame ({len(data)} bytes, expected {FRAME_BYTES})"
    f = unpack_bits(data, FRAME_FIELDS)
    link = LINK_NAMES[f["link"]] if f["link"] < len(LINK_NAMES) else f["link"]
    parts = [f"seq={f['seq']:3d}", f"link={link}"]
    for i, name in enumerate(TOPIC_NAMES):
        if name == "fault":
            continue                           # printed in hex below
        if f["present"] & (1 << i):
            value = f[name]
            if name == "obstacle_status":
                value = f"{OBSTACLE_STATUS_NAMES[value]}({value})"
            elif name == "bypass_side":
                label = SIDE_NAMES[value] if value < len(SIDE_NAMES) else "?"
                value = f"{label}({value})"
            elif name == "bypass_result":
                value = f"{BYPASS_RESULT_NAMES[value]}({value})"
            elif name == "heading_err_x10":
                value = f"{(value - HEADING_BIAS) / 10:+.1f}deg"
            elif name == "state":
                label = STATE_NAMES[value] if value < len(STATE_NAMES) else "?"
                value = f"{label}({value})"
            parts.append(f"{name}={value}")
        else:
            parts.append(f"{name}=-")          # never published yet
    # The fault word is always meaningful: WiFi adds its own loss bit and
    # the shared fault flag even when nobody published WIFI_TOPIC_FAULT.
    parts.append(f"fault=0x{f['fault']:04x}")
    if f["fault"] & FAULT_WIFI_LOSS:
        parts.append("(WIFI_LOSS)")
    return "  ".join(parts)


# ---- Commands ---------------------------------------------------------------

def cmd_decode(a):
    print(describe_frame(bytes.fromhex(a.hex)))


# ---- REST (the car runs REST=server on port 8080) --------------------------

def _rest(a, method, path, body=None):
    """One HTTP request to the car.  Returns (status, body bytes)."""
    url = f"http://{a.host}:{a.port}{path}"
    req = urllib.request.Request(url, data=body, method=method)
    if body is not None:
        req.add_header("Content-Type", "application/octet-stream")
    try:
        with urllib.request.urlopen(req, timeout=a.timeout) as r:
            return r.status, r.read()
    except urllib.error.HTTPError as e:          # 4xx / 5xx still answered
        return e.code, e.read()
    except (urllib.error.URLError, OSError) as e:
        sys.exit(f"no answer from {url}: {e}")


def cmd_rest_cmd(a):
    payload = pack_command(a.name, a.seq, command_arg(a))
    status, body = _rest(a, "POST", "/cmd", payload)
    meaning = {200: "accepted (PING answered with a frame)", 204: "accepted",
               400: "rejected: bad command", 503: "car's command queue full"}
    print(f"POST /cmd {a.name} ({payload.hex()}) -> {status} {meaning.get(status, '')}")
    if status == 200 and body:
        print("  " + describe_frame(body))


def cmd_rest_telemetry(a):
    while True:
        status, body = _rest(a, "GET", "/telemetry")
        if status == 200:
            print(describe_frame(body), flush=True)
        else:
            print(f"GET /telemetry -> {status}", flush=True)
        if not a.watch:
            return
        try:
            time.sleep(a.interval)
        except KeyboardInterrupt:
            return


def cmd_rest_status(a):
    status, body = _rest(a, "GET", "/")
    print(f"GET / -> {status}: {body.decode(errors='replace').strip()}")


def cmd_selftest(_a):
    assert FRAME_BITS == 149 and FRAME_BYTES == 19
    assert len(TOPIC_NAMES) == 14 and TOPIC_NAMES[-1] == "fault"
    cases = [
        {n: (1 << b) - 1 for n, b in FRAME_FIELDS},          # all max
        {n: 0 for n, _ in FRAME_FIELDS},                     # all zero
        {n: 0xAAAA & ((1 << b) - 1) for n, b in FRAME_FIELDS},  # 1010...
    ]
    for c in cases:
        assert unpack_bits(pack_bits(c, FRAME_FIELDS), FRAME_FIELDS) == c, c
    status_frame = pack_bits(
        {"present": 1 << TOPIC_NAMES.index("obstacle_status"),
         "obstacle_status": 5},
        FRAME_FIELDS,
    )
    assert "obstacle_status=VERIFYING(5)" in describe_frame(status_frame)
    err_frame = pack_bits(
        {"present": 1 << TOPIC_NAMES.index("heading_err_x10"),
         "heading_err_x10": HEADING_BIAS - 53},
        FRAME_FIELDS,
    )
    assert "heading_err_x10=-5.3deg" in describe_frame(err_frame)
    assert pack_command("stop", 9, 7) == bytes([0x49, 7, 0])
    assert pack_command("start", 31, -1) == bytes([0xFA, 0xFF, 0xFF])
    assert pack_command("estop") == bytes([0x04])
    # S1-U27: DRIVE FORWARD_LEFT throttle 9, seq 12.
    assert drive_arg("forward_left", 9) == 0x4B
    assert pack_command("drive", 12, drive_arg("forward_left", 9)) == bytes([0x65, 0x4B, 0])
    assert drive_arg("stop", 0) == 0
    assert drive_arg("reverse", 15) == 0x7E
    for bad in (("stop", 3), ("forward", 0), ("forward", 16)):
        try:
            drive_arg(*bad)
        except ValueError:
            continue
        raise AssertionError(f"drive_arg{bad} should be rejected")
    # S1-U32: SET_MODE 0/1/2, id 6.
    assert pack_command("set_mode", 17, set_mode_arg("manual")) == bytes([0x8E, 0, 0])
    assert pack_command("set_mode", 18, set_mode_arg("auto")) == bytes([0x96, 1, 0])
    assert pack_command("set_mode", 19, set_mode_arg("arm")) == bytes([0x9E, 2, 0])
    state_frame = pack_bits({"present": 1 << TOPIC_NAMES.index("state"),
                             "state": 1}, FRAME_FIELDS)
    assert "state=MANUAL(1)" in describe_frame(state_frame)
    assert len(state_frame) == 19 and "barcode" not in describe_frame(state_frame)
    print("selftest: OK (frame 149 bits = 19 bytes, no hump peak; "
          "commands match the C tests)")


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="action", required=True)

    def add_cmd_args(sp):
        sp.add_argument("name", choices=sorted(CMD_IDS))
        sp.add_argument("--seq", type=int, default=0, help="0..31")
        sp.add_argument("--arg", type=int, default=None, help="signed 16-bit, optional")
        sp.add_argument("--mode", choices=list(DRIVE_MODES), default="stop",
                        help="drive only")
        sp.add_argument("--throttle", type=int, default=None,
                        help=f"drive only, 1..{THROTTLE_MAX} (default 8; 0 for stop)")
        sp.add_argument("--to", choices=list(SET_MODES), default=None,
                        help="set_mode only: manual, auto (disarmed) or arm (AUTO)")

    sp = sub.add_parser("decode", help="decode one telemetry frame given as hex")
    sp.add_argument("--hex", required=True, help="one payload as hex")
    sp.set_defaults(func=cmd_decode)

    def add_rest_args(sp):
        sp.add_argument("--host", required=True, help="the car's IP")
        sp.add_argument("--port", type=int, default=8080)
        sp.add_argument("--timeout", type=float, default=3.0)

    sp = sub.add_parser("rest-cmd", help="POST a command to the car's REST server")
    add_cmd_args(sp)
    add_rest_args(sp)
    sp.set_defaults(func=cmd_rest_cmd)

    sp = sub.add_parser("rest-telemetry", help="GET and decode the car's telemetry")
    add_rest_args(sp)
    sp.add_argument("--watch", action="store_true", help="repeat until Ctrl+C")
    sp.add_argument("--interval", type=float, default=1.0)
    sp.set_defaults(func=cmd_rest_telemetry)

    sp = sub.add_parser("rest-status", help="GET the car's one-line status")
    add_rest_args(sp)
    sp.set_defaults(func=cmd_rest_status)

    sp = sub.add_parser("selftest", help="check pack/unpack agree")
    sp.set_defaults(func=cmd_selftest)

    a = p.parse_args()
    try:
        a.func(a)
    except ValueError as e:
        sys.exit(f"error: {e}")


if __name__ == "__main__":
    main()
