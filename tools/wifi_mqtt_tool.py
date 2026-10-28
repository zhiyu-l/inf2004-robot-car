#!/usr/bin/env python3
"""
wifi_mqtt_tool.py - laptop side of the Buddy 1 WiFi/MQTT link (car22).

Since the minimum-bit change requirement, the car sends and expects compact
BINARY payloads, so mosquitto_pub -m "stop" and plain mosquitto_sub no
longer work on their own.  This tool packs commands and unpacks telemetry
using the same bit layout as app_program/subsystem1/subsystem1.h.
If you change a WIFI_BITS_* value there, change FRAME_FIELDS here too.

No install needed for the mosquitto workflow (Python 3 standard library):

  Send a command (writes a binary file, then let mosquitto send it):
    python tools/wifi_mqtt_tool.py cmd stop --arg 7 --out cmd.bin
    mosquitto_pub -h <broker> -t car22/cmd -f cmd.bin

  Watch telemetry (mosquitto prints each payload as hex, this decodes it):
    mosquitto_sub -h <broker> -t car22/telemetry -t mtk3smp-pico/heartbeat -F "%t %x" | python tools/wifi_mqtt_tool.py decode

  Decode one payload by hand:
    python tools/wifi_mqtt_tool.py decode --hex 0c08...

Optional direct mode (pip install paho-mqtt):
    python tools/wifi_mqtt_tool.py send estop --host <broker>
    python tools/wifi_mqtt_tool.py listen --host <broker>

Check the packer and unpacker agree with each other:
    python tools/wifi_mqtt_tool.py selftest
"""

import argparse
import re
import sys

TEL_TOPIC = "car22/telemetry"
CMD_TOPIC = "car22/cmd"
HB_TOPIC = "mtk3smp-pico/heartbeat"   # MQTT_TOPIC in config/wifi_secrets.h

# ---- Telemetry frame: (name, bits), in wire order, LSB first -------------
# Mirrors the table in subsystem1.h.  6 "present" bits = WIFI_TOPIC_COUNT.
FRAME_FIELDS = [
    ("seq", 8),
    ("link", 3),
    ("present", 6),
    ("state", 3),
    ("distance_cm", 10),
    ("hump_peak_mm", 7),
    ("obstacle_cm_x10", 12),
    ("barcode", 6),
    ("fault", 16),
]
FRAME_BITS = sum(b for _, b in FRAME_FIELDS)        # 71
FRAME_BYTES = (FRAME_BITS + 7) // 8                 # 9

# Order of the "present" bits = WIFI_TOPIC enum order.
TOPIC_NAMES = ["state", "distance_cm", "hump_peak_mm",
               "obstacle_cm_x10", "barcode", "fault"]

LINK_NAMES = ["INIT", "JOINING", "WAIT_IP", "CONNECTING",
              "CONNECTED", "RECOVERING", "RADIO_FAULT"]

FAULT_WIFI_LOSS = 1 << 15                           # WIFI_FAULT_WIFI_LOSS

# ---- Commands: byte 0 = id (bits 0-2) | seq (bits 3-7) -------------------
CMD_IDS = {"stop": 1, "start": 2, "ping": 3, "estop": 4}  # WIFI_CMD_*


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
            parts.append(f"{name}={f[name]}")
        else:
            parts.append(f"{name}=-")          # never published yet
    # The fault word is always meaningful: WiFi adds its own loss bit and
    # the shared fault flag even when nobody published WIFI_TOPIC_FAULT.
    parts.append(f"fault=0x{f['fault']:04x}")
    if f["fault"] & FAULT_WIFI_LOSS:
        parts.append("(WIFI_LOSS)")
    return "  ".join(parts)


def describe(topic, data):
    if topic == HB_TOPIC and len(data) == 2:
        return f"heartbeat {int.from_bytes(data, 'little')}"
    if topic in (TEL_TOPIC, None):
        return describe_frame(data)
    return f"{topic}: {data.hex()}"


# ---- Commands ---------------------------------------------------------------

def cmd_cmd(a):
    payload = pack_command(a.name, a.seq, a.arg)
    with open(a.out, "wb") as fh:
        fh.write(payload)
    print(f"{a.name}: {len(payload)} byte(s) {payload.hex()} -> {a.out}")
    print(f"send with: mosquitto_pub -h <broker> -t {CMD_TOPIC} -f {a.out}")


def cmd_decode(a):
    if a.hex:
        print(describe(None, bytes.fromhex(a.hex)))
        return
    # Lines from: mosquitto_sub ... -F "%t %x"
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        m = re.match(r"^(\S+)\s+([0-9a-fA-F]*)$", line)
        if not m:
            print(f"? {line}")
            continue
        print(describe(m.group(1), bytes.fromhex(m.group(2))), flush=True)


def _paho_client():
    try:
        import paho.mqtt.client as mqtt
    except ImportError:
        sys.exit("paho-mqtt is not installed: pip install paho-mqtt "
                 "(or use the mosquitto commands in --help)")
    try:   # paho-mqtt 2.x
        return mqtt, mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    except AttributeError:   # paho-mqtt 1.x
        return mqtt, mqtt.Client()


def cmd_send(a):
    _, client = _paho_client()
    client.connect(a.host, a.port)
    client.loop_start()
    payload = pack_command(a.name, a.seq, a.arg)
    info = client.publish(CMD_TOPIC, payload, qos=1)
    info.wait_for_publish()
    client.loop_stop()
    client.disconnect()
    print(f"sent {a.name} ({payload.hex()}) to {CMD_TOPIC}")


def cmd_listen(a):
    _, client = _paho_client()

    def on_message(_c, _u, msg):
        print(describe(msg.topic, msg.payload), flush=True)

    client.on_message = on_message
    client.connect(a.host, a.port)
    client.subscribe([(TEL_TOPIC, 0), (HB_TOPIC, 0)])
    print(f"listening on {TEL_TOPIC} and {HB_TOPIC} at {a.host}:{a.port} (Ctrl+C to stop)")
    try:
        client.loop_forever()
    except KeyboardInterrupt:
        pass


def cmd_selftest(_a):
    assert FRAME_BITS == 71 and FRAME_BYTES == 9
    cases = [
        {n: (1 << b) - 1 for n, b in FRAME_FIELDS},          # all max
        {n: 0 for n, _ in FRAME_FIELDS},                     # all zero
        {"seq": 200, "link": 4, "present": 0x3F, "state": 5,
         "distance_cm": 682, "hump_peak_mm": 85, "obstacle_cm_x10": 2730,
         "barcode": 21, "fault": 0x2AAA},
    ]
    for c in cases:
        assert unpack_bits(pack_bits(c, FRAME_FIELDS), FRAME_FIELDS) == c, c
    assert pack_command("stop", 9, 7) == bytes([0x49, 7, 0])
    assert pack_command("start", 31, -1) == bytes([0xFA, 0xFF, 0xFF])
    assert pack_command("estop") == bytes([0x04])
    print("selftest: OK (frame 71 bits = 9 bytes; commands match the C tests)")


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="action", required=True)

    def add_cmd_args(sp):
        sp.add_argument("name", choices=sorted(CMD_IDS))
        sp.add_argument("--seq", type=int, default=0, help="0..31")
        sp.add_argument("--arg", type=int, default=None, help="signed 16-bit, optional")

    sp = sub.add_parser("cmd", help="write a binary command file for mosquitto_pub -f")
    add_cmd_args(sp)
    sp.add_argument("--out", default="cmd.bin")
    sp.set_defaults(func=cmd_cmd)

    sp = sub.add_parser("decode", help="decode mosquitto_sub -F \"%%t %%x\" lines, or --hex")
    sp.add_argument("--hex", help="one payload as hex")
    sp.set_defaults(func=cmd_decode)

    for name, func, helptext in (("send", cmd_send, "send a command (needs paho-mqtt)"),
                                 ("listen", cmd_listen, "print telemetry (needs paho-mqtt)")):
        sp = sub.add_parser(name, help=helptext)
        if name == "send":
            add_cmd_args(sp)
        sp.add_argument("--host", required=True)
        sp.add_argument("--port", type=int, default=1883)
        sp.set_defaults(func=func)

    sp = sub.add_parser("selftest", help="check pack/unpack agree")
    sp.set_defaults(func=cmd_selftest)

    a = p.parse_args()
    try:
        a.func(a)
    except ValueError as e:
        sys.exit(f"error: {e}")


if __name__ == "__main__":
    main()
