#!/usr/bin/env python3
"""
Subscribe to telemetry pushes from a MeshCore sensor node, via a WiFi companion radio.

    PC --TCP--> companion radio (WiFi build) --LoRa--> sensor node

The target can be a simple_sensor node, or a companion built with SENSOR_SUBSCRIPTIONS=1
(e.g. heltec_tracker_v2_companion_radio_ble_sensor). The script logs in to a sensor node
(companions have no login), sends a SUBSCRIBE (0x08) binary request, prints every telemetry
push as it arrives, and re-subscribes before the subscription expires.
Ctrl+C sends UNSUBSCRIBE (0x09) and exits.

simple_sensor prerequisite (serial CLI on the sensor), otherwise SUBSCRIBE is rejected:
    region default home        (creates, sets and saves it; type it without backspaces)

Companion-sensor prerequisites, otherwise SUBSCRIBE is rejected:
    - it has the PC's companion in its contacts
    - telemetry is allowed for that contact (MeshCore app: Settings > Telemetry)

Examples:
    python tools/sensor_subscribe.py 192.168.1.50 --sensor "Heltec Tracker V2 Sensor" --password secret
    python tools/sensor_subscribe.py 192.168.1.50 --sensor a1b2c3 --password secret \
        --watch temp:1:0.5 --watch volt:1:0.05

    # one-off setup when something else (e.g. Home Assistant) stays connected and receives pushes
    python tools/sensor_subscribe.py 192.168.1.50 --sensor a1b2c3 --forever --setup-only
    python tools/sensor_subscribe.py 192.168.1.50 --sensor a1b2c3 --unsubscribe

Only the Python standard library is needed.
"""

import argparse
import os
import socket
import struct
import sys
import time
from datetime import datetime

# ---- companion protocol (examples/companion_radio/MyMesh.cpp) ----
CMD_APP_START = 1
CMD_GET_CONTACTS = 4
CMD_SET_DEVICE_TIME = 6
CMD_RESET_PATH = 13

TIMEOUT_NEVER = 0xFFFF   # subscribe timeout meaning "until unsubscribed"
CMD_SEND_LOGIN = 26
CMD_SEND_BINARY_REQ = 50

RESP_CODE_OK = 0
RESP_CODE_ERR = 1
RESP_CODE_CONTACTS_START = 2
RESP_CODE_CONTACT = 3
RESP_CODE_END_OF_CONTACTS = 4
RESP_CODE_SELF_INFO = 5
RESP_CODE_SENT = 6

PUSH_CODE_LOGIN_SUCCESS = 0x85
PUSH_CODE_LOGIN_FAIL = 0x86
PUSH_CODE_BINARY_RESPONSE = 0x8C

ERR_NAMES = {1: "unsupported cmd", 2: "not found", 3: "table full", 4: "bad state",
             5: "file io error", 6: "illegal arg"}

# ---- sensor request types (examples/simple_sensor/SensorMesh.cpp) ----
REQ_TYPE_SUBSCRIBE = 0x08
REQ_TYPE_UNSUBSCRIBE = 0x09

ADV_TYPE_CHAT = 1
ADV_TYPE_SENSOR = 4
PUB_KEY_SIZE = 32
MAX_PATH_SIZE = 64
MAX_MIN_DELTAS = 14            # simple_sensor: sizeof(ClientInfo::extra.sensor.min_deltas)
MAX_MIN_DELTAS_COMPANION = 32  # companion SENSOR_SUBSCRIPTIONS builds (SUBS_MAX_DELTAS)

# Types usable in min_deltas: name -> (lpp type, size, multiplier, signed).
# Encoded the way the *sensor* parses them (src/helpers/sensors/LPPDataHelpers.h).
# Humidity needs sensor firmware with the LPPDataHelpers fix (1 byte, 0.5% steps); older
# firmware parsed it as 2 bytes and can't compare it correctly.
WATCH_TYPES = {
    "temp":     (103, 2, 10, True),
    "humidity": (104, 1, 2, False),
    "volt":     (116, 2, 100, False),
    "current":  (117, 2, 1000, False),
    "pressure": (115, 2, 10, False),
    "lux":      (101, 2, 1, False),
    "altitude": (121, 2, 1, True),
    "power":    (128, 2, 1, False),
    "ppm":      (125, 2, 1, False),
    "percent":  (120, 1, 1, False),
    "distance": (130, 4, 1000, False),
    # special: push when the GPS position moved more than DELTA meters since the last push
    # (companion builds with SENSOR_SUBSCRIPTIONS only; the entry holds meters, not a GPS value)
    "gps":      (136, 2, 1, False),
}
LPP_GPS = 136

# For decoding pushed telemetry, as actually written by CayenneLPP 1.6.1:
# type -> (name, size, multiplier, signed, unit)
LPP_DECODE = {
    0:   ("digital_in", 1, 1, False, ""),
    1:   ("digital_out", 1, 1, False, ""),
    2:   ("analog_in", 2, 100, True, ""),
    3:   ("analog_out", 2, 100, True, ""),
    100: ("generic", 4, 1, False, ""),
    101: ("illuminance", 2, 1, False, " lux"),
    102: ("presence", 1, 1, False, ""),
    103: ("temperature", 2, 10, True, " C"),
    104: ("humidity", 1, 2, False, " %"),
    115: ("pressure", 2, 10, False, " hPa"),
    116: ("voltage", 2, 100, False, " V"),
    117: ("current", 2, 1000, False, " A"),
    118: ("frequency", 4, 1, False, " Hz"),
    120: ("percentage", 1, 1, False, " %"),
    121: ("altitude", 2, 1, True, " m"),
    125: ("concentration", 2, 1, False, " ppm"),
    128: ("power", 2, 1, False, " W"),
    130: ("distance", 4, 1000, False, " m"),
    131: ("energy", 4, 1000, False, " kWh"),
    132: ("direction", 2, 1, False, " deg"),
    133: ("unixtime", 4, 1, False, ""),
    142: ("switch", 1, 1, False, ""),
}


def be_int(b, signed):
    return int.from_bytes(b, "big", signed=signed)


def decode_lpp(buf):
    """Yield (channel, description) for each field in a CayenneLPP buffer."""
    i = 0
    while i + 2 <= len(buf):
        ch, t = buf[i], buf[i + 1]
        i += 2
        if t == 136:  # GPS: lat 3, lon 3 (x1e4), alt 3 (x100), all signed
            if i + 9 > len(buf):
                break
            lat = be_int(buf[i:i + 3], True) / 10000
            lon = be_int(buf[i + 3:i + 6], True) / 10000
            alt = be_int(buf[i + 6:i + 9], True) / 100
            yield ch, f"gps {lat:.4f}, {lon:.4f}, {alt:.1f} m"
            i += 9
        elif t in (113, 134):  # accelerometer / gyro, 3 x int16
            if i + 6 > len(buf):
                break
            mult = 1000 if t == 113 else 100
            x, y, z = (be_int(buf[i + k:i + k + 2], True) / mult for k in (0, 2, 4))
            yield ch, f"{'accel' if t == 113 else 'gyro'} {x}, {y}, {z}"
            i += 6
        elif t in LPP_DECODE:
            name, size, mult, signed, unit = LPP_DECODE[t]
            if i + size > len(buf):
                break
            v = be_int(buf[i:i + size], signed) / mult
            if ch == 1 and t == 102:     # TELEM_GPS_FIX_INFO firmware: GPS fix flag
                yield ch, f"gps_fix {'yes' if v else 'no'}"
            elif ch == 1 and t == 0:     # TELEM_GPS_FIX_INFO firmware: satellites in view
                yield ch, f"sats {v:g}"
            else:
                yield ch, f"{name} {v:g}{unit}"
            i += size
        else:
            yield ch, f"unknown type {t}, rest: {buf[i:].hex()}"
            return


def encode_watch(spec):
    """'temp:1:0.5' -> LPP-encoded min_delta bytes."""
    try:
        name, ch, delta = spec.split(":")
        t, size, mult, _signed = WATCH_TYPES[name]
        raw = round(float(delta) * mult)
        return bytes([int(ch), t]) + raw.to_bytes(size, "big")
    except (ValueError, KeyError):
        raise argparse.ArgumentTypeError(
            f"bad --watch '{spec}', expected TYPE:CHANNEL:DELTA with TYPE one of {', '.join(WATCH_TYPES)}")


class Companion:
    """Minimal client for the companion radio's TCP frame protocol."""

    def __init__(self, host, port):
        self.sock = socket.create_connection((host, port), timeout=10)
        self.buf = b""

    def send(self, payload):
        # app -> radio: '<' + uint16 LE length + payload
        self.sock.sendall(b"<" + struct.pack("<H", len(payload)) + payload)

    def recv(self, timeout):
        """Return the next frame from the radio, or None on timeout."""
        deadline = time.monotonic() + timeout
        while True:
            # radio -> app: '>' + uint16 LE length + payload
            while self.buf and self.buf[0:1] != b">":
                self.buf = self.buf[1:]  # resync
            if len(self.buf) >= 3:
                n = struct.unpack_from("<H", self.buf, 1)[0]
                if len(self.buf) >= 3 + n:
                    frame, self.buf = self.buf[3:3 + n], self.buf[3 + n:]
                    return frame
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            self.sock.settimeout(remaining)
            try:
                chunk = self.sock.recv(4096)
            except socket.timeout:
                return None
            if not chunk:
                raise ConnectionError("companion closed the connection")
            self.buf += chunk

    def wait_for(self, codes, timeout, on_other=None):
        """Wait for a frame whose first byte is in codes; pass anything else to on_other."""
        deadline = time.monotonic() + timeout
        while True:
            frame = self.recv(max(0.0, deadline - time.monotonic()))
            if frame is None:
                return None
            if frame[0] in codes:
                return frame
            if on_other:
                on_other(frame)


def fail(msg):
    print(f"error: {msg}", file=sys.stderr)
    sys.exit(1)


def check_sent(frame, what):
    if frame is None:
        fail(f"no reply from companion to {what}")
    if frame[0] == RESP_CODE_ERR:
        code = frame[1] if len(frame) > 1 else 0
        fail(f"{what} failed: {ERR_NAMES.get(code, code)}")
    _, flood, tag, est_ms = struct.unpack_from("<BBII", frame)
    return tag, est_ms, bool(flood)


def find_sensor(comp, query):
    comp.send(bytes([CMD_GET_CONTACTS]))
    contacts = []
    while True:
        f = comp.wait_for({RESP_CODE_CONTACT, RESP_CODE_END_OF_CONTACTS, RESP_CODE_ERR}, 10)
        if f is None or f[0] == RESP_CODE_ERR:
            fail("could not read contact list")
        if f[0] == RESP_CODE_END_OF_CONTACTS:
            break
        pub = f[1:1 + PUB_KEY_SIZE]
        ctype = f[1 + PUB_KEY_SIZE]
        name_ofs = 1 + PUB_KEY_SIZE + 3 + MAX_PATH_SIZE
        name = f[name_ofs:name_ofs + 32].split(b"\0", 1)[0].decode("utf-8", "replace")
        contacts.append((pub, ctype, name))

    q = query.lower()
    matches = [c for c in contacts if c[2].lower() == q or c[0].hex().startswith(q)]
    if not matches:
        sensors = [f"  {c[0][:6].hex()}  {c[2]}" for c in contacts if c[1] in (ADV_TYPE_SENSOR, ADV_TYPE_CHAT)]
        fail(f"no contact matches '{query}'. Sensor and companion contacts on this companion:\n"
             + ("\n".join(sensors) if sensors else "  (none - has the sensor's advert been received?)"))
    if len(matches) > 1:
        fail(f"'{query}' matches {len(matches)} contacts, use a longer pubkey prefix")
    return matches[0]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("host", help="IP address / hostname of the WiFi companion radio")
    ap.add_argument("--port", type=int, default=5000, help="companion TCP port (default 5000)")
    ap.add_argument("--sensor", required=True, help="sensor contact name, or hex pubkey prefix")
    ap.add_argument("--password", default="", help="sensor login password (admin or guest)")
    ap.add_argument("--timeout-secs", type=int, default=3600,
                    help="subscription length, max 65535 (default 3600); renewed automatically")
    ap.add_argument("--renew-secs", type=int, default=600,
                    help="re-subscribe this often (default 600). Each renewal also checks the path "
                         "to the target still works, which matters if it moves around")
    ap.add_argument("--watch", action="append", type=encode_watch, metavar="TYPE:CH:DELTA",
                    help="push when this value changes by more than DELTA; repeatable. "
                         "Default: temp:1:1.0 and volt:1:0.1 (onboard MCU temp + battery)")
    ap.add_argument("--no-time-sync", action="store_true",
                    help="don't set the companion's clock from this PC")
    ap.add_argument("--forever", action="store_true",
                    help="subscription never expires (until --unsubscribe). Needs firmware that "
                         "understands it; older firmware treats it as ~18 hours")
    ap.add_argument("--push-tag", type=lambda s: int(s, 16), metavar="HEX",
                    help="32-bit tag the target puts at the start of every push (default: random). "
                         "Pushes arrive as companion frames 0x8C 00 <tag LE> <timestamp> <LPP>")
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--setup-only", action="store_true",
                      help="subscribe, print the result and exit without unsubscribing "
                           "(for when something else, e.g. Home Assistant, receives the pushes)")
    mode.add_argument("--unsubscribe", action="store_true",
                      help="cancel this companion's subscription on the target and exit")
    args = ap.parse_args()

    if args.forever:
        args.timeout_secs = TIMEOUT_NEVER
    elif not 60 <= args.timeout_secs < TIMEOUT_NEVER:
        fail(f"--timeout-secs must be between 60 and {TIMEOUT_NEVER - 1} (or use --forever)")
    min_deltas = b"".join(args.watch or [encode_watch("temp:1:1.0"), encode_watch("volt:1:0.1")])
    if not 3 <= len(min_deltas) <= MAX_MIN_DELTAS_COMPANION:
        fail(f"--watch entries total {len(min_deltas)} bytes; at most {MAX_MIN_DELTAS_COMPANION} are allowed")

    try:
        comp = Companion(args.host, args.port)
    except OSError as e:
        fail(f"can't connect to {args.host}:{args.port} ({e})")
    print(f"connected to {args.host}:{args.port}")

    comp.send(bytes([CMD_APP_START]) + bytes(7) + b"sensor_subscribe")
    f = comp.wait_for({RESP_CODE_SELF_INFO}, 10)
    if f is None:
        fail("companion did not answer APP_START (is this a WiFi companion_radio build?)")

    if not args.no_time_sync:
        # Requests are stamped with the companion's clock; the sensor rejects stale timestamps.
        comp.send(bytes([CMD_SET_DEVICE_TIME]) + struct.pack("<I", int(time.time())))
        comp.wait_for({RESP_CODE_OK, RESP_CODE_ERR}, 5)  # ERR just means its clock is already ahead

    pub, ctype, name = find_sensor(comp, args.sensor)
    is_companion = ctype == ADV_TYPE_CHAT
    print(f"{'companion' if is_companion else 'sensor'}: {name} ({pub[:6].hex()})")
    if not is_companion and not args.unsubscribe and any(w[1] == LPP_GPS for w in (args.watch or [])):
        fail("--watch gps:... is only supported by companion-sensor firmware (SENSOR_SUBSCRIPTIONS), "
             "not by simple_sensor nodes")
    if not is_companion and not args.unsubscribe and len(min_deltas) > MAX_MIN_DELTAS:
        fail(f"--watch entries total {len(min_deltas)} bytes; sensor nodes accept at most {MAX_MIN_DELTAS} "
             f"(companion-sensor firmware accepts {MAX_MIN_DELTAS_COMPANION})")

    # ---- login (sensor nodes only; companions check their telemetry permissions instead) ----
    if not is_companion:
        comp.send(bytes([CMD_SEND_LOGIN]) + pub + args.password.encode())
        _, est_ms, flood = check_sent(comp.wait_for({RESP_CODE_SENT, RESP_CODE_ERR}, 10), "login")
        print(f"logging in ({'flood' if flood else 'direct'})...")
        f = comp.wait_for({PUSH_CODE_LOGIN_SUCCESS, PUSH_CODE_LOGIN_FAIL}, est_ms / 1000 + 10)
        if f is None:
            fail("login timed out (sensor out of range, or wrong radio settings?)")
        if f[0] == PUSH_CODE_LOGIN_FAIL:
            fail("login rejected (wrong password?)")
        print("logged in")

    push_tag = args.push_tag if args.push_tag is not None else int.from_bytes(os.urandom(4), "little")

    def on_frame(frame):
        """Handle unsolicited frames; print telemetry pushes."""
        if frame[0] != PUSH_CODE_BINARY_RESPONSE or len(frame) < 10:
            return
        tag, ts = struct.unpack_from("<II", frame, 2)
        if tag != push_tag:
            return
        when = datetime.fromtimestamp(ts).strftime("%Y-%m-%d %H:%M:%S")
        fields = "  ".join(f"[ch{ch}] {desc}" for ch, desc in decode_lpp(frame[10:]))
        print(f"{when}  {fields}", flush=True)

    def reset_path():
        # forget our companion's direct path to the target, so the next request floods
        # (and the reply re-learns a path in both directions)
        comp.send(bytes([CMD_RESET_PATH]) + pub)
        comp.wait_for({RESP_CODE_OK, RESP_CODE_ERR}, 5, on_frame)

    def request_once(req, what):
        """Send a binary request; return the reply data (after the tag), or None on timeout."""
        comp.send(bytes([CMD_SEND_BINARY_REQ]) + pub + req)
        tag, est_ms, _ = check_sent(comp.wait_for({RESP_CODE_SENT, RESP_CODE_ERR}, 10, on_frame), what)
        deadline = time.monotonic() + est_ms / 1000 + 10
        while True:
            f = comp.wait_for({PUSH_CODE_BINARY_RESPONSE}, max(0.0, deadline - time.monotonic()), on_frame)
            if f is None:
                return None
            if len(f) >= 6 and struct.unpack_from("<I", f, 2)[0] == tag:
                return f[6:]
            on_frame(f)  # a push that arrived meanwhile

    def request(req, what):
        reply = request_once(req, what)
        if reply is None:
            # the target may have moved out of range of the path we were using
            print(f"no reply to {what} - resetting path and retrying as flood", flush=True)
            reset_path()
            reply = request_once(req, what)
        return reply

    def subscribe():
        req = struct.pack("<BIHBB", REQ_TYPE_SUBSCRIBE, push_tag, args.timeout_secs, 0, len(min_deltas)) + min_deltas
        reply = request(req, "subscribe")
        if reply is None or len(reply) < 2:
            return None
        expiry = struct.unpack_from("<H", reply, 0)[0]
        region = reply[4:].split(b"\0", 1)[0].decode("utf-8", "replace")
        return expiry, region

    def unsubscribe():
        comp.send(bytes([CMD_SEND_BINARY_REQ]) + pub + bytes([REQ_TYPE_UNSUBSCRIBE]))

    if args.unsubscribe:
        if request(bytes([REQ_TYPE_UNSUBSCRIBE]), "unsubscribe") is None:
            fail("no reply to unsubscribe")
        print("unsubscribed")
        return

    try:
        while True:
            result = subscribe()
            if result is None:
                if args.setup_only:
                    fail("no reply to subscribe")
                print("no reply to subscribe, retrying in 30 s", flush=True)
                renew_at = time.monotonic() + 30
            elif result[0] == 0:
                if is_companion:
                    fail("companion rejected the subscription - on it, allow telemetry for this PC's\n"
                         "companion contact (MeshCore app: Settings > Telemetry), or its table is full")
                fail("sensor rejected the subscription - set a default region on the sensor:\n"
                     "  region default home")
            else:
                expiry, region = result
                scope = f" (scope '{region}')" if region else ""
                length = "until unsubscribed" if expiry == TIMEOUT_NEVER else f"for {expiry} s"
                print(f"subscribed {length}{scope}, push tag {push_tag:08x}, watching {min_deltas.hex()}; "
                      f"pushes arrive when a value moves past its delta", flush=True)
                if args.setup_only:
                    return   # leave the subscription in place
                renew_at = time.monotonic() + max(30, min(args.renew_secs, expiry - 120))

            while time.monotonic() < renew_at:
                f = comp.recv(max(0.0, renew_at - time.monotonic()))
                if f is not None:
                    on_frame(f)
            print("renewing subscription...", flush=True)
    except KeyboardInterrupt:
        print("\nunsubscribing")
        try:
            unsubscribe()
            time.sleep(0.5)
        except OSError:
            pass


if __name__ == "__main__":
    main()
