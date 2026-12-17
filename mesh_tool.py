#!/usr/bin/env python3
"""
Heltec V3 Meshtastic Live Watcher & Mesh Interaction Tool
Zero-reset serial protobuf client + background daemon + LLM/CLI interface.
"""

import argparse
import datetime
import json
import os
import random
import re
import select
import socket
import struct
import sys
import termios
import threading
import time
from pathlib import Path
from rf_safety import assert_tx_permitted, get_region_profile

BASE_DIR = Path(os.environ.get("HELTEC_DATA_DIR", Path(__file__).resolve().parent))
SERIAL_PORT = "/dev/ttyUSB0"
SOCK_PATH = BASE_DIR / "mesh_daemon.sock"
EVENTS_LOG = BASE_DIR / "mesh_events.jsonl"
MESSAGES_LOG = BASE_DIR / "messages.log"
NODES_FILE = BASE_DIR / "nodes_state.json"
FLUSHED_FILE = BASE_DIR / "flushed_nodes.json"
DISCOVERY_LOG = BASE_DIR / "discovery_log.txt"

PORTNUMS = {
    0: "UNKNOWN_APP",
    1: "TEXT_MESSAGE_APP",
    2: "REMOTE_HARDWARE_APP",
    3: "POSITION_APP",
    4: "NODEINFO_APP",
    5: "ROUTING_APP",
    6: "ADMIN_APP",
    7: "TEXT_MESSAGE_COMPRESSED_APP",
    8: "WAYPOINT_APP",
    9: "AUDIO_APP",
    10: "DETECTION_SENSOR_APP",
    32: "REPLY_APP",
    33: "IP_TUNNEL_APP",
    34: "PAXCOUNTER_APP",
    64: "SERIAL_APP",
    65: "STORE_FORWARD_APP",
    66: "RANGE_TEST_APP",
    67: "TELEMETRY_APP",
    68: "ZPS_APP",
    69: "SIMULATOR_APP",
    70: "TRACEROUTE_APP",
    71: "NEIGHBORINFO_APP",
    72: "ATAK_PLUGIN",
    73: "MAP_REPORT_APP",
}

ROUTING_ERRORS = {
    0: "NONE (ACK)",
    1: "NO_ROUTE",
    2: "GOT_NAK",
    3: "TIMEOUT",
    4: "NO_INTERFACE",
    5: "MAX_RETRANSMIT",
    6: "NO_CHANNEL",
    7: "TOO_LARGE",
    8: "NO_RESPONSE",
    9: "DUTY_CYCLE_LIMIT",
    32: "BAD_REQUEST",
    33: "NOT_AUTHORIZED",
    34: "PKI_FAILED",
    35: "PKI_UNKNOWN_PUBKEY",
}

HW_MODELS = {
    0: "UNSET",
    4: "TLORA_V2",
    9: "TBEAM",
    37: "STATION_G1",
    43: "HELTEC_V3",
    44: "HELTEC_WSL_V3",
    48: "T_ECHO",
    69: "RPI_PICO / HW_69",
    89: "HW_89",
}

ROLES = {
    0: "CLIENT",
    1: "CLIENT_MUTE",
    2: "ROUTER",
    3: "ROUTER_CLIENT",
    4: "REPEATER",
    5: "TRACKER",
    6: "SENSOR",
    7: "TAK",
    8: "CLIENT_HIDDEN",
    9: "LOST_AND_FOUND",
    10: "TAK_TRACKER",
    11: "ROUTER_LATE",
}

ANSI_RE = re.compile(r"\x1b\[[0-9;]*m")


def now_dt():
    return datetime.datetime.now(datetime.timezone.utc).astimezone()


def now_iso():
    return now_dt().isoformat(timespec="seconds")


def epoch_to_iso(ts):
    if not ts or ts <= 0:
        return None
    try:
        local_tz = now_dt().tzinfo
        return datetime.datetime.fromtimestamp(ts, tz=local_tz).isoformat(timespec="seconds")
    except Exception:
        return None


def parse_iso(ts_str):
    if not ts_str:
        return None
    try:
        return datetime.datetime.fromisoformat(ts_str)
    except Exception:
        return None


def effective_last_heard(node_dict):
    """Return (datetime_obj, iso_str) of the most recent time a node was heard."""
    candidates = []
    for k in ("last_heard_local", "last_heard_radio"):
        val = node_dict.get(k)
        dt = parse_iso(val)
        if dt is not None:
            candidates.append((dt, val))
    if not candidates:
        return None, None
    candidates.sort(key=lambda x: x[0])
    return candidates[-1]


# --- Protobuf Wire Encoding / Decoding Helpers ---

def encode_varint(val):
    if val < 0:
        val += 1 << 64
    out = bytearray()
    while val > 0x7F:
        out.append((val & 0x7F) | 0x80)
        val >>= 7
    out.append(val & 0x7F)
    return bytes(out)


def pb_varint(fnum, val):
    return encode_varint((fnum << 3) | 0) + encode_varint(val)


def pb_fixed32(fnum, val):
    return encode_varint((fnum << 3) | 5) + struct.pack("<I", val & 0xFFFFFFFF)


def pb_bytes(fnum, b):
    if isinstance(b, str):
        b = b.encode("utf-8")
    return encode_varint((fnum << 3) | 2) + encode_varint(len(b)) + b


def decode_varint(buf, pos):
    val = 0
    shift = 0
    while pos < len(buf):
        b = buf[pos]
        pos += 1
        val |= (b & 0x7F) << shift
        if not (b & 0x80):
            return val, pos
        shift += 7
    raise ValueError("Truncated varint")


def parse_fields(buf):
    pos = 0
    out = {}
    while pos < len(buf):
        tag, pos = decode_varint(buf, pos)
        fnum = tag >> 3
        wtype = tag & 0x07
        if wtype == 0:
            val, pos = decode_varint(buf, pos)
        elif wtype == 1:
            if pos + 8 > len(buf):
                break
            val = buf[pos : pos + 8]
            pos += 8
        elif wtype == 2:
            ln, pos = decode_varint(buf, pos)
            if pos + ln > len(buf):
                break
            val = buf[pos : pos + ln]
            pos += ln
        elif wtype == 5:
            if pos + 4 > len(buf):
                break
            val = buf[pos : pos + 4]
            pos += 4
        else:
            break
        out.setdefault(fnum, []).append((wtype, val))
    return out


def get_uint(fields, fnum, default=0):
    if fnum not in fields:
        return default
    wtype, val = fields[fnum][0]
    if wtype == 0:
        return val
    if wtype == 5:
        return struct.unpack("<I", val)[0]
    return default


def get_int32(fields, fnum, default=0):
    if fnum not in fields:
        return default
    wtype, val = fields[fnum][0]
    if wtype == 0:
        if val >= (1 << 63):
            return val - (1 << 64)
        if val >= (1 << 31):
            return val - (1 << 32)
        return val
    if wtype == 5:
        return struct.unpack("<i", val)[0]
    return default


def get_float(fields, fnum, default=None):
    if fnum not in fields:
        return default
    wtype, val = fields[fnum][0]
    if wtype == 5:
        return round(struct.unpack("<f", val)[0], 4)
    return default


def get_str(fields, fnum, default=""):
    if fnum not in fields:
        return default
    wtype, val = fields[fnum][0]
    if wtype == 2:
        return val.decode("utf-8", errors="replace")
    return default


def get_bytes(fields, fnum, default=b""):
    if fnum not in fields:
        return default
    wtype, val = fields[fnum][0]
    if wtype == 2:
        return val
    return default


def decode_user(buf):
    f = parse_fields(buf)
    hw = get_uint(f, 5, 0)
    role = get_uint(f, 7, 0)
    return {
        "id": get_str(f, 1),
        "long_name": get_str(f, 2),
        "short_name": get_str(f, 3),
        "macaddr": get_bytes(f, 4).hex(),
        "hw_model": hw,
        "hw_model_name": HW_MODELS.get(hw, f"HW_{hw}"),
        "role": role,
        "role_name": ROLES.get(role, f"ROLE_{role}"),
        "public_key": get_bytes(f, 8).hex(),
    }


def decode_position(buf):
    f = parse_fields(buf)
    out = {}
    if 1 in f:
        out["latitude"] = round(get_int32(f, 1) * 1e-7, 7)
    if 2 in f:
        out["longitude"] = round(get_int32(f, 2) * 1e-7, 7)
    if 3 in f:
        out["altitude"] = get_int32(f, 3)
    if 4 in f:
        out["time"] = get_uint(f, 4)
    if 5 in f:
        out["location_source"] = get_uint(f, 5)
    if 19 in f:
        out["sats_in_view"] = get_uint(f, 19)
    return out


def decode_telemetry(buf):
    f = parse_fields(buf)
    out = {}
    if 1 in f:
        out["time"] = get_uint(f, 1)
    if 2 in f:
        dm = parse_fields(get_bytes(f, 2))
        metrics = {}
        if 1 in dm:
            metrics["battery_level"] = get_uint(dm, 1)
        if 2 in dm:
            metrics["voltage"] = get_float(dm, 2)
        if 3 in dm:
            metrics["channel_utilization"] = get_float(dm, 3)
        if 4 in dm:
            metrics["air_util_tx"] = get_float(dm, 4)
        if 5 in dm:
            metrics["uptime_seconds"] = get_uint(dm, 5)
        out["device_metrics"] = metrics
    if 3 in f:
        em = parse_fields(get_bytes(f, 3))
        env = {}
        if 1 in em:
            env["temperature"] = get_float(em, 1)
        if 2 in em:
            env["relative_humidity"] = get_float(em, 2)
        if 3 in em:
            env["barometric_pressure"] = get_float(em, 3)
        out["environment_metrics"] = env
    return out


def decode_route_discovery(buf):
    f = parse_fields(buf)

    def unpack_list(fnum, signed=False):
        res = []
        for wtype, val in f.get(fnum, []):
            if wtype == 0:
                v = val - (1 << 32) if (signed and val >= (1 << 31)) else val
                res.append(v)
            elif wtype == 5:
                res.append(struct.unpack("<i" if signed else "<I", val)[0])
            elif wtype == 2:
                pos = 0
                while pos < len(val):
                    v, pos = decode_varint(val, pos)
                    if signed and v >= (1 << 63):
                        v -= 1 << 64
                    elif signed and v >= (1 << 31):
                        v -= 1 << 32
                    res.append(v)
        return res

    route = [f"!{n:08x}" for n in unpack_list(1, signed=False)]
    snr_towards = [s / 4.0 for s in unpack_list(2, signed=True)]
    route_back = [f"!{n:08x}" for n in unpack_list(3, signed=False)]
    snr_back = [s / 4.0 for s in unpack_list(4, signed=True)]
    return {
        "route": route,
        "snr_towards_db": snr_towards,
        "route_back": route_back,
        "snr_back_db": snr_back,
    }


def open_serial_zero_reset(port=SERIAL_PORT):
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = (
        attrs[2] & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.HUPCL)
    ) | termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    attrs[4] = termios.B115200
    attrs[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return fd


def frame_to_radio(payload_bytes):
    return b"\x94\xc3" + struct.pack(">H", len(payload_bytes)) + payload_bytes


class MeshDaemon:
    def __init__(self, port=SERIAL_PORT):
        self.port = port
        self.fd = None
        self.running = True
        self.lock = threading.Lock()
        self.nodes = {}
        self.flushed_nodes = {}  # node_id -> iso_timestamp when flushed
        # Identity is learned from the radio's config dump (MyNodeInfo + own NodeInfo.user);
        # never hardcode node ID / long name / MAC / public key in source.
        self.my_node_num = 0
        self.SelfUserProto = b""
        self.rf_stats = {
            "rx_good": 0,
            "rx_bad": 0,
            "tx_good": 0,
            "tx_relay": 0,
            "last_freq_offset_hz": None,
            "last_noise_rssi": None,
            "last_noise_snr": None,
        }
        self._load_state()

    def _load_state(self):
        if NODES_FILE.exists():
            try:
                self.nodes = json.loads(NODES_FILE.read_text())
            except Exception:
                self.nodes = {}
        if FLUSHED_FILE.exists():
            try:
                self.flushed_nodes = json.loads(FLUSHED_FILE.read_text())
            except Exception:
                self.flushed_nodes = {}

    def _save_nodes(self):
        tmp = NODES_FILE.with_suffix(".tmp")
        tmp.write_text(json.dumps(self.nodes, indent=2, ensure_ascii=False))
        tmp.replace(NODES_FILE)

    def _save_flushed(self):
        tmp = FLUSHED_FILE.with_suffix(".tmp")
        tmp.write_text(json.dumps(self.flushed_nodes, indent=2, ensure_ascii=False))
        tmp.replace(FLUSHED_FILE)

    def _ensure_node(self, node_num, live_rf=False):
        nid = f"!{node_num:08x}"
        if live_rf and nid in self.flushed_nodes:
            # Node was heard live on RF again; un-flush it
            del self.flushed_nodes[nid]
            self._save_flushed()
        if nid not in self.nodes:
            self.nodes[nid] = {
                "node_num": node_num,
                "node_id": nid,
                "long_name": "",
                "short_name": "",
                "macaddr": "",
                "hw_model": 0,
                "hw_model_name": "UNSET",
                "role": 0,
                "role_name": "CLIENT",
                "public_key": "",
                "snr": None,
                "rssi": None,
                "hops_away": None,
                "relay_node": None,
                "last_heard_local": None,
                "last_heard_radio": None,
                "position": {},
                "telemetry": {},
            }
        return self.nodes[nid]

    def node_label(self, node_num):
        if node_num == 0xFFFFFFFF:
            return "^all (Broadcast)"
        nid = f"!{node_num:08x}"
        n = self.nodes.get(nid)
        if n and n.get("long_name"):
            return f"{n['long_name']} ({nid})"
        return nid

    def log_event(self, event):
        event["timestamp"] = now_iso()
        with open(EVENTS_LOG, "a", encoding="utf-8") as f:
            f.write(json.dumps(event, ensure_ascii=False) + "\n")

    def log_message_line(self, line):
        ts = now_iso()
        formatted = f"[{ts}] {line}\n"
        with open(MESSAGES_LOG, "a", encoding="utf-8") as f:
            f.write(formatted)
        sys.stdout.write(formatted)
        sys.stdout.flush()

    def handle_from_radio(self, payload):
        top = parse_fields(payload)

        # field 3: MyNodeInfo
        if 3 in top:
            mi = parse_fields(get_bytes(top, 3))
            self.my_node_num = get_uint(mi, 1, self.my_node_num)

        # field 4: NodeInfo (from config dump)
        if 4 in top:
            ni = parse_fields(get_bytes(top, 4))
            num = get_uint(ni, 1)
            if num:
                nid = f"!{num:08x}"
                # Do not re-import a flushed node from static config dump
                if nid in self.flushed_nodes and num != self.my_node_num:
                    return
                entry = self._ensure_node(num, live_rf=False)
                if 2 in ni:
                    if num == self.my_node_num:
                        self.SelfUserProto = get_bytes(ni, 2)
                    u = decode_user(get_bytes(ni, 2))
                    for k, v in u.items():
                        if v or not entry.get(k):
                            entry[k] = v
                if 3 in ni:
                    pos = decode_position(get_bytes(ni, 3))
                    if pos:
                        entry["position"].update(pos)
                if 4 in ni:
                    entry["snr"] = get_float(ni, 4)
                if 5 in ni:
                    lh_epoch = get_uint(ni, 5)
                    lh_iso = epoch_to_iso(lh_epoch)
                    if lh_iso:
                        entry["last_heard_radio"] = lh_iso
                if 6 in ni:
                    dm = decode_telemetry(pb_bytes(2, get_bytes(ni, 6)))
                    if dm:
                        entry["telemetry"].update(dm)
                if 9 in ni:
                    entry["hops_away"] = get_uint(ni, 9)
                self._save_nodes()

        # field 16: ClientNotification
        if 16 in top:
            cn = parse_fields(get_bytes(top, 16))
            msg = get_str(cn, 4)
            self.log_event({"type": "client_notification", "message": msg})
            self.log_message_line(f"[NOTIFICATION] {msg}")

        # field 2: MeshPacket (live packet received)
        if 2 in top:
            mp = parse_fields(get_bytes(top, 2))
            fr = get_uint(mp, 1)
            to = get_uint(mp, 2)
            ch = get_uint(mp, 3)
            pkt_id = get_uint(mp, 6)
            rx_snr = get_float(mp, 8)
            hop_lim = get_uint(mp, 9)
            want_ack = bool(get_uint(mp, 10))
            rx_rssi = get_int32(mp, 12, None) if 12 in mp else None
            hop_start = get_uint(mp, 15, None) if 15 in mp else None
            hops_away = (
                (hop_start - hop_lim)
                if (hop_start is not None and hop_start >= hop_lim)
                else None
            )
            relay_node = get_uint(mp, 19, None) if 19 in mp else None

            if fr:
                n = self._ensure_node(fr, live_rf=True)
                n["last_heard_local"] = now_iso()
                if rx_snr is not None:
                    n["snr"] = rx_snr
                if rx_rssi is not None:
                    n["rssi"] = rx_rssi
                if hops_away is not None:
                    n["hops_away"] = hops_away
                if relay_node is not None:
                    n["relay_node"] = f"0x{relay_node:02x}"

            ev = {
                "type": "mesh_packet",
                "packet_id": f"0x{pkt_id:08x}",
                "from": f"!{fr:08x}",
                "from_label": self.node_label(fr),
                "to": f"!{to:08x}" if to != 0xFFFFFFFF else "^all",
                "to_label": self.node_label(to),
                "channel": ch,
                "rx_snr": rx_snr,
                "rx_rssi": rx_rssi,
                "hop_limit": hop_lim,
                "hop_start": hop_start,
                "hops_away": hops_away,
                "relay_node": f"0x{relay_node:02x}" if relay_node else None,
                "want_ack": want_ack,
            }

            if 4 in mp:
                data = parse_fields(get_bytes(mp, 4))
                portnum = get_uint(data, 1)
                port_name = PORTNUMS.get(portnum, f"PORT_{portnum}")
                payload_b = get_bytes(data, 2)
                want_resp = bool(get_uint(data, 3))
                req_id = get_uint(data, 6)
                ev["portnum"] = portnum
                ev["port_name"] = port_name
                ev["want_response"] = want_resp
                if req_id:
                    ev["request_id"] = f"0x{req_id:08x}"

                sig_str = f"SNR={rx_snr}dB RSSI={rx_rssi}dBm Hops={hops_away}"

                if portnum == 1:  # TEXT_MESSAGE_APP
                    text = payload_b.decode("utf-8", errors="replace")
                    ev["text"] = text
                    self.log_message_line(
                        f"[TEXT] {self.node_label(fr)} -> {self.node_label(to)}: {text!r} ({sig_str})"
                    )
                elif portnum == 4:  # NODEINFO_APP
                    u = decode_user(payload_b)
                    ev["user"] = u
                    if fr:
                        n = self._ensure_node(fr, live_rf=True)
                        for k, v in u.items():
                            if v:
                                n[k] = v
                    self.log_message_line(
                        f"[NODEINFO] {self.node_label(fr)} ({u.get('short_name')}, {u.get('hw_model_name')}) ({sig_str})"
                    )
                elif portnum == 3:  # POSITION_APP
                    pos = decode_position(payload_b)
                    ev["position"] = pos
                    if fr and pos:
                        self._ensure_node(fr, live_rf=True)["position"].update(pos)
                    self.log_message_line(
                        f"[POSITION] {self.node_label(fr)}: {pos} ({sig_str})"
                    )
                elif portnum == 67:  # TELEMETRY_APP
                    tel = decode_telemetry(payload_b)
                    ev["telemetry"] = tel
                    if fr and tel:
                        self._ensure_node(fr, live_rf=True)["telemetry"].update(tel)
                    self.log_message_line(
                        f"[TELEMETRY] {self.node_label(fr)}: {tel} ({sig_str})"
                    )
                elif portnum == 5:  # ROUTING_APP
                    rt = parse_fields(payload_b)
                    err = get_uint(rt, 3, 0)
                    err_name = ROUTING_ERRORS.get(err, f"ERR_{err}")
                    ev["routing_error"] = err
                    ev["routing_status"] = err_name
                    self.log_message_line(
                        f"[ROUTING] {self.node_label(fr)} -> {self.node_label(to)} req=0x{req_id:08x}: {err_name} ({sig_str})"
                    )
                elif portnum == 70:  # TRACEROUTE_APP
                    rd = decode_route_discovery(payload_b)
                    ev["traceroute"] = rd
                    self.log_message_line(
                        f"[TRACEROUTE] {self.node_label(fr)} -> {self.node_label(to)}: {rd} ({sig_str})"
                    )
                else:
                    ev["payload_hex"] = payload_b.hex()
                    self.log_message_line(
                        f"[{port_name}] {self.node_label(fr)} -> {self.node_label(to)} len={len(payload_b)} ({sig_str})"
                    )
            elif 5 in mp:
                ev["encrypted_hex"] = get_bytes(mp, 5).hex()
                self.log_message_line(
                    f"[ENCRYPTED] {self.node_label(fr)} -> {self.node_label(to)} (id=0x{pkt_id:08x})"
                )

            self._save_nodes()
            self.log_event(ev)

    def handle_serial_log_line(self, line):
        clean = ANSI_RE.sub("", line).strip()
        if not clean:
            return
        if "txGood=" in clean and "rxGood=" in clean:
            m = re.search(r"txGood=(\d+),txRelay=(\d+),rxGood=(\d+),rxBad=(\d+)", clean)
            if m:
                self.rf_stats["tx_good"] = int(m.group(1))
                self.rf_stats["tx_relay"] = int(m.group(2))
                self.rf_stats["rx_good"] = int(m.group(3))
                self.rf_stats["rx_bad"] = int(m.group(4))
        elif "Corrected frequency offset:" in clean:
            m = re.search(r"Corrected frequency offset:\s*([-\d.]+)", clean)
            if m:
                self.rf_stats["last_freq_offset_hz"] = float(m.group(1))
        elif "Lora RX (" in clean:
            m = re.search(
                r"id=0x([0-9a-fA-F]+)\s+fr=0x([0-9a-fA-F]+)\s+to=0x([0-9a-fA-F]+).*?rxSNR=([-\d.]+)\s+rxRSSI=([-\d]+)\s+hopStart=(\d+)\s+relay=0x([0-9a-fA-F]+)",
                clean,
            )
            if m:
                pkt_id, fr_hex, to_hex, snr, rssi, hstart, relay = m.groups()
                fr = int(fr_hex, 16)
                if fr:
                    n = self._ensure_node(fr, live_rf=True)
                    n["snr"] = float(snr)
                    n["rssi"] = int(rssi)
                    n["relay_node"] = f"0x{relay}"
                    n["last_heard_local"] = now_iso()
                    self._save_nodes()
                self.log_event(
                    {
                        "type": "lora_raw_rx",
                        "packet_id": f"0x{pkt_id}",
                        "from": f"!{fr:08x}",
                        "to": f"!{int(to_hex, 16):08x}",
                        "rx_snr": float(snr),
                        "rx_rssi": int(rssi),
                        "hop_start": int(hstart),
                        "relay": f"0x{relay}",
                    }
                )
        elif "Ignore received packet due to error=" in clean:
            m = re.search(r"rxSNR=([-\d.]+)\s+rxRSSI=([-\d]+)", clean)
            if m:
                self.rf_stats["last_noise_snr"] = float(m.group(1))
                self.rf_stats["last_noise_rssi"] = int(m.group(2))

    # --- Outgoing Mesh Commands ---

    def send_raw_toradio(self, toradio_bytes):
        # Verify TX frequency/region safety block before transmitting any MeshPacket (field 1)
        if toradio_bytes and (toradio_bytes[0] >> 3) == 1:
            prof = get_region_profile()
            assert_tx_permitted(
                center_mhz=prof["sniff_primary"][0],
                bw_khz=prof["sniff_primary"][1],
                power_dbm=prof["max_tx_dbm"],
                region_code=prof["code"],
            )
        with self.lock:
            os.write(self.fd, frame_to_radio(toradio_bytes))

    def request_config(self):
        nonce = random.randint(1, 10000)
        self.send_raw_toradio(pb_varint(3, nonce))
        return {"status": "sent_want_config", "nonce": nonce}

    def remove_node_from_radio(self, node_num):
        """Send AdminMessage.remove_by_nodenum (field 96) to local node on ADMIN_APP (portnum 6)."""
        pkt_id = random.randint(100000, 0x7FFFFFFF)
        admin_proto = pb_varint(96, node_num)
        data_proto = pb_varint(1, 6) + pb_bytes(2, admin_proto)
        mp = (
            pb_fixed32(1, self.my_node_num)
            + pb_fixed32(2, self.my_node_num)
            + pb_bytes(4, data_proto)
            + pb_fixed32(6, pkt_id)
        )
        self.send_raw_toradio(pb_bytes(1, mp))

    def flush_stale_nodes(self, max_age_hours, dry_run=False, keep_unknown=False):
        now = now_dt()
        cutoff_secs = float(max_age_hours) * 3600.0
        my_nid = f"!{self.my_node_num:08x}"

        removed = []
        kept = []

        for nid, info in list(self.nodes.items()):
            if nid == my_nid:
                kept.append({"node_id": nid, "long_name": info.get("long_name", ""), "reason": "self"})
                continue

            dt, iso_str = effective_last_heard(info)
            if dt is None:
                if keep_unknown:
                    kept.append({"node_id": nid, "long_name": info.get("long_name", ""), "reason": "unknown_last_heard_kept"})
                    continue
                reason = "never_heard"
                age_hours = None
            else:
                age_secs = (now - dt).total_seconds()
                age_hours = round(age_secs / 3600.0, 2)
                if age_secs <= cutoff_secs:
                    kept.append(
                        {
                            "node_id": nid,
                            "long_name": info.get("long_name", ""),
                            "last_heard": iso_str,
                            "age_hours": age_hours,
                        }
                    )
                    continue
                reason = f"stale ({age_hours}h > {max_age_hours}h)"

            removed_entry = {
                "node_id": nid,
                "node_num": info.get("node_num"),
                "long_name": info.get("long_name", ""),
                "short_name": info.get("short_name", ""),
                "last_heard": iso_str,
                "age_hours": age_hours,
                "reason": reason,
            }
            removed.append(removed_entry)

            if not dry_run:
                del self.nodes[nid]
                self.flushed_nodes[nid] = now_iso()
                if info.get("node_num"):
                    try:
                        self.remove_node_from_radio(int(info["node_num"]))
                    except Exception:
                        pass

        if not dry_run and removed:
            self._save_nodes()
            self._save_flushed()
            flushed_ids = ", ".join(
                f"{r['node_id']} ({r['long_name'] or 'unnamed'})" for r in removed
            )
            self.log_event(
                {
                    "type": "cache_flush",
                    "max_age_hours": max_age_hours,
                    "removed_count": len(removed),
                    "removed": removed,
                }
            )
            self.log_message_line(
                f"[CACHE FLUSH] Flushed {len(removed)} stale node(s) older than {max_age_hours}h: {flushed_ids}"
            )

        return {
            "ok": True,
            "dry_run": dry_run,
            "max_age_hours": max_age_hours,
            "removed_count": len(removed),
            "kept_count": len(kept),
            "removed": removed,
            "kept": kept,
        }

    def send_text(self, text, dest=0xFFFFFFFF, channel=0, want_ack=True, hop_limit=3):
        pkt_id = random.randint(100000, 0x7FFFFFFF)
        data_proto = pb_varint(1, 1) + pb_bytes(2, text.encode("utf-8"))
        mp = (
            pb_fixed32(2, dest)
            + pb_varint(3, channel)
            + pb_bytes(4, data_proto)
            + pb_fixed32(6, pkt_id)
            + pb_varint(9, hop_limit)
            + pb_varint(10, 1 if want_ack else 0)
        )
        self.send_raw_toradio(pb_bytes(1, mp))
        ev = {
            "type": "tx_text",
            "packet_id": f"0x{pkt_id:08x}",
            "to": f"!{dest:08x}" if dest != 0xFFFFFFFF else "^all",
            "channel": channel,
            "text": text,
        }
        self.log_event(ev)
        self.log_message_line(f"[TX TEXT] -> {self.node_label(dest)}: {text!r} (id=0x{pkt_id:08x})")
        return ev

    def send_nodeinfo_request(self, dest=0xFFFFFFFF, hop_limit=3):
        if not self.SelfUserProto:
            raise RuntimeError("Own NodeInfo not yet received from radio config dump; retry in a few seconds")
        pkt_id = random.randint(100000, 0x7FFFFFFF)
        data_proto = pb_varint(1, 4) + pb_bytes(2, self.SelfUserProto) + pb_varint(3, 1)
        mp = (
            pb_fixed32(2, dest)
            + pb_bytes(4, data_proto)
            + pb_fixed32(6, pkt_id)
            + pb_varint(9, hop_limit)
            + pb_varint(10, 1)
        )
        self.send_raw_toradio(pb_bytes(1, mp))
        ev = {
            "type": "tx_nodeinfo_req",
            "packet_id": f"0x{pkt_id:08x}",
            "to": f"!{dest:08x}" if dest != 0xFFFFFFFF else "^all",
        }
        self.log_event(ev)
        self.log_message_line(f"[TX NODEINFO REQ] -> {self.node_label(dest)} (id=0x{pkt_id:08x})")
        return ev

    def send_traceroute(self, dest, hop_limit=3):
        pkt_id = random.randint(100000, 0x7FFFFFFF)
        data_proto = pb_varint(1, 70) + pb_bytes(2, b"") + pb_varint(3, 1)
        mp = (
            pb_fixed32(2, dest)
            + pb_bytes(4, data_proto)
            + pb_fixed32(6, pkt_id)
            + pb_varint(9, hop_limit)
            + pb_varint(10, 1)
        )
        self.send_raw_toradio(pb_bytes(1, mp))
        ev = {
            "type": "tx_traceroute",
            "packet_id": f"0x{pkt_id:08x}",
            "to": f"!{dest:08x}",
        }
        self.log_event(ev)
        self.log_message_line(f"[TX TRACEROUTE] -> {self.node_label(dest)} (id=0x{pkt_id:08x})")
        return ev

    # --- Control Socket Server ---

    def handle_client_cmd(self, req):
        cmd = req.get("cmd")
        if cmd == "status":
            return {
                "ok": True,
                "my_node_id": f"!{self.my_node_num:08x}",
                "nodes_count": len(self.nodes),
                "flushed_count": len(self.flushed_nodes),
                "rf_stats": self.rf_stats,
            }
        elif cmd == "nodes":
            return {"ok": True, "nodes": self.nodes}
        elif cmd == "sync":
            return {"ok": True, **self.request_config()}
        elif cmd == "flush":
            return self.flush_stale_nodes(
                max_age_hours=float(req.get("hours", 24.0)),
                dry_run=bool(req.get("dry_run", False)),
                keep_unknown=bool(req.get("keep_unknown", False)),
            )
        elif cmd == "send_text":
            dest = int(str(req.get("dest", "0xffffffff")).lstrip("!"), 16)
            return {
                "ok": True,
                **self.send_text(
                    req["text"],
                    dest=dest,
                    channel=int(req.get("channel", 0)),
                    want_ack=bool(req.get("want_ack", True)),
                    hop_limit=int(req.get("hop_limit", 3)),
                ),
            }
        elif cmd == "request_nodeinfo":
            dest = int(str(req.get("dest", "0xffffffff")).lstrip("!"), 16)
            return {"ok": True, **self.send_nodeinfo_request(dest=dest)}
        elif cmd == "traceroute":
            dest = int(str(req["dest"]).lstrip("!"), 16)
            return {"ok": True, **self.send_traceroute(dest=dest)}
        return {"ok": False, "error": f"Unknown cmd: {cmd}"}

    def serve_DomainSocket(self):
        if SOCK_PATH.exists():
            SOCK_PATH.unlink()
        srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        srv.bind(str(SOCK_PATH))
        srv.listen(5)
        srv.settimeout(0.5)
        while self.running:
            try:
                conn, _ = srv.accept()
            except socket.timeout:
                continue
            except Exception:
                break
            try:
                raw = conn.recv(8192).decode("utf-8")
                req = json.loads(raw)
                resp = self.handle_client_cmd(req)
                conn.sendall((json.dumps(resp) + "\n").encode("utf-8"))
            except Exception as e:
                conn.sendall((json.dumps({"ok": False, "error": str(e)}) + "\n").encode("utf-8"))
            finally:
                conn.close()
        srv.close()
        if SOCK_PATH.exists():
            SOCK_PATH.unlink()

    def run(self):
        self.fd = open_serial_zero_reset(self.port)
        self.log_message_line(f"[DAEMON] Attached to {self.port} (115200 8N1, zero-reset mode)")
        sock_thread = threading.Thread(target=self.serve_DomainSocket, daemon=True)
        sock_thread.start()

        # Sync initial NodeDB from radio
        self.request_config()

        buf = bytearray()
        line_buf = bytearray()
        try:
            while self.running:
                r, _, _ = select.select([self.fd], [], [], 0.2)
                if not r:
                    continue
                chunk = os.read(self.fd, 4096)
                if not chunk:
                    continue
                buf.extend(chunk)

                while len(buf) > 0:
                    if buf[0] == 0x94:
                        if len(buf) < 4:
                            break
                        if buf[1] == 0xC3:
                            ln = (buf[2] << 8) | buf[3]
                            if ln <= 512:
                                if len(buf) < 4 + ln:
                                    break
                                frame = bytes(buf[4 : 4 + ln])
                                del buf[: 4 + ln]
                                self.handle_from_radio(frame)
                                continue
                    b = buf.pop(0)
                    if b == 0x0A:
                        line = line_buf.decode("utf-8", errors="replace")
                        line_buf.clear()
                        self.handle_serial_log_line(line)
                    elif b != 0x0D:
                        line_buf.append(b)
        finally:
            os.close(self.fd)


def send_daemon_cmd(req):
    if not SOCK_PATH.exists():
        raise RuntimeError(
            f"Watcher daemon socket {SOCK_PATH} not found. Start daemon with: python3 mesh_tool.py watch"
        )
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.settimeout(5.0)
    s.connect(str(SOCK_PATH))
    s.sendall(json.dumps(req).encode("utf-8"))
    resp = s.recv(65536).decode("utf-8")
    s.close()
    return json.loads(resp)


def parse_dest(target):
    t = target.strip()
    if t.lower() in ("all", "^all", "broadcast", "0xffffffff"):
        return "0xffffffff"
    if t.startswith("!"):
        return t[1:]
    if t.startswith("0x") or t.startswith("0X"):
        return t[2:]
    if NODES_FILE.exists():
        nodes = json.loads(NODES_FILE.read_text())
        for nid, info in nodes.items():
            if t.lower() in (
                info.get("long_name", "").lower(),
                info.get("short_name", "").lower(),
            ):
                return nid.lstrip("!")
    return t


def main():
    parser = argparse.ArgumentParser(description="Heltec V3 Meshtastic Watcher & CLI Tool")
    sub = parser.add_subparsers(dest="subcmd", required=True)

    sub.add_parser("watch", help="Run background serial watcher & control socket daemon")
    sub.add_parser("status", help="Show daemon & radio RF status")

    p_nodes = sub.add_parser("nodes", help="List discovered mesh nodes")
    p_nodes.add_argument("--json", action="store_true", help="Output raw JSON")

    p_flush = sub.add_parser(
        "flush",
        help="Flush cached nodes that haven't been seen within the specified number of hours",
    )
    p_flush.add_argument(
        "hours",
        type=float,
        nargs="?",
        default=24.0,
        help="Max age in hours since last heard (default: 24.0)",
    )
    p_flush.add_argument(
        "--dry-run",
        action="store_true",
        help="Preview which nodes would be flushed without removing them",
    )
    p_flush.add_argument(
        "--keep-unknown",
        action="store_true",
        help="Keep nodes that have no recorded last_heard timestamp",
    )

    p_msgs = sub.add_parser("messages", help="Show recent mesh events / text messages")
    p_msgs.add_argument("-n", "--lines", type=int, default=30, help="Number of lines to show")
    p_msgs.add_argument("--text-only", action="store_true", help="Filter to text messages only")

    p_send = sub.add_parser("send", help="Broadcast a text message on the primary channel")
    p_send.add_argument("text", help="Message text (max ~200 bytes)")
    p_send.add_argument("-c", "--channel", type=int, default=0, help="Channel index (default 0)")

    p_dm = sub.add_parser("dm", help="Send a direct message to a specific node ID or name")
    p_dm.add_argument("dest", help="Node ID (e.g. !a1b2c3d4) or node name (e.g. mynode)")
    p_dm.add_argument("text", help="Message text")

    p_tr = sub.add_parser("traceroute", help="Send a traceroute request to a node")
    p_tr.add_argument("dest", help="Node ID (e.g. !a1b2c3d4) or node name (e.g. mynode)")

    p_ni = sub.add_parser("discover", help="Send a NodeInfo request (broadcast or to specific node)")
    p_ni.add_argument("dest", nargs="?", default="all", help="Target node ID/name or 'all'")

    args = parser.parse_args()

    if args.subcmd == "watch":
        daemon = MeshDaemon(SERIAL_PORT)
        daemon.run()
    elif args.subcmd == "status":
        print(json.dumps(send_daemon_cmd({"cmd": "status"}), indent=2))
    elif args.subcmd == "nodes":
        res = send_daemon_cmd({"cmd": "nodes"})
        nodes = res.get("nodes", {})
        if args.json:
            print(json.dumps(nodes, indent=2, ensure_ascii=False))
        else:
            print(
                f"{'Node ID':<11} {'Long Name':<18} {'Short':<6} {'HW Model':<16} {'Role':<10} {'Hops':<5} {'SNR':<8} {'RSSI':<8} {'Last Heard'}"
            )
            print("-" * 112)
            for nid, n in sorted(
                nodes.items(),
                key=lambda kv: (kv[1].get("hops_away") is None, kv[1].get("hops_away") or 99),
            ):
                hops = str(n.get("hops_away")) if n.get("hops_away") is not None else "-"
                snr = f"{n['snr']}dB" if n.get("snr") is not None else "-"
                rssi = f"{n['rssi']}dBm" if n.get("rssi") is not None else "-"
                _, lh = effective_last_heard(n)
                lh = lh or "-"
                print(
                    f"{nid:<11} {n.get('long_name',''):<18} {n.get('short_name',''):<6} "
                    f"{n.get('hw_model_name',''):<16} {n.get('role_name',''):<10} "
                    f"{hops:<5} {snr:<8} {rssi:<8} {lh}"
                )
    elif args.subcmd == "flush":
        res = send_daemon_cmd(
            {
                "cmd": "flush",
                "hours": args.hours,
                "dry_run": args.dry_run,
                "keep_unknown": args.keep_unknown,
            }
        )
        mode = "[DRY RUN] Would flush" if args.dry_run else "Flushed"
        print(
            f"{mode} {res.get('removed_count', 0)} node(s) older than {args.hours}h "
            f"(kept {res.get('kept_count', 0)} node(s)):"
        )
        for r in res.get("removed", []):
            name = r.get("long_name") or "(unnamed)"
            lh = r.get("last_heard") or "never"
            print(f"  - {r['node_id']} {name:<18} | last_heard={lh} | reason={r['reason']}")
    elif args.subcmd == "messages":
        if not MESSAGES_LOG.exists():
            print("No messages logged yet.")
            return
        lines = MESSAGES_LOG.read_text(encoding="utf-8").splitlines()
        if args.text_only:
            lines = [l for l in lines if "[TEXT]" in l or "[TX TEXT]" in l]
        for l in lines[-args.lines :]:
            print(l)
    elif args.subcmd == "send":
        res = send_daemon_cmd({"cmd": "send_text", "dest": "0xffffffff", "text": args.text, "channel": args.channel})
        print(json.dumps(res, indent=2))
    elif args.subcmd == "dm":
        dest = parse_dest(args.dest)
        res = send_daemon_cmd({"cmd": "send_text", "dest": dest, "text": args.text})
        print(json.dumps(res, indent=2))
    elif args.subcmd == "traceroute":
        dest = parse_dest(args.dest)
        res = send_daemon_cmd({"cmd": "traceroute", "dest": dest})
        print(json.dumps(res, indent=2))
    elif args.subcmd == "discover":
        dest = parse_dest(args.dest)
        res = send_daemon_cmd({"cmd": "request_nodeinfo", "dest": dest})
        print(json.dumps(res, indent=2))


if __name__ == "__main__":
    main()
