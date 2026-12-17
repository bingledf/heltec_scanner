#!/usr/bin/env python3
"""
iot_ap_enumerator.py — Deep Passive 802.11 Frame, IE & BLE Dissector
====================================================================
Performs 100% passive RX-only enumeration of target 2.4 GHz APs
(targets loaded from targets.local.json or $HELTEC_TARGET_SSIDS / $HELTEC_TARGET_BSSIDS)
and nearby IoT devices using the Heltec V3 WIFIDEEP and BLE passive modes.

Zero packets are transmitted during this survey.
"""

import hashlib
import json
import math
import os
import select
import struct
import sys
import termios
import time
from pathlib import Path
from datetime import datetime, timedelta, timezone
from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes
from rf_safety import get_region_profile

SERIAL_PORT = "/dev/ttyUSB0"
BASE_DIR = Path(os.environ.get("HELTEC_DATA_DIR", Path(__file__).resolve().parent))


def _load_targets():
    """Load survey targets from env vars or a gitignored targets.local.json (never hardcode)."""
    ssids = {s for s in os.environ.get("HELTEC_TARGET_SSIDS", "").split(",") if s}
    bssids = {b.upper() for b in os.environ.get("HELTEC_TARGET_BSSIDS", "").split(",") if b}
    cfg = Path(__file__).resolve().parent / "targets.local.json"
    if cfg.exists():
        data = json.loads(cfg.read_text())
        ssids |= set(data.get("ssids", []))
        bssids |= {b.upper() for b in data.get("bssids", [])}
    return ssids, bssids


TARGET_SSIDS, TARGET_BSSIDS = _load_targets()

# Known 3-byte OUIs in 802.11 MACs and Vendor Specific IEs (Tag 221)
KNOWN_OUIS = {
    "00:0C:43": "Ralink Technology Corp. / MediaTek Inc. (MT7628 / MT7688 / RT5350 SoC Radio IE)",
    "74:79:66": "Tuya Smart Inc. ('tyfilter' ASCII Magic Signature 0x747966696c746572 in Tag 221)",
    "18:FE:34": "Espressif Inc. (ESP8266 / ESP8285 Vendor IE)",
    "00:50:F2": "Microsoft Corp. (WMM/WME / WPA / WPS)",
    "00:0F:AC": "IEEE 802.11i RSN / WPA2",
    "00:10:18": "Broadcom Inc.",
    "00:90:4C": "Epigram Inc. (Broadcom 802.11n draft/HT)",
    "00:E0:4C": "Realtek Semiconductor Corp.",
    "00:0C:E7": "MediaTek Inc.",
    "50:6F:9A": "Wi-Fi Alliance (P2P / WFD / MBO)",
    "C8:47:8C": "Beken Corporation (BK7231U / BK7231T / BK7231N Wi-Fi+BLE SoC)",
}

ESP_PHY_RATES = {
    0x00: "1 Mbps (802.11b DSSS Long Preamble)",
    0x01: "2 Mbps (802.11b DSSS Long Preamble)",
    0x02: "5.5 Mbps (802.11b CCK Long Preamble)",
    0x03: "11 Mbps (802.11b CCK Long Preamble)",
    0x05: "2 Mbps (802.11b DSSS Short Preamble)",
    0x06: "5.5 Mbps (802.11b CCK Short Preamble)",
    0x07: "11 Mbps (802.11b CCK Short Preamble)",
    0x08: "48 Mbps (802.11g OFDM)",
    0x09: "24 Mbps (802.11g OFDM)",
    0x0A: "12 Mbps (802.11g OFDM)",
    0x0B: "6 Mbps (802.11g OFDM)",
    0x0C: "54 Mbps (802.11g OFDM)",
    0x0D: "36 Mbps (802.11g OFDM)",
    0x0E: "18 Mbps (802.11g OFDM)",
    0x0F: "9 Mbps (802.11g OFDM)",
}


def open_serial_no_reset(port: str) -> int:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL | termios.B115200
    attrs[2] &= ~termios.HUPCL
    attrs[3] = 0
    attrs[4] = termios.B115200
    attrs[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def send_cmd(fd: int, cmd: str):
    os.write(fd, (cmd.strip() + "\n").encode("ascii"))


def read_json_lines(fd: int, stop_types: set, timeout_s: float = 25.0):
    records = []
    buf = b""
    t0 = time.time()
    while (time.time() - t0) < timeout_s:
        r, _, _ = select.select([fd], [], [], 0.2)
        if r:
            try:
                chunk = os.read(fd, 8192)
                if chunk:
                    buf += chunk
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        s = line.decode("utf-8", errors="replace").strip()
                        if s.startswith("{") and s.endswith("}"):
                            try:
                                obj = json.loads(s)
                                records.append(obj)
                                if obj.get("type") in stop_types:
                                    return records
                            except json.JSONDecodeError:
                                pass
            except BlockingIOError:
                pass
    return records


def decode_capabilities(cap: int) -> list:
    flags = []
    mapping = [
        (0, "ESS (Infrastructure AP)"),
        (1, "IBSS (Ad-Hoc)"),
        (2, "CF-Pollable"),
        (3, "CF-Poll Request"),
        (4, "Privacy (Encryption Required)"),
        (5, "Short Preamble (802.11b high-efficiency)"),
        (6, "PBCC"),
        (7, "Channel Agility"),
        (8, "Spectrum Management (802.11h)"),
        (9, "QoS"),
        (10, "Short Slot Time (802.11g 9µs slot)"),
        (11, "APSD (Automatic Power Save Delivery)"),
        (12, "Radio Measurement (802.11k)"),
        (13, "DSSS-OFDM"),
        (14, "Delayed Block Ack"),
        (15, "Immediate Block Ack"),
    ]
    for bit, label in mapping:
        if cap & (1 << bit):
            flags.append(label)
    return flags


def decode_wps_tlvs(data: bytes) -> dict:
    wps = {}
    idx = 0
    attr_names = {
        0x104A: "version",
        0x1044: "wps_state",
        0x1057: "ap_setup_locked",
        0x1041: "selected_registrar",
        0x1012: "device_password_id",
        0x1053: "selected_registrar_config_methods",
        0x103B: "response_type",
        0x1047: "uuid_e",
        0x1021: "manufacturer",
        0x1023: "model_name",
        0x1024: "model_number",
        0x1042: "serial_number",
        0x1054: "primary_device_type",
        0x1011: "device_name",
        0x1008: "config_methods",
        0x103C: "rf_bands",
        0x1049: "vendor_extension",
    }
    while idx + 4 <= len(data):
        attr_type, attr_len = struct.unpack(">HH", data[idx:idx+4])
        idx += 4
        val = data[idx:idx+attr_len]
        idx += attr_len
        name = attr_names.get(attr_type, f"attr_0x{attr_type:04X}")
        if attr_type in (0x1021, 0x1023, 0x1024, 0x1042, 0x1011):
            wps[name] = val.decode("utf-8", errors="replace")
        else:
            wps[name] = val.hex()
    return wps


def dissect_80211_frame(raw_hex: str) -> dict:
    if not raw_hex:
        return {}
    raw = bytes.fromhex(raw_hex)
    if len(raw) < 24:
        return {"raw_len": len(raw), "raw_hex": raw_hex}

    fc0, fc1, duration = struct.unpack("<BBH", raw[0:4])
    ftype = (fc0 >> 2) & 0x03
    fsub = (fc0 >> 4) & 0x0F
    addr1 = ":".join(f"{b:02X}" for b in raw[4:10])
    addr2 = ":".join(f"{b:02X}" for b in raw[10:16])
    addr3 = ":".join(f"{b:02X}" for b in raw[16:22])
    seq_ctrl = struct.unpack("<H", raw[22:24])[0]
    seq_num = seq_ctrl >> 4
    frag_num = seq_ctrl & 0x0F

    res = {
        "frame_len": len(raw),
        "raw_hex": raw_hex,
        "fc0": f"0x{fc0:02X}",
        "fc1": f"0x{fc1:02X}",
        "type": ftype,
        "subtype": fsub,
        "duration_us": duration,
        "addr1_da": addr1,
        "addr2_sa": addr2,
        "addr3_bssid": addr3,
        "seq_num": seq_num,
        "frag_num": frag_num,
    }

    # Data frame (type 2) dissection (LLC/SNAP + IPv4/ARP/UDP)
    if ftype == 2 and len(raw) >= 32:
        hdr_len = 26 if (fsub & 0x08) else 24  # QoS Data has 2-byte QoS ctrl
        body = raw[hdr_len:]
        res["data_body_hex"] = body.hex()
        res["data_body_ascii"] = "".join(chr(b) if 32 <= b <= 126 else "." for b in body)
        if len(body) >= 8 and body[0:6] == b"\xaa\xaa\x03\x00\x00\x00":
            ethertype = struct.unpack(">H", body[6:8])[0]
            res["ethertype"] = f"0x{ethertype:04X}"
            l3 = body[8:]
            if ethertype == 0x0800 and len(l3) >= 20:  # IPv4
                ihl = (l3[0] & 0x0F) * 4
                proto = l3[9]
                src_ip = ".".join(str(b) for b in l3[12:16])
                dst_ip = ".".join(str(b) for b in l3[16:20])
                res["ipv4"] = {"src_ip": src_ip, "dst_ip": dst_ip, "proto": proto, "len": struct.unpack(">H", l3[2:4])[0]}
                l4 = l3[ihl:]
                if proto == 17 and len(l4) >= 8:  # UDP
                    sport, dport, ulen = struct.unpack(">HHH", l4[0:6])
                    upayload = l4[8:]
                    udp_info = {
                        "src_port": sport,
                        "dst_port": dport,
                        "len": ulen,
                        "payload_hex": upayload.hex(),
                        "payload_ascii": "".join(chr(b) if 32 <= b <= 126 else "." for b in upayload),
                    }
                    # Check for Tuya v3.5 (0x00006699) UDP Port 6667 Broadcast
                    if dport == 6667 and len(upayload) >= 34 and upayload[0:4] == b"\x00\x00\x66\x99":
                        tuya_key = hashlib.md5(b"yGAdlopoPVldABfn").digest()
                        ver_unk, seq_no, cmd_id, pay_len = struct.unpack(">HIII", upayload[4:18])
                        iv = upayload[18:30]
                        # If full frame captured, last 4 bytes are 0x00009966 and 16 bytes before that are GCM tag
                        if upayload.endswith(b"\x00\x00\x99\x66") and len(upayload) >= 50:
                            ct = upayload[30:-20]
                            gcm_tag = upayload[-20:-4].hex()
                        else:
                            ct = upayload[30:]
                            gcm_tag = None
                        ctr = iv + b"\x00\x00\x00\x02"
                        dec = Cipher(algorithms.AES(tuya_key), modes.CTR(ctr)).decryptor().update(ct)
                        retcode = struct.unpack(">I", dec[0:4])[0] if len(dec) >= 4 else None
                        json_bytes = dec[4:] if len(dec) >= 4 else dec
                        json_str = json_bytes.decode("utf-8", errors="replace")
                        parsed_json = None
                        try:
                            parsed_json = json.loads(json_str)
                        except Exception:
                            pass
                        udp_info["tuya_v35_decoded"] = {
                            "magic": "0x00006699",
                            "seq_no": seq_no,
                            "cmd_id": f"0x{cmd_id:04X}",
                            "payload_len": pay_len,
                            "iv_hex": iv.hex(),
                            "gcm_tag_hex": gcm_tag,
                            "retcode": retcode,
                            "decrypted_str": json_str,
                            "decrypted_json": parsed_json,
                        }
                    res["udp"] = udp_info
    # Probe Request (type 0, subtype 4) dissection
    elif ftype == 0 and fsub == 4 and len(raw) >= 24:
        idx = 24
        probed_ssid = ""
        ies = []
        while idx + 2 <= len(raw):
            tid, tlen = raw[idx], raw[idx+1]
            idx += 2
            tval = raw[idx:idx+tlen]
            idx += tlen
            if tid == 0:
                probed_ssid = tval.decode("utf-8", errors="replace")
            ies.append({"tag": tid, "len": tlen, "hex": tval.hex()})
        res["probed_ssid"] = probed_ssid
        res["probe_req_ies"] = ies

    # Beacon (subtype 8) or Probe Response (subtype 5)
    if ftype == 0 and fsub in (5, 8) and len(raw) >= 36:
        tsf, beacon_int, cap_info = struct.unpack("<QHH", raw[24:36])
        uptime_sec = tsf / 1_000_000.0
        res["tsf_us"] = tsf
        res["uptime_sec"] = round(uptime_sec, 3)
        res["uptime_human"] = str(timedelta(seconds=int(uptime_sec)))
        res["beacon_interval_tu"] = beacon_int
        res["beacon_interval_ms"] = round(beacon_int * 1.024, 3)
        res["capability_hex"] = f"0x{cap_info:04X}"
        res["capabilities"] = decode_capabilities(cap_info)

        # Parse Information Elements (IEs) starting at byte 36
        ies = []
        ssid = ""
        supported_rates = []
        ext_rates = []
        ds_channel = None
        tim_info = None
        country_info = None
        erp_info = None
        ht_caps = None
        ht_op = None
        ext_caps = None
        vendor_ies = []

        idx = 36
        while idx + 2 <= len(raw):
            tag_id = raw[idx]
            tag_len = raw[idx + 1]
            idx += 2
            if idx + tag_len > len(raw):
                tag_val = raw[idx:]
                idx = len(raw)
            else:
                tag_val = raw[idx:idx + tag_len]
                idx += tag_len

            ie_entry = {"tag_id": tag_id, "len": tag_len, "hex": tag_val.hex()}

            if tag_id == 0:  # SSID
                ssid = tag_val.decode("utf-8", errors="replace")
                ie_entry["name"] = "SSID"
                ie_entry["value"] = ssid
            elif tag_id == 1:  # Supported Rates
                rates = []
                for b in tag_val:
                    r_mbps = (b & 0x7F) * 0.5
                    basic = " (B)" if (b & 0x80) else ""
                    rates.append(f"{r_mbps:g}{basic}")
                supported_rates = rates
                ie_entry["name"] = "Supported Rates"
                ie_entry["value"] = rates
            elif tag_id == 3 and len(tag_val) >= 1:  # DS Parameter Set
                ds_channel = tag_val[0]
                ie_entry["name"] = "DS Parameter Set (Channel)"
                ie_entry["value"] = ds_channel
            elif tag_id == 5 and len(tag_val) >= 3:  # TIM
                dtim_cnt = tag_val[0]
                dtim_per = tag_val[1]
                bmp_ctrl = tag_val[2]
                pvb = tag_val[3:].hex()
                tim_info = {
                    "dtim_count": dtim_cnt,
                    "dtim_period": dtim_per,
                    "bitmap_control": f"0x{bmp_ctrl:02X}",
                    "multicast_buffered": bool(bmp_ctrl & 0x01),
                    "partial_virtual_bitmap_hex": pvb,
                    "any_sta_traffic_buffered": any(b != 0 for b in tag_val[3:]) or bool(bmp_ctrl & 0x01),
                }
                ie_entry["name"] = "TIM (Traffic Indication Map)"
                ie_entry["value"] = tim_info
            elif tag_id == 7 and len(tag_val) >= 3:  # Country Info
                cc = tag_val[0:2].decode("ascii", errors="replace")
                env = chr(tag_val[2]) if 32 <= tag_val[2] <= 126 else f"0x{tag_val[2]:02X}"
                triplets = []
                t_idx = 3
                while t_idx + 3 <= len(tag_val):
                    triplets.append({
                        "first_ch": tag_val[t_idx],
                        "num_ch": tag_val[t_idx + 1],
                        "max_tx_dbm": tag_val[t_idx + 2],
                    })
                    t_idx += 3
                country_info = {"country_code": cc, "environment": env, "subbands": triplets}
                ie_entry["name"] = "Country Information"
                ie_entry["value"] = country_info
            elif tag_id in (42, 47) and len(tag_val) >= 1:  # ERP Info
                erp_byte = tag_val[0]
                erp_info = {
                    "raw": f"0x{erp_byte:02X}",
                    "non_erp_present": bool(erp_byte & 0x01),
                    "use_protection": bool(erp_byte & 0x02),
                    "barker_preamble_mode": bool(erp_byte & 0x04),
                }
                ie_entry["name"] = f"ERP Information (Tag {tag_id})"
                ie_entry["value"] = erp_info
            elif tag_id == 45 and len(tag_val) >= 26:  # HT Capabilities (802.11n)
                ht_cap_info = struct.unpack("<H", tag_val[0:2])[0]
                ampdu_param = tag_val[2]
                rx_mcs_mask = tag_val[3:13]
                active_mcs = [i for i in range(77) if (rx_mcs_mask[i // 8] & (1 << (i % 8)))]
                spatial_streams = sum(1 for s in range(4) if rx_mcs_mask[s] != 0)
                ht_caps = {
                    "ht_cap_info_hex": f"0x{ht_cap_info:04X}",
                    "ldpc_coding": bool(ht_cap_info & (1 << 0)),
                    "forty_mhz_supported": bool(ht_cap_info & (1 << 1)),
                    "sm_power_save": (ht_cap_info >> 2) & 0x03,
                    "greenfield": bool(ht_cap_info & (1 << 4)),
                    "short_gi_20mhz": bool(ht_cap_info & (1 << 5)),
                    "short_gi_40mhz": bool(ht_cap_info & (1 << 6)),
                    "tx_stbc": bool(ht_cap_info & (1 << 7)),
                    "rx_stbc_streams": (ht_cap_info >> 8) & 0x03,
                    "max_amsdu_7935": bool(ht_cap_info & (1 << 11)),
                    "dsss_cck_40mhz": bool(ht_cap_info & (1 << 12)),
                    "max_ampdu_len_bytes": (1 << (13 + (ampdu_param & 0x03))) - 1,
                    "min_mpdu_start_spacing_code": (ampdu_param >> 2) & 0x07,
                    "spatial_streams": spatial_streams,
                    "supported_mcs_indices": active_mcs,
                    "rx_mcs_bitmask_hex": rx_mcs_mask.hex(),
                }
                ie_entry["name"] = "HT Capabilities (802.11n)"
                ie_entry["value"] = ht_caps
            elif tag_id == 50:  # Extended Supported Rates
                erates = []
                for b in tag_val:
                    r_mbps = (b & 0x7F) * 0.5
                    basic = " (B)" if (b & 0x80) else ""
                    erates.append(f"{r_mbps:g}{basic}")
                ext_rates = erates
                ie_entry["name"] = "Extended Supported Rates"
                ie_entry["value"] = erates
            elif tag_id == 61 and len(tag_val) >= 6:  # HT Operation
                prim_ch = tag_val[0]
                ht_op_1 = tag_val[1]
                ht_op_2 = struct.unpack("<H", tag_val[2:4])[0]
                sec_offset_map = {0: "None (20 MHz)", 1: "Above (+1)", 3: "Below (-1)"}
                ht_op = {
                    "primary_channel": prim_ch,
                    "secondary_channel_offset": sec_offset_map.get(ht_op_1 & 0x03, f"Unknown ({ht_op_1 & 0x03})"),
                    "sta_channel_width": "20/40 MHz" if (ht_op_1 & 0x04) else "20 MHz Only",
                    "rifs_mode": bool(ht_op_1 & 0x08),
                    "ht_protection_mode": ht_op_2 & 0x03,
                    "non_gf_stas_present": bool(ht_op_2 & 0x04),
                    "obss_non_ht_stas_present": bool(ht_op_2 & 0x10),
                }
                ie_entry["name"] = "HT Operation (802.11n)"
                ie_entry["value"] = ht_op
            elif tag_id == 127:  # Extended Capabilities
                ext_caps = tag_val.hex()
                ie_entry["name"] = "Extended Capabilities"
                ie_entry["value"] = ext_caps
            elif tag_id == 221 and len(tag_val) >= 3:  # Vendor Specific IE
                oui = ":".join(f"{b:02X}" for b in tag_val[0:3])
                vtype = tag_val[3] if len(tag_val) >= 4 else None
                vbody = tag_val[4:] if len(tag_val) >= 4 else b""
                v_ascii = "".join(chr(b) if 32 <= b <= 126 else "." for b in vbody)
                v_entry = {
                    "oui": oui,
                    "vendor_name": KNOWN_OUIS.get(oui, "Unknown / Custom Vendor OUI"),
                    "vendor_type": vtype,
                    "body_hex": vbody.hex(),
                    "body_ascii": v_ascii,
                    "full_hex": tag_val.hex(),
                }
                if oui == "00:50:F2" and vtype == 2:
                    v_entry["protocol"] = "Microsoft WMM/WME (QoS Multimedia Extensions)"
                elif oui == "00:50:F2" and vtype == 4:
                    v_entry["protocol"] = "Wi-Fi Protected Setup (WPS)"
                    v_entry["wps_attributes"] = decode_wps_tlvs(vbody)
                elif oui == "00:50:F2" and vtype == 1:
                    v_entry["protocol"] = "WPA1 Information Element"
                vendor_ies.append(v_entry)
                ie_entry["name"] = f"Vendor Specific ({oui})"
                ie_entry["value"] = v_entry

            ies.append(ie_entry)

        res["ssid"] = ssid
        res["ds_channel"] = ds_channel
        res["supported_rates_mbps"] = supported_rates
        res["extended_rates_mbps"] = ext_rates
        res["80211n_supported"] = ht_caps is not None
        res["tim"] = tim_info
        res["country"] = country_info
        res["erp"] = erp_info
        res["ht_capabilities"] = ht_caps
        res["ht_operation"] = ht_op
        res["extended_capabilities_hex"] = ext_caps
        res["vendor_specific_ies"] = vendor_ies
        res["all_ie_tags_in_order"] = [ie["tag_id"] for ie in ies]
        res["ies_detailed"] = ies

    return res


def main():
    print("[*] Connecting to Heltec V3 Spectrum Scanner on /dev/ttyUSB0...")
    fd = open_serial_no_reset(SERIAL_PORT)
    time.sleep(0.2)
    send_cmd(fd, "PAUSE")
    time.sleep(0.3)
    termios.tcflush(fd, termios.TCIOFLUSH)

    # 1. Verify firmware version / status
    send_cmd(fd, "STATUS")
    status_recs = read_json_lines(fd, {"status"}, timeout_s=3.0)
    print(f"[*] Scanner Status: {json.dumps(status_recs[-1] if status_recs else {})}")

    # 2. Run two long passive 802.11 Promiscuous Captures on Channel 6 (2437 MHz)
    # (the channel the configured targets operate on).
    print("[*] Running 12-second 100% Passive 802.11 Promiscuous Capture on Channel 6 (2437 MHz)...")
    send_cmd(fd, "WIFIDEEP 6 12000")
    ch6_recs = read_json_lines(fd, {"wifideep_done"}, timeout_s=16.0)
    print(f"[*] Channel 6 Passive Capture returned {len(ch6_recs)} telemetry records.")

    # 3. Also run a second 8-second capture on Channel 6 after a brief pause to measure
    # long-baseline TSF clock stability & verify beacon sequence continuity
    time.sleep(1.0)
    print("[*] Running second 8-second Passive 802.11 Promiscuous Capture on Channel 6...")
    send_cmd(fd, "WIFIDEEP 6 8000")
    ch6_pass2_recs = read_json_lines(fd, {"wifideep_done"}, timeout_s=12.0)
    print(f"[*] Channel 6 Pass 2 returned {len(ch6_pass2_recs)} telemetry records.")

    # 4. Also check Channel 12 for comparison
    print("[*] Running 4-second Passive 802.11 Promiscuous Capture on Channel 12 (comparison)...")
    send_cmd(fd, "WIFIDEEP 12 4000")
    ch12_recs = read_json_lines(fd, {"wifideep_done"}, timeout_s=8.0)
    print(f"[*] Channel 12 Capture returned {len(ch12_recs)} telemetry records.")

    # 5. Run a 10-second 100% Passive BLE Advertisement Scan (2402/2426/2480 MHz)
    # to check if the configured targets are also broadcasting Tuya BLE (0xFD50 / 0xA201)
    print("[*] Running 10-second 100% Passive BLE Advertisement Scan...")
    send_cmd(fd, "BLE 10")
    ble_recs = read_json_lines(fd, {"ble_scan_done"}, timeout_s=15.0)
    print(f"[*] BLE Passive Scan returned {len(ble_recs)} records.")

    # Return scanner to default live sweep mode
    f1, f2, st, _ = get_region_profile()["ism_sweep"]
    send_cmd(fd, f"RANGE {f1:.1f} {f2:.1f} {st:.1f} 25")
    time.sleep(0.1)
    send_cmd(fd, "RESUME")
    os.close(fd)

    # Process and dissect all BSS records and packets
    now_local = datetime.now().astimezone()
    dissected_bss = {}
    for pass_name, recs in [("ch6_pass1", ch6_recs), ("ch6_pass2", ch6_pass2_recs), ("ch12_pass1", ch12_recs)]:
        for r in recs:
            if r.get("type") == "wifideep_bss":
                bssid = r["bssid"]
                oui = bssid[:8]
                beacon_dissected = dissect_80211_frame(r.get("beacon_hex", ""))
                proberesp_dissected = dissect_80211_frame(r.get("proberesp_hex", "")) if r.get("proberesp_hex") else None

                # Compute TSF clock drift in ppm and exact boot time
                delta_rx_us = r["last_rx_us"] - r["first_rx_us"]
                delta_tsf_us = r["last_tsf"] - r["first_tsf"]
                clock_drift_ppm = None
                if delta_rx_us > 500_000 and delta_tsf_us > 0:
                    clock_drift_ppm = round(((delta_tsf_us - delta_rx_us) / delta_rx_us) * 1_000_000.0, 2)

                seq_span = (r["last_seq"] - r["first_seq"]) % 4096
                non_beacon_frames_inferred = max(0, seq_span - max(0, r["beacons"] - 1)) if r["beacons"] > 1 else 0

                uptime_s = r["last_tsf"] / 1_000_000.0 if r["last_tsf"] > 0 else 0
                boot_time_iso = (now_local - timedelta(seconds=uptime_s)).isoformat() if uptime_s > 0 else None

                entry = {
                    "pass": pass_name,
                    "bssid": bssid,
                    "oui": oui,
                    "oui_vendor": KNOWN_OUIS.get(oui, "Unknown"),
                    "ssid": beacon_dissected.get("ssid") or (proberesp_dissected or {}).get("ssid", "<HIDDEN>"),
                    "channel": r["ch"],
                    "secondary_channel": r["sec_ch"],
                    "beacons_captured": r["beacons"],
                    "probe_responses_captured": r["probe_resps"],
                    "data_packets_captured": r["data_pkts"],
                    "other_mgmt_captured": r["other_mgmt"],
                    "rssi_min_dbm": r["rssi_min"],
                    "rssi_max_dbm": r["rssi_max"],
                    "rssi_avg_dbm": r["rssi_avg"],
                    "noise_floor_dbm": r["noise_floor"],
                    "snr_db": round(r["rssi_avg"] - r["noise_floor"], 2),
                    "phy_sig_mode": {0: "802.11b/g (Legacy)", 1: "802.11n (HT)", 2: "802.11ac (VHT)"}.get(r["sig_mode"], str(r["sig_mode"])),
                    "phy_beacon_rate": ESP_PHY_RATES.get(r["rate"], f"Code 0x{r['rate']:02X}"),
                    "phy_mcs": r["mcs"],
                    "phy_bandwidth": "40 MHz" if r["cwb"] == 1 else "20 MHz",
                    "beacon_interval_tu": r["beacon_int_tu"],
                    "beacon_interval_ms": round(r["beacon_int_tu"] * 1.024, 3),
                    "capability_hex": r["cap_info"],
                    "first_seq": r["first_seq"],
                    "last_seq": r["last_seq"],
                    "seq_span": seq_span,
                    "inferred_inter_beacon_tx_frames": non_beacon_frames_inferred,
                    "first_tsf_us": r["first_tsf"],
                    "last_tsf_us": r["last_tsf"],
                    "uptime_seconds": round(uptime_s, 2),
                    "uptime_human": str(timedelta(seconds=int(uptime_s))),
                    "inferred_boot_timestamp_local": boot_time_iso,
                    "crystal_clock_drift_ppm": clock_drift_ppm,
                    "beacon_dissection": beacon_dissected,
                    "proberesp_dissection": proberesp_dissected,
                }
                dissected_bss.setdefault(bssid, []).append(entry)

    # Dissect individual captured packets
    dissected_pkts = []
    for pass_name, recs in [("ch6_pass1", ch6_recs), ("ch6_pass2", ch6_pass2_recs), ("ch12_pass1", ch12_recs)]:
        for r in recs:
            if r.get("type") == "wifideep_pkt":
                d = dissect_80211_frame(r.get("hex", ""))
                d["pass"] = pass_name
                d["rx_us"] = r["rx_us"]
                d["rssi_dbm"] = r["rssi"]
                d["noise_dbm"] = r["noise"]
                d["phy_rate"] = ESP_PHY_RATES.get(r["rate"], f"0x{r['rate']:02X}")
                dissected_pkts.append(d)

    ble_devices = [r for r in ble_recs if r.get("type") == "ble_dev"]

    output = {
        "timestamp": now_local.isoformat(),
        "mode": "100% Passive 802.11 Promiscuous & Passive BLE Inspection (Zero TX)",
        "bss_profiles": dissected_bss,
        "captured_packets_count": len(dissected_pkts),
        "captured_packets": dissected_pkts,
        "ble_devices": ble_devices,
    }

    out_path = str(BASE_DIR / "iot_ap_deep_enumeration.json")
    with open(out_path, "w") as f:
        json.dump(output, f, indent=2)
    print(f"[+] Saved complete deep enumeration dataset to {out_path}")


if __name__ == "__main__":
    main()
