#!/usr/bin/env python3
"""
Comprehensive Multi-Resolution Full-Spectrum RF Survey (150-960 MHz + 2.4 GHz)
Executes 9 high-resolution sub-band sweeps, LoRa CAD scan, and multi-pass Wi-Fi survey.
Saves full dataset to full_rf_survey_data.json (next to this script, or $HELTEC_DATA_DIR).
"""

import json
import os
import select
import sys
import termios
import time
from pathlib import Path

from rf_safety import get_region_profile
from rf_scanner import (
    find_top_peaks,
    log_survey,
    now_iso,
    open_serial,
    render_ascii_spectrum,
    send_cmd_and_read_json,
    drain_serial,
)

OUT_FILE = Path(os.environ.get("HELTEC_DATA_DIR", Path(__file__).resolve().parent)) / "full_rf_survey_data.json"
_REG_PROF = get_region_profile()

SEGMENTS = [
    ("vhf_150_250", "VHF High Band (Marine, P25/PMR, DAB+ Digital Radio)", 150.0, 250.0, 250.0, 5, 25),
    ("uhf_250_430", "UHF Lower Band (Mil/Aero, TETRA/P25 Gov, Land Mobile)", 250.0, 430.0, 500.0, 4, 25),
    ("ism_433_435", "433 MHz LPD / ISM Band (Ultra-Fine 12.5 kHz)", 433.0, 435.0, 12.5, 8, 35),
    ("uhf_450_520", "UHF Commercial Land Mobile, Paging & Land Mobile (450-520 MHz)", 450.0, 520.0, 200.0, 5, 25),
    ("dvbt_520_694", "UHF Broadcast DVB-T Digital TV Band (520-694 MHz)", 520.0, 694.0, 500.0, 4, 25),
    ("cell_700_900", "700/850 MHz Cellular Downlink & 868 SRD Band", 700.0, 900.0, 500.0, 5, 25),
    ("ism_902_915", "902-915 MHz ISM / LoRa Band (Fine 25 kHz)", 902.0, 915.0, 25.0, 8, 35),
    ("ism_915_928", "915-928 MHz ISM / LoRa Band (Fine 25 kHz)", 915.0, 928.0, 25.0, 8, 35),
    ("cell_925_960", "900 MHz Cellular Downlink (925-960 MHz)", 925.0, 960.0, 100.0, 5, 25),
]


def sweep_segment(fd, key, title, f_start, f_stop, step_khz, passes, samples):
    sys.stdout.write(f"[*] Scanning {title}: {f_start:.3f}-{f_stop:.3f} MHz (step={step_khz} kHz, passes={passes})...\n")
    sys.stdout.flush()
    send_cmd_and_read_json(fd, "PAUSE", {"ack"}, timeout=2.0)
    drain_serial(fd)
    send_cmd_and_read_json(
        fd, f"RANGE {f_start:.3f} {f_stop:.3f} {step_khz:.1f} {samples}", {"ack"}, timeout=2.0
    )

    agg_avg = None
    agg_peak = None
    agg_min = None
    elapsed_total = 0

    for _ in range(passes):
        res = send_cmd_and_read_json(fd, "SINGLE", {"sweep"}, timeout=12.0, count=1)
        if not res:
            continue
        sw = res[0]
        elapsed_total += sw.get("ms", 0)
        av = sw.get("avg", [])
        pk = sw.get("peak", [])
        if agg_avg is None:
            agg_avg = list(av)
            agg_peak = list(pk)
            agg_min = list(av)
        else:
            for i in range(min(len(agg_avg), len(av))):
                agg_avg[i] = round((agg_avg[i] + av[i]) / 2.0, 2)
                agg_peak[i] = max(agg_peak[i], pk[i])
                agg_min[i] = min(agg_min[i], av[i])

    if not agg_peak:
        return None

    median_floor, top_peaks = find_top_peaks(f_start, step_khz, agg_avg, agg_peak, top_n=15)

    # Also find top continuous carriers (sorted by avg_dbm) and top bursty signals (sorted by peak - avg)
    step_mhz = step_khz / 1000.0
    all_bins = []
    for i, (av, pk) in enumerate(zip(agg_avg, agg_peak)):
        freq = round(f_start + i * step_mhz, 4)
        all_bins.append(
            {
                "freq_mhz": freq,
                "peak_dbm": pk,
                "avg_dbm": round(av, 1),
                "burst_delta_db": round(pk - av, 1),
                "snr_above_floor_db": round(pk - median_floor, 1),
            }
        )

    top_continuous = sorted(all_bins, key=lambda x: x["avg_dbm"], reverse=True)[:10]
    top_bursts = sorted(all_bins, key=lambda x: x["burst_delta_db"], reverse=True)[:10]

    seg_data = {
        "key": key,
        "title": title,
        "f_start_mhz": f_start,
        "f_stop_mhz": f_stop,
        "step_khz": step_khz,
        "bins_count": len(agg_peak),
        "passes": passes,
        "samples_per_bin": samples,
        "elapsed_ms": elapsed_total,
        "median_noise_floor_dbm": round(median_floor, 1),
        "top_peaks": top_peaks,
        "top_continuous": top_continuous,
        "top_bursts": top_bursts,
        "ascii_plot": render_ascii_spectrum(f_start, f_stop, step_khz, agg_avg, agg_peak),
        "avg_dbm": agg_avg,
        "peak_dbm": agg_peak,
    }
    log_survey(seg_data)
    return seg_data


def run_cad_survey(fd):
    c_start, c_stop, c_step = _REG_PROF["cad_range"]
    sys.stdout.write(
        f"[*] Running LoRa Channel Activity Detection (CAD) matrix across {c_start:.1f}-{c_stop:.1f} MHz (SF7-SF12)...\n"
    )
    sys.stdout.flush()
    send_cmd_and_read_json(fd, "PAUSE", {"ack"}, timeout=2.0)
    drain_serial(fd)
    os.write(fd, f"CAD {c_start:.1f} {c_stop:.1f} {c_step:.1f}\n".encode("utf-8"))
    hits = []
    buf = b""
    t0 = time.time()
    while time.time() - t0 < 20.0:
        r, _, _ = select.select([fd], [], [], 0.1)
        if not r:
            continue
        chunk = os.read(fd, 4096)
        if not chunk:
            continue
        buf += chunk
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            s = line.decode("utf-8", errors="replace").strip()
            if s.startswith("{") and s.endswith("}"):
                try:
                    obj = json.loads(s)
                    if obj.get("type") == "cad_hit":
                        hits.append(obj)
                    elif obj.get("type") == "cad_scan_done":
                        return hits
                except Exception:
                    pass
    return hits


def run_multi_wifi_survey(fd, passes=3):
    sys.stdout.write(f"[*] Running {passes}-pass 2.4 GHz Wi-Fi survey (Channels 1-14)...\n")
    sys.stdout.flush()
    send_cmd_and_read_json(fd, "PAUSE", {"ack"}, timeout=2.0)
    drain_serial(fd)
    by_bssid = {}
    for p in range(passes):
        res = send_cmd_and_read_json(fd, "WIFI", {"wifi_scan"}, timeout=15.0, count=1)
        if not res:
            continue
        for ap in res[0].get("networks", []):
            bssid = ap.get("bssid", "")
            if not bssid:
                continue
            if bssid not in by_bssid:
                by_bssid[bssid] = {
                    "bssid": bssid,
                    "ssid": ap.get("ssid", ""),
                    "ch": ap.get("ch", 0),
                    "enc": ap.get("enc", 0),
                    "max_rssi": ap.get("rssi", -100),
                    "min_rssi": ap.get("rssi", -100),
                    "seen_count": 1,
                }
            else:
                entry = by_bssid[bssid]
                entry["seen_count"] += 1
                entry["max_rssi"] = max(entry["max_rssi"], ap.get("rssi", -100))
                entry["min_rssi"] = min(entry["min_rssi"], ap.get("rssi", -100))
                if ap.get("ssid") and not entry["ssid"]:
                    entry["ssid"] = ap["ssid"]
    os.write(fd, b"MODE SWEEP\n")
    return sorted(by_bssid.values(), key=lambda x: x["max_rssi"], reverse=True)


def main():
    fd = open_serial()
    full_report = {
        "timestamp": now_iso(),
        "segments": {},
        "lora_cad_hits": [],
        "wifi_2_4ghz_aps": [],
    }
    try:
        for key, title, f1, f2, step, passes, samples in SEGMENTS:
            seg = sweep_segment(fd, key, title, f1, f2, step, passes, samples)
            if seg:
                full_report["segments"][key] = seg

        full_report["lora_cad_hits"] = run_cad_survey(fd)
        full_report["wifi_2_4ghz_aps"] = run_multi_wifi_survey(fd, passes=3)
    finally:
        os.close(fd)

    OUT_FILE.write_text(json.dumps(full_report, indent=2, ensure_ascii=False))
    print(f"\n[+] Full RF survey saved to {OUT_FILE}")


if __name__ == "__main__":
    main()
