#!/usr/bin/env python3
"""
Heltec V3 Raw Spectrum Scanner & Multi-Band RF Survey CLI / LLM Tool
Communicates with the custom Heltec-V3-SX1262-Scanner firmware over /dev/ttyUSB0.
"""

import argparse
import datetime
import json
import os
import select
import shutil
import struct
import sys
import termios
import time
from pathlib import Path
from rf_safety import get_region_profile

BASE_DIR = Path(os.environ.get("HELTEC_DATA_DIR", Path(__file__).resolve().parent))
SERIAL_PORT = "/dev/ttyUSB0"
SURVEY_LOG = BASE_DIR / "spectrum_surveys.jsonl"
_REG_PROF = get_region_profile()

BAND_PRESETS = {
    "ism": _REG_PROF["ism_sweep"],
    "ism-fine": _REG_PROF["ism_fine"],
    "anz": (915.0, 928.0, 100.0, "ANZ 915-928 MHz ISM Band"),
    "anz-fine": (918.0, 922.0, 25.0, "ANZ 918-922 MHz Sub-band (High-Res 25 kHz)"),
    "us915": (902.0, 928.0, 200.0, "US / ITU Region 2 902-928 MHz ISM Band"),
    "eu868": (863.0, 870.0, 50.0, "EU 863-870 MHz SRD / LoRa Band"),
    "ism433": (433.0, 435.0, 25.0, "433 MHz LPD / ISM Band"),
    "wide": (850.0, 930.0, 500.0, "Wideband 850-930 MHz Survey"),
}


def now_iso():
    return datetime.datetime.now(datetime.timezone.utc).astimezone().isoformat(timespec="seconds")


def open_serial(port=SERIAL_PORT):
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


def drain_serial(fd, timeout=0.15):
    t0 = time.time()
    while time.time() - t0 < timeout:
        r, _, _ = select.select([fd], [], [], 0.03)
        if r:
            os.read(fd, 8192)


def send_cmd_and_read_json(fd, cmd, expect_types, timeout=15.0, count=1, stop_types=None):
    if cmd:
        os.write(fd, (cmd.strip() + "\n").encode("utf-8"))
    results = []
    buf = b""
    t0 = time.time()
    done = False
    while time.time() - t0 < timeout and len(results) < count and not done:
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
                    t = obj.get("type")
                    if t in expect_types:
                        results.append(obj)
                        if len(results) >= count:
                            done = True
                            break
                    if stop_types and t in stop_types:
                        done = True
                        break
                except Exception:
                    pass
    return results


def log_survey(entry):
    entry["timestamp"] = now_iso()
    with open(SURVEY_LOG, "a", encoding="utf-8") as f:
        f.write(json.dumps(entry, ensure_ascii=False) + "\n")


def render_ascii_spectrum(f_start, f_stop, step_khz, avg_bins, peak_bins, width=72, height=14):
    if not peak_bins:
        return ""
    min_db = -128.0
    max_db = max(max(peak_bins) + 4.0, -75.0)
    span_db = max_db - min_db

    # Downsample or map into `width` columns
    n = len(peak_bins)
    cols = min(width, n)
    col_pk = []
    col_avg = []
    for c in range(cols):
        i0 = int(c * n / cols)
        i1 = max(i0 + 1, int((c + 1) * n / cols))
        col_pk.append(max(peak_bins[i0:i1]))
        col_avg.append(sum(avg_bins[i0:i1]) / (i1 - i0))

    lines = []
    for r in range(height - 1, -1, -1):
        thresh = min_db + (r / (height - 1)) * span_db
        row_chars = []
        for c in range(cols):
            if col_pk[c] >= thresh:
                if col_avg[c] >= thresh:
                    row_chars.append("█")
                else:
                    row_chars.append("▓")
            else:
                row_chars.append(" ")
        lines.append(f"{thresh:6.1f} dBm |{''.join(row_chars)}|")
    lines.append("           +" + "-" * cols + "+")
    axis = f"           {f_start:.2f} MHz" + " " * max(1, cols - 22) + f"{f_stop:.2f} MHz"
    lines.append(axis)
    return "\n".join(lines)


def find_top_peaks(f_start, step_khz, avg_bins, peak_bins, top_n=8):
    step_mhz = step_khz / 1000.0
    noise_floor = sorted(avg_bins)[len(avg_bins) // 2] if avg_bins else -120.0
    items = []
    for i, (av, pk) in enumerate(zip(avg_bins, peak_bins)):
        freq = round(f_start + i * step_mhz, 3)
        snr_above_floor = round(pk - noise_floor, 1)
        items.append(
            {
                "freq_mhz": freq,
                "peak_dbm": pk,
                "avg_dbm": av,
                "snr_above_floor_db": snr_above_floor,
            }
        )
    items.sort(key=lambda x: (x["peak_dbm"], x["avg_dbm"]), reverse=True)
    return noise_floor, items[:top_n]


def _resample_bins(vals, cols):
    n = len(vals)
    if n == 0 or cols <= 0:
        return []
    out = []
    for c in range(cols):
        i0 = int(c * n / cols)
        i1 = max(i0 + 1, int((c + 1) * n / cols))
        out.append(max(vals[i0:i1]))
    return out


def _waterfall_cell(snr_db, use_color=True):
    """Map dB above noise floor to an ANSI 256-color heatmap cell."""
    if snr_db < 2.0:
        return "\x1b[38;5;17m \x1b[0m" if use_color else " "
    if snr_db < 5.0:
        return "\x1b[38;5;20m░\x1b[0m" if use_color else "·"
    if snr_db < 9.0:
        return "\x1b[38;5;27m▒\x1b[0m" if use_color else "░"
    if snr_db < 14.0:
        return "\x1b[38;5;39m▓\x1b[0m" if use_color else "▒"
    if snr_db < 19.0:
        return "\x1b[38;5;46m█\x1b[0m" if use_color else "▓"
    if snr_db < 25.0:
        return "\x1b[38;5;226m█\x1b[0m" if use_color else "█"
    if snr_db < 31.0:
        return "\x1b[38;5;208m█\x1b[0m" if use_color else "█"
    return "\x1b[38;5;196m█\x1b[0m" if use_color else "█"


def run_live_waterfall(
    fd,
    f_start=None,
    f_stop=None,
    step_khz=None,
    samples=None,
    view="both",
    use_color=True,
    max_frames=0,
):
    """Stream live Sub-GHz sweeps from the Heltec V3 and render a live terminal waterfall + spectrum."""
    if f_start is not None and f_stop is not None:
        st = step_khz or 100.0
        smp = samples or 25
        send_cmd_and_read_json(fd, "PAUSE", {"ack"}, timeout=2.0)
        drain_serial(fd)
        send_cmd_and_read_json(
            fd, f"RANGE {f_start:.3f} {f_stop:.3f} {st:.1f} {smp}", {"ack"}, timeout=2.0
        )

    os.write(fd, b"WAKE\n")
    time.sleep(0.05)
    os.write(fd, b"MODE SWEEP\n")

    wf_history = []  # newest first: list of (max_floor, peak_list)
    hold_bins = None
    best_hold_freq = None
    best_hold_dbm = -999.0
    frames = 0
    buf = b""
    alt_screen = sys.stdout.isatty() and max_frames == 0

    if alt_screen:
        sys.stdout.write("\x1b[?1049h\x1b[?25l")
        sys.stdout.flush()

    try:
        while max_frames == 0 or frames < max_frames:
            r, _, _ = select.select([fd], [], [], 0.25)
            if not r:
                continue
            chunk = os.read(fd, 8192)
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                s = line.decode("utf-8", errors="replace").strip()
                if not (s.startswith("{") and s.endswith("}")):
                    continue
                try:
                    obj = json.loads(s)
                except Exception:
                    continue
                if obj.get("type") != "sweep":
                    continue

                pk = obj.get("peak", [])
                av = obj.get("avg", [])
                if not pk:
                    continue
                frames += 1

                fs = obj.get("f_start", 0.0)
                fe = obj.get("f_stop", 0.0)
                sk = obj.get("step_khz", 100.0)
                floor = obj.get("noise_floor", -110.0)
                max_f = obj.get("max_freq", fs)
                max_d = obj.get("max_dbm", -120.0)
                ms = obj.get("ms", 0)
                seq = obj.get("seq", frames)

                if hold_bins is None or len(hold_bins) != len(pk):
                    hold_bins = list(pk)
                    best_hold_freq = max_f
                    best_hold_dbm = max_d
                else:
                    for i, v in enumerate(pk):
                        if v > hold_bins[i]:
                            hold_bins[i] = v
                    if max_d > best_hold_dbm:
                        best_hold_dbm = max_d
                        best_hold_freq = max_f

                wf_history.insert(0, (floor, pk))

                term_cols, term_rows = shutil.get_terminal_size((100, 32))
                plot_cols = max(32, term_cols - 12)
                header_rows = 3
                footer_rows = 3
                avail_rows = max(8, term_rows - header_rows - footer_rows)

                if view == "both":
                    spec_rows = max(5, min(10, avail_rows // 3))
                    wf_rows = max(4, avail_rows - spec_rows - 1)
                elif view == "spectrum":
                    spec_rows = avail_rows
                    wf_rows = 0
                else:
                    spec_rows = 0
                    wf_rows = avail_rows

                if len(wf_history) > wf_rows and wf_rows > 0:
                    del wf_history[wf_rows:]

                out = []
                if alt_screen:
                    out.append("\x1b[H")

                snr = max_d - floor
                hdr1 = (
                    f" Heltec V3 Live RF | {fs:.3f}-{fe:.3f} MHz ({sk:.1f} kHz, {len(pk)} bins) | "
                    f"Sweep #{seq} ({ms} ms)"
                )
                hdr2 = (
                    f" Floor: {floor:.1f} dBm | Peak: {max_f:.3f} MHz @ {max_d:.1f} dBm ({snr:+.1f} dB) | "
                    f"Hold: {best_hold_freq:.3f} @ {best_hold_dbm:.1f} dBm"
                )
                if use_color:
                    out.append(f"\x1b[1;36m{hdr1[:term_cols]:<{term_cols}}\x1b[0m")
                    out.append(f"\x1b[1;33m{hdr2[:term_cols]:<{term_cols}}\x1b[0m")
                else:
                    out.append(hdr1[:term_cols])
                    out.append(hdr2[:term_cols])
                out.append("-" * min(term_cols, plot_cols + 11))

                if spec_rows > 0:
                    col_pk = _resample_bins(pk, plot_cols)
                    col_av = _resample_bins(av, plot_cols) if av else col_pk
                    col_hd = _resample_bins(hold_bins, plot_cols)
                    min_db = min(floor - 6.0, -120.0)
                    max_db = max(max(col_hd) + 3.0, floor + 25.0, -70.0)
                    span_db = max(15.0, max_db - min_db)
                    for row_i in range(spec_rows - 1, -1, -1):
                        thresh = min_db + (row_i / max(1, spec_rows - 1)) * span_db
                        chars = []
                        for c in range(plot_cols):
                            if col_pk[c] >= thresh:
                                if col_av[c] >= thresh:
                                    chars.append("\x1b[32m█\x1b[0m" if use_color else "█")
                                else:
                                    chars.append("\x1b[96m▓\x1b[0m" if use_color else "▓")
                            elif col_hd[c] >= thresh and (col_hd[c] - thresh) < (span_db / spec_rows):
                                chars.append("\x1b[35m·\x1b[0m" if use_color else "·")
                            else:
                                chars.append(" ")
                        out.append(f"{thresh:6.1f} dBm |{''.join(chars)}|")
                    if wf_rows > 0:
                        out.append(f"  Waterfall+{('-' * plot_cols)}+")

                if wf_rows > 0:
                    for row_i in range(wf_rows):
                        if row_i < len(wf_history):
                            r_floor, r_pk = wf_history[row_i]
                            r_cols = _resample_bins(r_pk, plot_cols)
                            cells = "".join(_waterfall_cell(v - r_floor, use_color) for v in r_cols)
                            age_tag = "  NOW    " if row_i == 0 else f" -{row_i:<2d} swp "
                            out.append(f"{age_tag}|{cells}|")
                        else:
                            out.append(f"         |{' ' * plot_cols}|")

                out.append("         +" + "-" * plot_cols + "+")
                mid_f = (fs + fe) / 2.0
                left_lbl = f"{fs:.2f} MHz"
                mid_lbl = f"{mid_f:.2f} MHz"
                right_lbl = f"{fe:.2f} MHz"
                gap1 = max(1, (plot_cols // 2) - len(left_lbl) - (len(mid_lbl) // 2))
                gap2 = max(1, plot_cols - len(left_lbl) - gap1 - len(mid_lbl) - len(right_lbl))
                out.append("          " + left_lbl + (" " * gap1) + mid_lbl + (" " * gap2) + right_lbl)

                _, top4 = find_top_peaks(fs, sk, av or pk, pk, top_n=4)
                top_str = " | ".join(
                    f"{t['freq_mhz']:.2f}M:{t['peak_dbm']:.0f}({t['snr_above_floor_db']:+.0f})"
                    for t in top4
                )
                out.append(f" Top4: {top_str}   [Ctrl+C exit]"[:term_cols])

                sys.stdout.write("\n".join(out) + "\n")
                sys.stdout.flush()
                if max_frames > 0 and frames >= max_frames:
                    break
    except KeyboardInterrupt:
        pass
    finally:
        if alt_screen:
            sys.stdout.write("\x1b[?25h\x1b[?1049l")
            sys.stdout.flush()


def _resolve_baseline_path(name_or_path: str) -> Path:
    if "/" in name_or_path or name_or_path.endswith(".json"):
        return Path(name_or_path)
    return BASE_DIR / "baselines" / f"{name_or_path}.json"


def compute_baseline_diff(summary: dict, baseline_path: Path, threshold_db: float = 4.0) -> dict:
    if not baseline_path.exists():
        raise FileNotFoundError(f"Baseline file not found: {baseline_path}")
    base = json.loads(baseline_path.read_text(encoding="utf-8"))
    b_pk = base.get("peak_dbm", [])
    b_av = base.get("avg_dbm", [])
    c_pk = summary.get("peak_dbm", [])
    c_av = summary.get("avg_dbm", [])
    if (
        abs(base.get("f_start_mhz", -1) - summary["f_start_mhz"]) > 0.01
        or abs(base.get("f_stop_mhz", -1) - summary["f_stop_mhz"]) > 0.01
        or abs(base.get("step_khz", -1) - summary["step_khz"]) > 0.05
        or len(b_pk) != len(c_pk)
    ):
        raise ValueError(
            f"Baseline span/step mismatch: baseline={base.get('f_start_mhz')}-{base.get('f_stop_mhz')} MHz "
            f"@ {base.get('step_khz')} kHz ({len(b_pk)} bins) vs current={summary['f_start_mhz']}-"
            f"{summary['f_stop_mhz']} MHz @ {summary['step_khz']} kHz ({len(c_pk)} bins)."
        )

    step_mhz = summary["step_khz"] / 1000.0
    delta_peak = [round(c_pk[i] - b_pk[i], 1) for i in range(len(c_pk))]
    delta_avg = [
        round(c_av[i] - b_av[i], 1) if i < len(b_av) and i < len(c_av) else 0.0
        for i in range(len(c_pk))
    ]

    anomalies = []
    for i in range(len(c_pk)):
        dp = delta_peak[i]
        da = delta_avg[i]
        if dp >= threshold_db or da >= threshold_db:
            anomalies.append(
                {
                    "freq_mhz": round(summary["f_start_mhz"] + i * step_mhz, 3),
                    "current_peak_dbm": c_pk[i],
                    "baseline_peak_dbm": b_pk[i],
                    "delta_peak_db": dp,
                    "current_avg_dbm": c_av[i] if i < len(c_av) else None,
                    "baseline_avg_dbm": b_av[i] if i < len(b_av) else None,
                    "delta_avg_db": da,
                }
            )
    anomalies.sort(key=lambda x: max(x["delta_peak_db"], x["delta_avg_db"]), reverse=True)
    return {
        "baseline_file": str(baseline_path),
        "baseline_timestamp": base.get("timestamp"),
        "threshold_db": threshold_db,
        "anomalies_count": len(anomalies),
        "anomalies": anomalies,
        "delta_peak_db": delta_peak,
        "delta_avg_db": delta_avg,
    }


def render_delta_ascii(f_start, f_stop, delta_peak, cols=72, height=8):
    n = len(delta_peak)
    if n == 0:
        return ""
    col_dp = _resample_bins(delta_peak, cols)
    max_d = max(12.0, max(col_dp))
    lines = []
    for r in range(height - 1, -1, -1):
        thresh = (r / (height - 1)) * max_d if r > 0 else 0.5
        row_chars = ["▲" if v >= thresh else " " for v in col_dp]
        lines.append(f"+{thresh:5.1f} dB |{''.join(row_chars)}|")
    lines.append("          +" + "-" * cols + "+")
    lines.append(f"          {f_start:.2f} MHz" + " " * max(1, cols - 22) + f"{f_stop:.2f} MHz")
    return "\n".join(lines)


def run_sweep(
    fd,
    f_start,
    f_stop,
    step_khz,
    passes=5,
    samples=30,
    as_json=False,
    save_baseline=None,
    diff_baseline=None,
    diff_threshold=4.0,
):
    send_cmd_and_read_json(fd, "PAUSE", {"ack"}, timeout=2.0)
    drain_serial(fd)
    send_cmd_and_read_json(
        fd, f"RANGE {f_start:.3f} {f_stop:.3f} {step_khz:.1f} {samples}", {"ack"}, timeout=2.0
    )

    agg_avg = None
    agg_peak = None
    elapsed_total = 0

    for _ in range(passes):
        res = send_cmd_and_read_json(fd, "SINGLE", {"sweep"}, timeout=10.0, count=1)
        if not res:
            continue
        sw = res[0]
        elapsed_total += sw.get("ms", 0)
        av = sw.get("avg", [])
        pk = sw.get("peak", [])
        if agg_avg is None:
            agg_avg = list(av)
            agg_peak = list(pk)
        else:
            for i in range(min(len(agg_avg), len(av))):
                agg_avg[i] = round((agg_avg[i] + av[i]) / 2.0, 1)
                agg_peak[i] = max(agg_peak[i], pk[i])

    # Resume live OLED spectrum display after query
    os.write(fd, b"MODE SWEEP\n")

    if not agg_peak:
        print("Error: No sweep data returned from scanner.", file=sys.stderr)
        return None

    median_floor, top_peaks = find_top_peaks(f_start, step_khz, agg_avg, agg_peak, top_n=10)
    summary = {
        "survey_type": "subghz_spectrum_sweep",
        "f_start_mhz": f_start,
        "f_stop_mhz": f_stop,
        "step_khz": step_khz,
        "bins": len(agg_peak),
        "passes": passes,
        "samples_per_bin": samples,
        "total_sweep_ms": elapsed_total,
        "median_noise_floor_dbm": round(median_floor, 1),
        "max_peak_freq_mhz": top_peaks[0]["freq_mhz"] if top_peaks else None,
        "max_peak_dbm": top_peaks[0]["peak_dbm"] if top_peaks else None,
        "top_peaks": top_peaks,
        "avg_dbm": agg_avg,
        "peak_dbm": agg_peak,
    }

    if diff_baseline:
        b_path = _resolve_baseline_path(diff_baseline)
        summary["baseline_diff"] = compute_baseline_diff(summary, b_path, threshold_db=diff_threshold)

    if save_baseline:
        b_path = _resolve_baseline_path(save_baseline)
        b_path.parent.mkdir(parents=True, exist_ok=True)
        b_record = {**summary, "timestamp": now_iso()}
        b_path.write_text(json.dumps(b_record, indent=2), encoding="utf-8")
        summary["saved_baseline"] = str(b_path)

    log_survey(summary)

    if as_json:
        print(json.dumps(summary, indent=2))
    else:
        print(
            f"=== Sub-GHz Spectrum Survey: {f_start:.3f} - {f_stop:.3f} MHz "
            f"(step={step_khz:.0f} kHz, {len(agg_peak)} bins, {passes} passes, {elapsed_total} ms) ==="
        )
        print(
            f"Median Noise Floor: {median_floor:.1f} dBm | "
            f"Strongest Peak: {summary['max_peak_freq_mhz']:.3f} MHz @ {summary['max_peak_dbm']:.1f} dBm "
            f"(+{top_peaks[0]['snr_above_floor_db']:.1f} dB above floor)\n"
        )
        print(render_ascii_spectrum(f_start, f_stop, step_khz, agg_avg, agg_peak))
        print("\nTop Active Frequencies:")
        print(f"  {'Frequency (MHz)':<16} {'Peak (dBm)':<12} {'Avg (dBm)':<12} {'Above Floor (dB)'}")
        print("  " + "-" * 58)
        for p in top_peaks[:8]:
            print(
                f"  {p['freq_mhz']:<16.3f} {p['peak_dbm']:<12.1f} {p['avg_dbm']:<12.1f} +{p['snr_above_floor_db']:.1f} dB"
            )
        if save_baseline:
            print(f"\n[+] Saved baseline spectrum to: {summary['saved_baseline']}")
        if "baseline_diff" in summary:
            bd = summary["baseline_diff"]
            print(
                f"\n=== Baseline Diff vs {bd['baseline_file']} "
                f"(threshold >= +{bd['threshold_db']:.1f} dB) | Anomalies: {bd['anomalies_count']} ==="
            )
            print(render_delta_ascii(f_start, f_stop, bd["delta_peak_db"]))
            if bd["anomalies"]:
                print(
                    f"\n  {'Frequency (MHz)':<16} {'Cur Pk':<9} {'Base Pk':<9} {'Δ Peak':<9} "
                    f"{'Cur Avg':<9} {'Base Avg':<9} {'Δ Avg'}"
                )
                print("  " + "-" * 72)
                for a in bd["anomalies"][:15]:
                    print(
                        f"  {a['freq_mhz']:<16.3f} {a['current_peak_dbm']:<9.1f} {a['baseline_peak_dbm']:<9.1f} "
                        f"{a['delta_peak_db']:<+9.1f} {a['current_avg_dbm']:<9.1f} "
                        f"{a['baseline_avg_dbm']:<9.1f} {a['delta_avg_db']:+.1f} dB"
                    )
            else:
                print("  (No bins exceeded the baseline delta threshold.)")
    return summary


def run_wifi_survey(fd, as_json=False):
    send_cmd_and_read_json(fd, "PAUSE", {"ack"}, timeout=2.0)
    drain_serial(fd)
    res = send_cmd_and_read_json(fd, "WIFI", {"wifi_scan"}, timeout=15.0, count=1)
    os.write(fd, b"MODE SWEEP\n")

    if not res:
        print("Error: No Wi-Fi scan response.", file=sys.stderr)
        return None
    w = res[0]
    nets = w.get("networks", [])
    summary = {
        "survey_type": "wifi_2_4ghz_scan",
        "ap_count": len(nets),
        "networks": nets,
    }
    log_survey(summary)

    if as_json:
        print(json.dumps(summary, indent=2))
    else:
        print(f"=== 2.4 GHz Wi-Fi RF Survey ({len(nets)} Access Points Detected) ===")
        print(f"  {'Ch':<4} {'RSSI':<9} {'BSSID':<19} {'SSID'}")
        print("  " + "-" * 64)
        for ap in sorted(nets, key=lambda x: x.get("rssi", -100), reverse=True):
            ssid = ap.get("ssid") or "<Hidden SSID>"
            print(f"  {ap.get('ch',0):<4} {ap.get('rssi',0):>4} dBm  {ap.get('bssid',''):<19} {ssid}")
    return summary


_WIFI_VENDOR_OUIS = {
    "00:50:F2": "Microsoft Corp. (WMM/WPS/WPA1)",
    "50:6F:9A": "Wi-Fi Alliance (P2P/MBO/OCE)",
    "00:10:18": "Broadcom",
    "00:90:4C": "Epigram (Broadcom)",
    "00:03:7F": "Atheros / Qualcomm",
    "8C:FD:F0": "Qualcomm",
    "00:0C:43": "Ralink / MediaTek",
    "00:E0:4C": "Realtek Semiconductor",
    "18:FE:34": "Espressif Systems",
    "00:17:F2": "Apple",
    "00:E0:FC": "Huawei Technologies",
    "00:19:C6": "ZTE Corporation",
    "00:0F:E2": "H3C / Hangzhou H3C",
    "00:1A:11": "Google",
    "00:0E:8E": "SparkLAN",
    "00:24:6C": "Aruba / HPE",
    "00:13:92": "Ruckus Wireless",
    "00:0B:86": "Aruba Networks",
}


def _decode_wps_tlvs(data: bytes) -> dict:
    """Decode Wi-Fi Protected Setup (WPS) TLV attributes."""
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
        attr_type, attr_len = struct.unpack(">HH", data[idx:idx + 4])
        idx += 4
        if idx + attr_len > len(data):
            break
        val = data[idx:idx + attr_len]
        idx += attr_len
        name = attr_names.get(attr_type, f"attr_0x{attr_type:04X}")
        if attr_type in (0x1021, 0x1023, 0x1024, 0x1042, 0x1011):
            wps[name] = val.decode("utf-8", errors="replace")
        elif attr_type == 0x1044 and len(val) == 1:
            wps[name] = {1: "unconfigured", 2: "configured"}.get(val[0], f"0x{val[0]:02x}")
        elif attr_type == 0x1057 and len(val) == 1:
            wps[name] = bool(val[0])
        else:
            wps[name] = val.hex()
    return wps


def _decode_rsn_ie(val: bytes) -> dict:
    """Decode IEEE 802.11 RSN (Tag 48) Information Element."""
    cipher_map = {1: "WEP-40", 2: "TKIP", 4: "CCMP-128", 5: "WEP-104", 6: "BIP-CMAC-128", 8: "GCMP-128", 9: "GCMP-256", 10: "CCMP-256"}
    akm_map = {1: "802.1X", 2: "PSK", 3: "FT-802.1X", 4: "FT-PSK", 5: "802.1X-SHA256", 6: "PSK-SHA256", 8: "SAE (WPA3)", 9: "FT-SAE", 18: "OWE"}

    def _fmt_suite(s: bytes, table: dict) -> str:
        oui = ":".join(f"{b:02X}" for b in s[0:3])
        stype = s[3]
        if oui == "00:0F:AC":
            return table.get(stype, f"00:0F:AC:{stype}")
        return f"{oui}:{stype}"

    if len(val) < 2:
        return {"raw_hex": val.hex()}
    ver = struct.unpack("<H", val[0:2])[0]
    res = {"version": ver}
    pos = 2
    if pos + 4 <= len(val):
        res["group_cipher"] = _fmt_suite(val[pos:pos + 4], cipher_map)
        pos += 4
    if pos + 2 <= len(val):
        pw_cnt = struct.unpack("<H", val[pos:pos + 2])[0]
        pos += 2
        pw = []
        for _ in range(pw_cnt):
            if pos + 4 <= len(val):
                pw.append(_fmt_suite(val[pos:pos + 4], cipher_map))
                pos += 4
        res["pairwise_ciphers"] = pw
    if pos + 2 <= len(val):
        akm_cnt = struct.unpack("<H", val[pos:pos + 2])[0]
        pos += 2
        akms = []
        for _ in range(akm_cnt):
            if pos + 4 <= len(val):
                akms.append(_fmt_suite(val[pos:pos + 4], akm_map))
                pos += 4
        res["akm_suites"] = akms
    if pos + 2 <= len(val):
        caps = struct.unpack("<H", val[pos:pos + 2])[0]
        res["rsn_caps_hex"] = f"0x{caps:04X}"
        res["pmf_capable"] = bool(caps & (1 << 7))
        res["pmf_required"] = bool(caps & (1 << 6))
    return res


def _dissect_80211_mgmt_ies(raw_hex: str) -> dict:
    """Dissect 802.11 Beacon or Probe Response frame hex into structured IEs."""
    if not raw_hex:
        return {}
    raw = bytes.fromhex(raw_hex)
    if len(raw) < 36:
        return {"raw_len": len(raw)}
    fc0, fc1, _ = struct.unpack("<BBH", raw[0:4])
    tsf, beacon_int, cap_info = struct.unpack("<QHH", raw[24:36])
    cap_bits = [
        (0, "ESS"), (1, "IBSS"), (4, "Privacy"), (5, "ShortPreamble"),
        (8, "SpectrumMgmt"), (9, "QoS"), (10, "ShortSlotTime"), (11, "APSD"),
        (12, "RadioMeas"), (14, "DelayedBA"), (15, "ImmediateBA"),
    ]
    caps = [lbl for bit, lbl in cap_bits if cap_info & (1 << bit)]

    out = {
        "frame_len": len(raw),
        "tsf_us": tsf,
        "uptime_human": str(datetime.timedelta(seconds=int(tsf / 1_000_000))),
        "beacon_interval_tu": beacon_int,
        "capability_hex": f"0x{cap_info:04X}",
        "capabilities": caps,
        "vendor_specific_ies": [],
        "ie_tags": [],
    }

    idx = 36
    while idx + 2 <= len(raw):
        tid, tlen = raw[idx], raw[idx + 1]
        idx += 2
        val = raw[idx:min(idx + tlen, len(raw))]
        idx += tlen
        out["ie_tags"].append(tid)

        if tid == 0:
            out["ssid"] = val.decode("utf-8", errors="replace")
        elif tid == 1:
            out["supported_rates_mbps"] = [f"{(b & 0x7F) * 0.5:g}{'(B)' if b & 0x80 else ''}" for b in val]
        elif tid == 50:
            out["extended_rates_mbps"] = [f"{(b & 0x7F) * 0.5:g}{'(B)' if b & 0x80 else ''}" for b in val]
        elif tid == 3 and len(val) >= 1:
            out["ds_channel"] = val[0]
        elif tid == 5 and len(val) >= 3:
            out["tim"] = {"dtim_count": val[0], "dtim_period": val[1], "multicast_buffered": bool(val[2] & 0x01)}
        elif tid == 7 and len(val) >= 3:
            cc = val[0:2].decode("ascii", errors="replace")
            env = chr(val[2]) if 32 <= val[2] <= 126 else f"0x{val[2]:02X}"
            out["country"] = {"code": cc, "env": env}
        elif tid == 11 and len(val) >= 5:
            sta_cnt, ch_util, adm_cap = struct.unpack("<HBH", val[0:5])
            out["qbss_load"] = {
                "station_count": sta_cnt,
                "channel_utilization_pct": round(ch_util * 100.0 / 255.0, 1),
                "available_admission_cap": adm_cap,
            }
        elif tid in (42, 47) and len(val) >= 1:
            out["erp"] = {
                "non_erp_present": bool(val[0] & 0x01),
                "use_protection": bool(val[0] & 0x02),
                "barker_preamble": bool(val[0] & 0x04),
            }
        elif tid == 45 and len(val) >= 26:
            ht_cap = struct.unpack("<H", val[0:2])[0]
            rx_mcs = val[3:13]
            streams = sum(1 for s in range(4) if rx_mcs[s] != 0)
            out["ht_capabilities"] = {
                "ht_cap_hex": f"0x{ht_cap:04X}",
                "forty_mhz": bool(ht_cap & (1 << 1)),
                "sgi_20mhz": bool(ht_cap & (1 << 5)),
                "sgi_40mhz": bool(ht_cap & (1 << 6)),
                "ldpc": bool(ht_cap & (1 << 0)),
                "tx_stbc": bool(ht_cap & (1 << 7)),
                "rx_stbc_streams": (ht_cap >> 8) & 0x03,
                "spatial_streams": streams,
                "max_ampdu_bytes": (1 << (13 + (val[2] & 0x03))) - 1,
            }
        elif tid == 48:
            out["rsn"] = _decode_rsn_ie(val)
        elif tid == 61 and len(val) >= 6:
            sec_off = {0: "None (20 MHz)", 1: "Above (+1)", 3: "Below (-1)"}
            out["ht_operation"] = {
                "primary_ch": val[0],
                "secondary_ch_offset": sec_off.get(val[1] & 0x03, str(val[1] & 0x03)),
                "sta_width": "20/40 MHz" if (val[1] & 0x04) else "20 MHz Only",
            }
        elif tid == 127:
            out["extended_capabilities_hex"] = val.hex()
        elif tid == 191:
            out["vht_capabilities_hex"] = val.hex()
        elif tid == 221 and len(val) >= 3:
            oui = ":".join(f"{b:02X}" for b in val[0:3])
            vtype = val[3] if len(val) >= 4 else None
            vbody = val[4:] if len(val) >= 4 else b""
            ventry = {
                "oui": oui,
                "vendor": _WIFI_VENDOR_OUIS.get(oui, "Unknown OUI"),
                "type": vtype,
                "body_hex": vbody.hex(),
            }
            if oui == "00:50:F2" and vtype == 2:
                ventry["protocol"] = "WMM/WME (QoS)"
            elif oui == "00:50:F2" and vtype == 4:
                ventry["protocol"] = "WPS"
                ventry["wps"] = _decode_wps_tlvs(vbody)
            elif oui == "00:50:F2" and vtype == 1:
                ventry["protocol"] = "WPA1"
            out["vendor_specific_ies"].append(ventry)
    return out


def _decode_80211_frame_meta(raw_hex: str) -> dict:
    """Extract frame type/subtype and MAC addresses from a captured 802.11 frame."""
    if not raw_hex:
        return {}
    raw = bytes.fromhex(raw_hex)
    if len(raw) < 16:
        return {}
    fc0, fc1 = raw[0], raw[1]
    ftype = (fc0 >> 2) & 0x03
    fsub = (fc0 >> 4) & 0x0F
    to_ds = bool(fc1 & 0x01)
    from_ds = bool(fc1 & 0x02)
    addr1 = ":".join(f"{b:02X}" for b in raw[4:10])
    addr2 = ":".join(f"{b:02X}" for b in raw[10:16])
    addr3 = ":".join(f"{b:02X}" for b in raw[16:22]) if len(raw) >= 22 else None
    return {
        "ftype": ftype,
        "fsub": fsub,
        "to_ds": to_ds,
        "from_ds": from_ds,
        "addr1": addr1,
        "addr2": addr2,
        "addr3": addr3,
    }


def _is_unicast_mac(mac: str) -> bool:
    if not mac or mac == "FF:FF:FF:FF:FF:FF":
        return False
    first_byte = int(mac.split(":")[0], 16)
    return (first_byte & 0x01) == 0


def run_wifi_sniff(fd, ch=1, duration_s=8.0, bssid_filter=None, as_json=False):
    """Run 100% passive 802.11 promiscuous capture (WIFIDEEP) and dissect IEs + client MACs."""
    ch = max(1, min(14, int(ch)))
    dur_ms = max(500, min(30000, int(duration_s * 1000)))
    norm_bssid = bssid_filter.strip().upper() if bssid_filter else None

    send_cmd_and_read_json(fd, "PAUSE", {"ack"}, timeout=2.0)
    drain_serial(fd)
    recs = send_cmd_and_read_json(
        fd,
        f"WIFIDEEP {ch} {dur_ms}",
        {"wifideep_bss", "wifideep_pkt", "wifideep_done"},
        timeout=(dur_ms / 1000.0) + 8.0,
        count=512,
        stop_types={"wifideep_done"},
    )
    # Note: send_cmd_and_read_json stops on count or timeout; break early if wifideep_done seen
    os.write(fd, b"MODE SWEEP\n")

    bss_raw = [r for r in recs if r.get("type") == "wifideep_bss"]
    pkt_raw = [r for r in recs if r.get("type") == "wifideep_pkt"]
    done_rec = next((r for r in recs if r.get("type") == "wifideep_done"), {})

    if norm_bssid:
        bss_raw = [b for b in bss_raw if b.get("bssid", "").upper() == norm_bssid]

    # Pre-decode captured non-beacon frames to correlate client MACs per BSSID
    decoded_pkts = []
    for p in pkt_raw:
        meta = _decode_80211_frame_meta(p.get("hex", ""))
        if not meta:
            continue
        meta["rssi"] = p.get("rssi")
        meta["seq"] = p.get("seq")
        meta["frame_len"] = p.get("frame_len")
        decoded_pkts.append(meta)

    dissected_bss = []
    for b in bss_raw:
        bssid = b.get("bssid", "").upper()
        beacon_ies = _dissect_80211_mgmt_ies(b.get("beacon_hex", ""))
        proberesp_ies = _dissect_80211_mgmt_ies(b.get("proberesp_hex", ""))

        dt_rx = b.get("last_rx_us", 0) - b.get("first_rx_us", 0)
        dt_tsf = b.get("last_tsf", 0) - b.get("first_tsf", 0)
        drift_ppm = round(((dt_tsf - dt_rx) / dt_rx) * 1e6, 2) if dt_rx > 0 else None

        clients = {}
        for m in decoded_pkts:
            addrs = {m.get("addr1"), m.get("addr2"), m.get("addr3")}
            if bssid not in addrs:
                continue
            for cand in (m.get("addr1"), m.get("addr2"), m.get("addr3")):
                if cand and cand != bssid and _is_unicast_mac(cand):
                    c = clients.setdefault(cand, {"mac": cand, "frames": 0, "data_frames": 0, "mgmt_frames": 0, "rssi_samples": []})
                    c["frames"] += 1
                    if m["ftype"] == 2:
                        c["data_frames"] += 1
                    elif m["ftype"] == 0:
                        c["mgmt_frames"] += 1
                    if m.get("rssi") is not None:
                        c["rssi_samples"].append(m["rssi"])

        client_list = []
        for c in clients.values():
            rs = c.pop("rssi_samples")
            c["rssi_avg"] = round(sum(rs) / len(rs), 1) if rs else None
            client_list.append(c)

        dissected_bss.append({
            "bssid": bssid,
            "ch": b.get("ch"),
            "sec_ch": b.get("sec_ch"),
            "beacons": b.get("beacons"),
            "probe_resps": b.get("probe_resps"),
            "data_pkts": b.get("data_pkts"),
            "other_mgmt": b.get("other_mgmt"),
            "rssi_min": b.get("rssi_min"),
            "rssi_max": b.get("rssi_max"),
            "rssi_avg": b.get("rssi_avg"),
            "noise_floor": b.get("noise_floor"),
            "clock_drift_ppm": drift_ppm,
            "beacon_ies": beacon_ies,
            "proberesp_ies": proberesp_ies if proberesp_ies else None,
            "observed_clients": sorted(client_list, key=lambda x: x["frames"], reverse=True),
        })

    summary = {
        "survey_type": "wifi_promiscuous_sniff",
        "ch": ch,
        "duration_ms": dur_ms,
        "bssid_filter": norm_bssid,
        "total_promisc_pkts": done_rec.get("total_promisc_pkts", 0),
        "captured_pkts": done_rec.get("captured_pkts", len(pkt_raw)),
        "bss_count": len(dissected_bss),
        "bss": dissected_bss,
    }
    log_survey(summary)

    if as_json:
        print(json.dumps(summary, indent=2))
    else:
        print(f"=== Passive 802.11 Promiscuous Sniff (Ch {ch}, {dur_ms} ms, {summary['total_promisc_pkts']} total pkts) ===")
        if not dissected_bss:
            print("  No matching BSS beacons/probe-responses captured.")
        for entry in dissected_bss:
            ies = entry["beacon_ies"] or entry["proberesp_ies"] or {}
            ssid = ies.get("ssid", "<Hidden/No Beacon>")
            print(f"\n  BSS: {entry['bssid']} | SSID: {ssid} | Ch: {entry['ch']}")
            print(f"    RSSI: {entry['rssi_min']}..{entry['rssi_max']} dBm (avg {entry['rssi_avg']} dBm, noise {entry['noise_floor']} dBm)")
            print(f"    Frames: beacons={entry['beacons']}, probe_resp={entry['probe_resps']}, data={entry['data_pkts']}, other_mgmt={entry['other_mgmt']}")
            if ies.get("uptime_human"):
                print(f"    TSF Uptime: {ies['uptime_human']} | Beacon Int: {ies.get('beacon_interval_tu')} TU | Clock Drift: {entry['clock_drift_ppm']} ppm")
            if ies.get("capabilities"):
                print(f"    Capabilities ({ies.get('capability_hex')}): {', '.join(ies['capabilities'])}")
            if ies.get("rsn"):
                r = ies["rsn"]
                print(f"    RSN (WPA2/3): Group={r.get('group_cipher')} Pairwise={r.get('pairwise_ciphers')} AKM={r.get('akm_suites')} PMF_cap={r.get('pmf_capable')} PMF_req={r.get('pmf_required')}")
            if ies.get("ht_capabilities"):
                h = ies["ht_capabilities"]
                print(f"    802.11n HT: {h.get('spatial_streams')}x{h.get('spatial_streams')} MIMO, 40MHz={h.get('forty_mhz')}, SGI20={h.get('sgi_20mhz')}, LDPC={h.get('ldpc')}, MaxAMPDU={h.get('max_ampdu_bytes')}B")
            if ies.get("country"):
                print(f"    Country IE: {ies['country']}")
            if ies.get("qbss_load"):
                print(f"    QBSS Load: {ies['qbss_load']}")
            if ies.get("vendor_specific_ies"):
                print("    Vendor IEs:")
                for v in ies["vendor_specific_ies"]:
                    proto = f" [{v['protocol']}]" if v.get("protocol") else ""
                    print(f"      - {v['oui']} ({v['vendor']}){proto} type={v['type']} body={v['body_hex']}")
                    if v.get("wps"):
                        print(f"        WPS: {v['wps']}")
            if entry["observed_clients"]:
                print("    Observed Client/Peer MACs:")
                for c in entry["observed_clients"]:
                    print(f"      - {c['mac']} (frames={c['frames']}, data={c['data_frames']}, mgmt={c['mgmt_frames']}, avg_rssi={c['rssi_avg']} dBm)")
    return summary


def run_sniff(fd, freq, bw, sf, sync_hex, duration, as_json=False):
    send_cmd_and_read_json(fd, "PAUSE", {"ack"}, timeout=2.0)
    drain_serial(fd)
    ack = send_cmd_and_read_json(
        fd, f"SNIFF {freq:.3f} {bw:.1f} {sf} {sync_hex}", {"ack"}, timeout=3.0
    )
    if not as_json:
        print(
            f"=== Raw LoRa Sniffer: {freq:.3f} MHz | BW={bw:.1f} kHz | SF={sf} | Sync=0x{sync_hex} | Duration={duration}s ==="
        )
    pkts = send_cmd_and_read_json(fd, None, {"lora_pkt"}, timeout=duration, count=999)
    os.write(fd, b"MODE SWEEP\n")

    summary = {
        "survey_type": "raw_lora_sniff",
        "freq_mhz": freq,
        "bw_khz": bw,
        "sf": sf,
        "sync_word": f"0x{sync_hex}",
        "duration_s": duration,
        "packets_captured": len(pkts),
        "packets": pkts,
    }
    log_survey(summary)
    if as_json:
        print(json.dumps(summary, indent=2))
    else:
        print(f"Captured {len(pkts)} raw LoRa packet(s):")
        for idx, p in enumerate(pkts, 1):
            print(
                f"  [{idx}] len={p.get('len')}B | RSSI={p.get('rssi')} dBm | SNR={p.get('snr')} dB | "
                f"FreqErr={p.get('ferr_hz')} Hz | state={p.get('state')} | hex={p.get('hex')}"
            )
    return summary


# ---------------------------------------------------------------------------
# BLE Advertisement (AD) & GATT Protocol Dissection Tables
# ---------------------------------------------------------------------------
BLE_AD_TYPES = {
    0x01: "Flags",
    0x02: "Incomplete List of 16-bit Service UUIDs",
    0x03: "Complete List of 16-bit Service UUIDs",
    0x04: "Incomplete List of 32-bit Service UUIDs",
    0x05: "Complete List of 32-bit Service UUIDs",
    0x06: "Incomplete List of 128-bit Service UUIDs",
    0x07: "Complete List of 128-bit Service UUIDs",
    0x08: "Shortened Local Name",
    0x09: "Complete Local Name",
    0x0A: "Tx Power Level",
    0x12: "Slave Connection Interval Range",
    0x14: "List of 16-bit Service Solicitation UUIDs",
    0x16: "Service Data - 16-bit UUID",
    0x19: "Appearance",
    0x20: "Service Data - 32-bit UUID",
    0x21: "Service Data - 128-bit UUID",
    0x24: "URI",
    0xFF: "Manufacturer Specific Data",
}

BLE_COMPANY_IDS = {
    0x0002: "Intel Corp.",
    0x0006: "Microsoft",
    0x000D: "Texas Instruments",
    0x001D: "Qualcomm",
    0x004C: "Apple, Inc.",
    0x0059: "Nordic Semiconductor ASA",
    0x0075: "Samsung Electronics Co. Ltd.",
    0x0087: "Garmin International",
    0x00E0: "Google",
    0x0131: "Cypress Semiconductor",
    0x0157: "Anhui Huami (Amazfit/Zepp)",
    0x0171: "Amazon.com Services",
    0x02E5: "Espressif Incorporated",
    0x0310: "Sensi / Emerson",
    0x038F: "Xiaomi Inc.",
    0x0499: "Ruuvi Innovations",
    0x05A7: "Sonos, Inc.",
    0x07D0: "Hangzhou Tuya Information Technology Co., Ltd.",
    0x0822: "Shenzhen Goodix Technology",
    0x09A3: "Govee / Shenzhen Qianyan",
    0x0B48: "SwitchBot / Wonderlabs",
}

APPLE_CONTINUITY_TYPES = {
    0x01: "AirPrint",
    0x02: "iBeacon",
    0x03: "AirPrint",
    0x05: "AirDrop",
    0x06: "HomeKit",
    0x07: "Proximity Pairing (AirPods/Beats)",
    0x08: "Hey Siri",
    0x09: "AirPlay Target",
    0x0A: "AirPlay Source",
    0x0B: "Magic Switch (Apple Watch)",
    0x0C: "Handoff",
    0x0D: "Tethering Target",
    0x0E: "Tethering Source",
    0x0F: "Nearby Action",
    0x10: "Nearby Info",
    0x12: "FindMy / AirTag",
}

BLE_UUID16_NAMES = {
    # Standard GATT Services
    0x1800: "Generic Access (GAP)",
    0x1801: "Generic Attribute (GATT)",
    0x1802: "Immediate Alert",
    0x1803: "Link Loss",
    0x1804: "Tx Power",
    0x1805: "Current Time Service",
    0x180A: "Device Information",
    0x180D: "Heart Rate",
    0x180F: "Battery Service",
    0x1812: "Human Interface Device (HID)",
    0x181A: "Environmental Sensing",
    0x181C: "User Data",
    0xFE07: "Sonos, Inc.",
    0xFE2C: "Google Fast Pair",
    0xFE95: "Xiaomi Inc. MiBeacon",
    0xFE9F: "Google",
    0xFEAA: "Google Eddystone",
    0xFD50: "Hangzhou Tuya Technology (SmartLife Provisioning/Control)",
    0xFD6F: "Exposure Notification",
    0xFCD2: "BTHome v2 Sensor",
    0xFFF0: "Vendor Specific Service (0xFFF0)",
    0xFFE0: "Vendor Specific Serial/Pass-Through (0xFFE0)",
    # Standard GATT Characteristics
    0x2A00: "Device Name",
    0x2A01: "Appearance",
    0x2A02: "Peripheral Privacy Flag",
    0x2A03: "Reconnection Address",
    0x2A04: "Peripheral Preferred Connection Parameters",
    0x2A05: "Service Changed",
    0x2A06: "Alert Level",
    0x2A07: "Tx Power Level",
    0x2A19: "Battery Level",
    0x2A23: "System ID",
    0x2A24: "Model Number String",
    0x2A25: "Serial Number String",
    0x2A26: "Firmware Revision String",
    0x2A27: "Hardware Revision String",
    0x2A28: "Software Revision String",
    0x2A29: "Manufacturer Name String",
    0x2A2A: "IEEE 11073-20601 Regulatory Certification Data List",
    0x2A50: "PnP ID",
    0x2AA6: "Central Address Resolution",
    0x2AC9: "Resolvable Private Address Only",
    0x2B29: "Client Supported Features",
    0x2B2A: "Database Hash",
    0x2B3A: "Server Supported Features",
    # Standard GATT Descriptors
    0x2900: "Characteristic Extended Properties",
    0x2901: "Characteristic User Description",
    0x2902: "Client Characteristic Configuration (CCCD)",
    0x2903: "Server Characteristic Configuration",
    0x2904: "Characteristic Presentation Format",
    0x2905: "Characteristic Aggregate Format",
}


def resolve_ble_uuid(uuid_str: str) -> str:
    """Resolve 16-bit or 128-bit Bluetooth base UUIDs to human-readable names."""
    if not uuid_str:
        return "Unknown"
    u = uuid_str.strip().lower()
    # Check 0000xxxx-0000-1000-8000-00805f9b34fb
    if len(u) == 36 and u.endswith("-0000-1000-8000-00805f9b34fb") and u.startswith("0000"):
        try:
            u16 = int(u[4:8], 16)
            if u16 in BLE_UUID16_NAMES:
                return f"0x{u16:04X} ({BLE_UUID16_NAMES[u16]})"
            return f"0x{u16:04X}"
        except ValueError:
            pass
    elif u.startswith("0x") and len(u) <= 6:
        try:
            u16 = int(u, 16)
            if u16 in BLE_UUID16_NAMES:
                return f"0x{u16:04X} ({BLE_UUID16_NAMES[u16]})"
        except ValueError:
            pass
    return uuid_str


def extract_uuid16(uuid_str: str):
    if not uuid_str:
        return None
    u = uuid_str.strip().lower()
    if len(u) == 36 and u.endswith("-0000-1000-8000-00805f9b34fb") and u.startswith("0000"):
        try:
            return int(u[4:8], 16)
        except ValueError:
            return None
    if u.startswith("0x") and len(u) <= 6:
        try:
            return int(u, 16)
        except ValueError:
            return None
    return None


def dissect_ble_ad_payload(raw_hex: str):
    """Parse raw BLE Advertising + Scan Response bytes into individual LTV AD structures."""
    if not raw_hex:
        return []
    try:
        raw = bytes.fromhex(raw_hex)
    except ValueError:
        return []
    structures = []
    idx = 0
    n = len(raw)
    while idx < n:
        length = raw[idx]
        if length == 0:
            idx += 1
            continue
        if idx + 1 + length > n:
            structures.append({
                "offset": idx,
                "length": length,
                "ad_type_hex": "0x??",
                "ad_type_name": "Truncated AD Structure",
                "data_hex": raw[idx:].hex(),
                "decoded": "Truncated AD structure",
            })
            break
        ad_type = raw[idx + 1]
        data = raw[idx + 2 : idx + 1 + length]
        type_name = BLE_AD_TYPES.get(ad_type, f"Unknown AD Type (0x{ad_type:02X})")
        decoded = ""
        if ad_type == 0x01 and len(data) >= 1:
            b = data[0]
            flags = []
            if b & 0x01:
                flags.append("LE Limited Discoverable")
            if b & 0x02:
                flags.append("LE General Discoverable")
            if b & 0x04:
                flags.append("BR/EDR Not Supported")
            if b & 0x08:
                flags.append("Simultaneous LE & BR/EDR (Controller)")
            if b & 0x10:
                flags.append("Simultaneous LE & BR/EDR (Host)")
            decoded = f"0x{b:02X} [{', '.join(flags) if flags else 'None'}]"
        elif ad_type in (0x02, 0x03) and len(data) >= 2:
            uuids = []
            for j in range(0, len(data) - 1, 2):
                u16 = data[j] | (data[j + 1] << 8)
                uname = BLE_UUID16_NAMES.get(u16, "Vendor/Custom")
                uuids.append(f"0x{u16:04X} ({uname})")
            decoded = ", ".join(uuids)
        elif ad_type in (0x06, 0x07) and len(data) >= 16:
            uuids = []
            for j in range(0, len(data) - 15, 16):
                b16 = data[j : j + 16][::-1]
                h = b16.hex()
                u_str = f"{h[0:8]}-{h[8:12]}-{h[12:16]}-{h[16:20]}-{h[20:32]}"
                uuids.append(u_str)
            decoded = ", ".join(uuids)
        elif ad_type in (0x08, 0x09):
            decoded = f"'{data.decode('utf-8', errors='replace')}'"
        elif ad_type == 0x0A and len(data) == 1:
            txp = int.from_bytes(data, byteorder="little", signed=True)
            decoded = f"{txp} dBm"
        elif ad_type == 0x12 and len(data) == 4:
            c_min = int.from_bytes(data[0:2], "little")
            c_max = int.from_bytes(data[2:4], "little")
            min_str = f"{c_min * 1.25:.2f} ms" if c_min != 0xFFFF else "No specific min"
            max_str = f"{c_max * 1.25:.2f} ms" if c_max != 0xFFFF else "No specific max"
            decoded = f"Min={min_str} (0x{c_min:04X}), Max={max_str} (0x{c_max:04X})"
        elif ad_type == 0x16 and len(data) >= 2:
            u16 = data[0] | (data[1] << 8)
            uname = BLE_UUID16_NAMES.get(u16, "Service")
            sdata = data[2:]
            ascii_preview = "".join(chr(c) if 32 <= c <= 126 else "." for c in sdata)
            decoded = f"UUID=0x{u16:04X} ({uname}), Payload={sdata.hex()} (ASCII: '{ascii_preview}')"
        elif ad_type == 0x19 and len(data) == 2:
            app = int.from_bytes(data, "little")
            decoded = f"0x{app:04X} ({app})"
        elif ad_type == 0xFF and len(data) >= 2:
            cid = data[0] | (data[1] << 8)
            cname = BLE_COMPANY_IDS.get(cid, "Unknown Manufacturer")
            mdata = data[2:]
            extra = ""
            if cid == 0x004C and len(mdata) >= 1:
                sub_t = mdata[0]
                sub_name = APPLE_CONTINUITY_TYPES.get(sub_t, f"SubType 0x{sub_t:02X}")
                extra = f" [Apple Continuity: {sub_name}]"
            ascii_preview = "".join(chr(c) if 32 <= c <= 126 else "." for c in mdata)
            decoded = f"Company=0x{cid:04X} ({cname}){extra}, Data={mdata.hex()} (ASCII: '{ascii_preview}')"
        else:
            ascii_preview = "".join(chr(c) if 32 <= c <= 126 else "." for c in data)
            decoded = f"Hex={data.hex()} (ASCII: '{ascii_preview}')"

        structures.append({
            "offset": idx,
            "length": length,
            "ad_type_hex": f"0x{ad_type:02X}",
            "ad_type_name": type_name,
            "data_hex": data.hex(),
            "decoded": decoded,
        })
        idx += 1 + length
    return structures


def decode_gatt_value(uuid_str: str, val_hex: str, val_ascii: str) -> str:
    """Decode standard Bluetooth SIG GATT characteristic and descriptor binary payloads."""
    if not val_hex:
        return "(empty / write-only or notify-only)"
    try:
        b = bytes.fromhex(val_hex)
    except ValueError:
        return val_ascii or val_hex

    u16 = extract_uuid16(uuid_str)
    if u16 in (0x2A00, 0x2A24, 0x2A25, 0x2A26, 0x2A27, 0x2A28, 0x2A29, 0x2901):
        return f"'{b.decode('utf-8', errors='replace')}'"
    if u16 == 0x2A01 and len(b) == 2:
        app = int.from_bytes(b, "little")
        return f"Appearance=0x{app:04X} ({app})"
    if u16 == 0x2A04 and len(b) == 8:
        c_min = int.from_bytes(b[0:2], "little")
        c_max = int.from_bytes(b[2:4], "little")
        lat = int.from_bytes(b[4:6], "little")
        sup = int.from_bytes(b[6:8], "little")
        min_s = f"{c_min * 1.25:.2f}ms" if c_min != 0xFFFF else "none"
        max_s = f"{c_max * 1.25:.2f}ms" if c_max != 0xFFFF else "none"
        sup_s = f"{sup * 10}ms" if sup != 0xFFFF else "none"
        return f"MinInterval={min_s}, MaxInterval={max_s}, Latency={lat} events, SupervisionTimeout={sup_s}"
    if u16 == 0x2A05 and len(b) == 4:
        h_start = int.from_bytes(b[0:2], "little")
        h_end = int.from_bytes(b[2:4], "little")
        return f"Affected Handle Range: 0x{h_start:04X} .. 0x{h_end:04X}"
    if u16 == 0x2A19 and len(b) == 1:
        return f"Battery Level: {b[0]}%"
    if u16 == 0x2A50 and len(b) == 7:
        src = "Bluetooth SIG" if b[0] == 1 else ("USB Implementers Forum" if b[0] == 2 else f"Src={b[0]}")
        vid = int.from_bytes(b[1:3], "little")
        pid = int.from_bytes(b[3:5], "little")
        ver = int.from_bytes(b[5:7], "little")
        return f"VendorIDSource={src}, VID=0x{vid:04X}, PID=0x{pid:04X}, Version=0x{ver:04X}"
    if u16 == 0x2AA6 and len(b) == 1:
        return f"Central Address Resolution Supported: {'Yes (1)' if b[0] == 1 else 'No (0)'}"
    if u16 == 0x2AC9 and len(b) == 1:
        return f"RPA Only: {b[0]}"
    if u16 == 0x2902 and len(b) == 2:
        cccd = int.from_bytes(b, "little")
        modes = []
        if cccd & 0x0001:
            modes.append("Notifications ENABLED")
        if cccd & 0x0002:
            modes.append("Indications ENABLED")
        if not modes:
            modes.append("Notifications/Indications DISABLED (0x0000)")
        return f"0x{cccd:04X} ({', '.join(modes)})"
    if u16 == 0x2900 and len(b) == 2:
        ext = int.from_bytes(b, "little")
        return f"ExtendedProps=0x{ext:04X} (ReliableWrite={bool(ext & 1)}, WritableAux={bool(ext & 2)})"
    if u16 == 0x2904 and len(b) == 7:
        fmt = b[0]
        exp = int.from_bytes(b[1:2], "little", signed=True)
        unit = int.from_bytes(b[2:4], "little")
        ns = b[4]
        desc = int.from_bytes(b[5:7], "little")
        return f"Format=0x{fmt:02X}, Exponent={exp}, Unit=0x{unit:04X}, Namespace={ns}, Desc=0x{desc:04X}"

    if val_ascii and any(32 <= ord(c) <= 126 for c in val_ascii):
        return f"0x{val_hex} (ASCII: '{val_ascii}')"
    return f"0x{val_hex}"


def run_ble_scan(fd, duration=8, active=True, enum_all=False, notify_ms=2500, as_json=False):
    send_cmd_and_read_json(fd, "PAUSE", {"ack"}, timeout=2.0)
    drain_serial(fd)
    act_int = 1 if active else 0
    if not as_json:
        mode_str = "ACTIVE (SCAN_REQ + SCAN_RSP)" if active else "PASSIVE (Listen-Only)"
        print(f"=== 2.4 GHz BLE Discovery Scan [{mode_str}] | Duration={duration}s ===")
    msgs = send_cmd_and_read_json(
        fd,
        f"BLESCAN {duration} {act_int}",
        {"ble_scan_start", "ble_dev", "ble_scan_done", "error"},
        timeout=duration + 12.0,
        count=500,
    )
    os.write(fd, b"MODE SWEEP\n")

    devs = []
    for m in msgs:
        if m.get("type") == "ble_dev":
            m["ad_structures"] = dissect_ble_ad_payload(m.get("raw_payload_hex", ""))
            devs.append(m)

    devs.sort(key=lambda x: x.get("rssi", -128), reverse=True)

    if not as_json:
        print(f"Discovered {len(devs)} BLE Device(s):")
        for idx, d in enumerate(devs, 1):
            name = d.get("name") or "<Unnamed>"
            pkts = d.get("adv_pkts", 1)
            r_min = d.get("rssi_min", d.get("rssi"))
            r_max = d.get("rssi_max", d.get("rssi"))
            r_avg = d.get("rssi_avg", d.get("rssi"))
            print(
                f"\n  [{idx}] {d.get('mac')} ({d.get('addr_type')}, type_id={d.get('addr_type_id')}) | "
                f"RSSI: {r_max} dBm (avg {r_avg} / min {r_min}, {pkts} pkts) | Name: {name}"
            )
            if d.get("tx_power", -999) != -999:
                print(f"      TX Power:   {d['tx_power']} dBm")
            if d.get("appearance", -1) != -1:
                print(f"      Appearance: 0x{d['appearance']:04X} ({d['appearance']})")
            if d.get("service_uuids"):
                resolved_uuids = [resolve_ble_uuid(u) for u in d["service_uuids"]]
                print(f"      Services:   {', '.join(resolved_uuids)}")
            if d.get("service_data"):
                for sd in d["service_data"]:
                    print(f"      Svc Data:   {resolve_ble_uuid(sd.get('uuid',''))} -> {sd.get('hex','')}")
            if d.get("mfg_hex"):
                print(f"      Mfg Hex:    {d.get('mfg_hex')}")
            print(f"      Raw AD+SR ({d.get('raw_payload_len', 0)} bytes): {d.get('raw_payload_hex', '')}")
            for ad in d.get("ad_structures", []):
                print(
                    f"        - [offset {ad['offset']:02d}, len {ad['length']:2d}] "
                    f"{ad['ad_type_hex']} {ad['ad_type_name']}: {ad['decoded']}"
                )

    enum_results = []
    if enum_all and devs:
        if not as_json:
            print(f"\n[*] Proceeding to Active GATT Deep Enumeration across {len(devs)} discovered BLE device(s)...")
        for d in devs:
            mac = d.get("mac")
            addr_t = d.get("addr_type_id", -1)
            res = run_ble_enum(
                fd,
                mac,
                addr_type=addr_t,
                notify_ms=notify_ms,
                as_json=False,
                quiet_json=as_json,
            )
            enum_results.append(res)

    summary = {
        "survey_type": "ble_scan",
        "active_scan": active,
        "duration_s": duration,
        "devices_found": len(devs),
        "devices": devs,
    }
    if enum_results:
        summary["gatt_enumerations"] = enum_results

    log_survey(summary)
    if as_json:
        print(json.dumps(summary, indent=2))
    return summary


def run_ble_enum(fd, target_mac, addr_type=-1, notify_ms=2500, scan_time=6, as_json=False, quiet_json=False):
    if target_mac.lower() == "all":
        return run_ble_scan(fd, duration=scan_time, active=True, enum_all=True, notify_ms=notify_ms, as_json=as_json)

    send_cmd_and_read_json(fd, "PAUSE", {"ack"}, timeout=2.0)
    drain_serial(fd)
    if not as_json and not quiet_json:
        print(
            f"\n=== Deep BLE GATT Enumeration: Target={target_mac} (addr_type={addr_type}, notify_wait={notify_ms}ms) ==="
        )

    cmd = f"BLEENUM {target_mac} {addr_type} {notify_ms}"
    timeout_s = 25.0 + (notify_ms / 1000.0)
    msgs = send_cmd_and_read_json(
        fd,
        cmd,
        {
            "ble_enum_start",
            "ble_enum_connected",
            "ble_enum_service",
            "ble_enum_char",
            "ble_enum_desc",
            "ble_enum_notify_wait",
            "ble_enum_notify",
            "ble_enum_done",
            "ble_enum_error",
            "error",
        },
        timeout=timeout_s,
        count=1000,
    )
    os.write(fd, b"MODE SWEEP\n")

    conn_info = None
    err_info = None
    done_info = None
    services_map = {}
    services_list = []
    char_map = {}
    notifications = []

    for m in msgs:
        t = m.get("type")
        if t == "ble_enum_connected":
            conn_info = m
        elif t in ("ble_enum_error", "error"):
            err_info = m
        elif t == "ble_enum_service":
            suuid = m.get("uuid")
            svc_obj = {
                "uuid": suuid,
                "name": resolve_ble_uuid(suuid),
                "handle": m.get("handle"),
                "characteristics": [],
            }
            services_map[suuid] = svc_obj
            services_list.append(svc_obj)
        elif t == "ble_enum_char":
            suuid = m.get("svc_uuid")
            cuuid = m.get("uuid")
            ch_handle = m.get("handle")
            val_hex = m.get("val_hex", "")
            val_ascii = m.get("val_ascii", "")
            raw_props = m.get("props", [])
            if isinstance(raw_props, dict):
                props_list = [k for k, v in raw_props.items() if v]
            elif isinstance(raw_props, list):
                props_list = raw_props
            else:
                props_list = []
            c_obj = {
                "uuid": cuuid,
                "name": resolve_ble_uuid(cuuid),
                "handle": ch_handle,
                "props": props_list,
                "val_len": m.get("val_len", 0),
                "val_hex": val_hex,
                "val_ascii": val_ascii,
                "decoded": decode_gatt_value(cuuid, val_hex, val_ascii),
                "descriptors": [],
            }
            char_map[ch_handle] = c_obj
            if suuid in services_map:
                services_map[suuid]["characteristics"].append(c_obj)
            else:
                svc_obj = {
                    "uuid": suuid,
                    "name": resolve_ble_uuid(suuid),
                    "handle": 0,
                    "characteristics": [c_obj],
                }
                services_map[suuid] = svc_obj
                services_list.append(svc_obj)
        elif t == "ble_enum_desc":
            ch_handle = m.get("char_handle")
            duuid = m.get("uuid")
            val_hex = m.get("val_hex", "")
            val_ascii = m.get("val_ascii", "")
            d_obj = {
                "uuid": duuid,
                "name": resolve_ble_uuid(duuid),
                "handle": m.get("handle"),
                "val_len": m.get("val_len", 0),
                "val_hex": val_hex,
                "val_ascii": val_ascii,
                "decoded": decode_gatt_value(duuid, val_hex, val_ascii),
            }
            if ch_handle in char_map:
                char_map[ch_handle]["descriptors"].append(d_obj)
        elif t == "ble_enum_notify":
            notifications.append(m)
        elif t == "ble_enum_done":
            done_info = m

    summary = {
        "survey_type": "ble_gatt_enum",
        "target_mac": target_mac,
        "connected": conn_info is not None,
        "connection": conn_info,
        "error": err_info,
        "services_count": len(services_list),
        "characteristics_count": len(char_map),
        "notifications_count": len(notifications),
        "services": services_list,
        "notifications": notifications,
        "summary": done_info,
    }
    log_survey(summary)

    if as_json and not quiet_json:
        print(json.dumps(summary, indent=2))
        return summary

    if not quiet_json:
        if not conn_info:
            reason = (done_info or {}).get("error") or (err_info or {}).get("msg") or "Target non-connectable or out of range"
            print(f"  [!] GATT Connection Failed: {reason}")
            return summary
        addr_t_name = "PUBLIC" if conn_info.get("addr_type") == 0 else "RANDOM"
        print(
            f"  [+] Connected to {conn_info.get('mac')} ({addr_t_name}, type={conn_info.get('addr_type')}) in {conn_info.get('connect_ms')} ms | "
            f"Negotiated ATT MTU: {conn_info.get('mtu')} bytes | Live Link RSSI: {conn_info.get('rssi')} dBm"
        )
        print(
            f"  [+] Enumerated {len(services_list)} Primary Service(s), {len(char_map)} Characteristic(s), "
            f"{len(notifications)} Live Notification(s):"
        )
        for svc in services_list:
            print(f"\n  [SERVICE] Handle 0x{svc['handle']:04X} ({svc['handle']}) | {svc['name']}")
            if not svc["characteristics"]:
                print("      (No characteristics exposed)")
            for ch in svc["characteristics"]:
                props_str = ", ".join(ch["props"]).upper() if ch["props"] else "NONE"
                print(
                    f"    |-- [CHAR] Handle 0x{ch['handle']:04X} ({ch['handle']:2d}) | {ch['name']} | Props: [{props_str}]"
                )
                if "read" in ch["props"] or ch["val_len"] > 0:
                    print(f"    |          Value ({ch['val_len']}B): {ch['decoded']}  [raw: {ch['val_hex']}]")
                for desc in ch["descriptors"]:
                    print(
                        f"    |     +-- [DESC] Handle 0x{desc['handle']:04X} ({desc['handle']:2d}) | {desc['name']}"
                    )
                    print(f"    |                Value ({desc['val_len']}B): {desc['decoded']}  [raw: {desc['val_hex']}]")
        if notifications:
            print(f"\n  [LIVE NOTIFICATIONS CAPTURED ({len(notifications)})]")
            for idx, n in enumerate(notifications, 1):
                u_str = n.get("uuid") or n.get("char_uuid") or ""
                h_val = n.get("handle") or n.get("char_handle") or 0
                ev_str = n.get("event") or ("notify" if n.get("is_notify") else "indicate")
                print(
                    f"    ({idx}) Char {resolve_ble_uuid(u_str)} (Handle 0x{h_val:04X}) | "
                    f"event={ev_str} | len={n.get('len')}B | hex={n.get('hex')} | ascii='{n.get('ascii')}'"
                )
    return summary


def main():
    parser = argparse.ArgumentParser(description="Heltec V3 Raw Spectrum & RF Survey Tool")
    sub = parser.add_subparsers(dest="subcmd", required=True)

    p_sw = sub.add_parser("sweep", help="Perform Sub-GHz raw RSSI spectrum sweep")
    p_sw.add_argument(
        "preset",
        nargs="?",
        default="ism",
        choices=list(BAND_PRESETS.keys()) + ["custom"],
        help="Band preset (ism, ism-fine, anz, anz-fine, us915, eu868, ism433, wide, custom)",
    )
    p_sw.add_argument("--start", type=float, help="Custom start frequency (MHz, 150-960)")
    p_sw.add_argument("--stop", type=float, help="Custom stop frequency (MHz, 150-960)")
    p_sw.add_argument("--step", type=float, help="Step size in kHz (default from preset)")
    p_sw.add_argument("-p", "--passes", type=int, default=6, help="Number of sweep passes to aggregate")
    p_sw.add_argument("-s", "--samples", type=int, default=30, help="RSSI samples per bin per pass")
    p_sw.add_argument("--save-baseline", metavar="NAME_OR_PATH", help="Save this sweep as a baseline (stored in baselines/<name>.json or path)")
    p_sw.add_argument("--diff", metavar="NAME_OR_PATH", help="Compare this sweep against a saved baseline and highlight new/changed emitters")
    p_sw.add_argument("--threshold", type=float, default=4.0, help="Delta threshold in dB for --diff anomaly detection (default 4.0)")
    p_sw.add_argument("--json", action="store_true", help="Output JSON")

    p_wf = sub.add_parser("wifi", help="Perform 2.4 GHz Wi-Fi spectrum & AP survey")
    p_wf.add_argument("--json", action="store_true", help="Output JSON")

    p_ws = sub.add_parser("wifi-sniff", help="Passive 802.11 promiscuous sniff & IE/client dissector (WIFIDEEP)")
    p_ws.add_argument("-c", "--ch", type=int, default=1, help="2.4 GHz Wi-Fi channel 1-14 (default 1)")
    p_ws.add_argument("-d", "--duration", type=float, default=8.0, help="Capture duration in seconds 0.5-30 (default 8.0)")
    p_ws.add_argument("-b", "--bssid", help="Filter output to a specific BSSID (e.g. AA:BB:CC:DD:EE:FF)")
    p_ws.add_argument("--json", action="store_true", help="Output JSON")

    _sn_f, _sn_bw, _sn_sf, _sn_sync = _REG_PROF["sniff_primary"]
    p_sn = sub.add_parser("sniff", help="Raw promiscuous LoRa packet sniffer")
    p_sn.add_argument("--freq", type=float, default=_sn_f, help=f"Frequency MHz (default {_sn_f})")
    p_sn.add_argument("--bw", type=float, default=_sn_bw, help=f"Bandwidth kHz (default {_sn_bw})")
    p_sn.add_argument("--sf", type=int, default=_sn_sf, help=f"Spreading factor 7-12 (default {_sn_sf})")
    p_sn.add_argument("--sync", default=_sn_sync, help="Sync word hex (2B=Meshtastic, 34=LoRaWAN, 12=Private)")
    p_sn.add_argument("-d", "--duration", type=float, default=15.0, help="Listen duration in seconds")
    p_sn.add_argument("--json", action="store_true", help="Output JSON")

    p_full = sub.add_parser("full-survey", help="Run multi-band Sub-GHz + 2.4 GHz RF survey")
    p_full.add_argument("--json", action="store_true", help="Output JSON")

    p_stat = sub.add_parser("status", help="Query live scanner status and configuration")
    p_stat.add_argument("--json", action="store_true", help="Output JSON")

    p_shut = sub.add_parser("shutdown", help="Park SX1262 & Wi-Fi in sleep mode and power off OLED for safe USB disconnect")
    p_shut.add_argument("--json", action="store_true", help="Output JSON")

    p_wake = sub.add_parser("wake", help="Wake OLED & SX1262 and resume live spectrum sweep")
    p_wake.add_argument("--json", action="store_true", help="Output JSON")

    p_led = sub.add_parser("led", help="Control onboard GPIO35 White LED (PWM dimming, blink, breathe, RSSI, sweep)")
    p_led.add_argument(
        "mode",
        choices=["off", "on", "blink", "breathe", "rssi", "sweep"],
        help="LED operating mode",
    )
    p_led.add_argument("-b", "--brightness", type=int, default=255, help="PWM brightness 0-255 (default 255)")
    p_led.add_argument("--on-ms", type=int, default=100, help="Blink ON duration in ms (default 100)")
    p_led.add_argument("--off-ms", type=int, default=100, help="Blink OFF duration in ms (default 100)")
    p_led.add_argument("--period-ms", type=int, default=2000, help="Breathe cycle period in ms (default 2000)")
    p_led.add_argument("--json", action="store_true", help="Output JSON")

    p_morse = sub.add_parser("morse", help="Transmit arbitrary text in ITU Morse code on the onboard LED")
    p_morse.add_argument("text", help="Text message to blink in Morse code (e.g. 'SOS' or 'CQ CQ')")
    p_morse.add_argument("-w", "--wpm", type=int, default=15, help="Speed in Words Per Minute (3-50, default 15)")
    p_morse.add_argument("--once", action="store_true", help="Transmit once and stop (default repeats continuously)")
    p_morse.add_argument("--json", action="store_true", help="Output JSON")

    p_view = sub.add_parser("view", help="Switch live OLED spectrum display view (same as double-tapping PRG)")
    p_view.add_argument(
        "mode",
        choices=["bar", "waterfall", "peaks", "foxhunt", "nyan_split", "nyan_classic", "0", "1", "2", "3", "4", "5"],
        help="OLED display view mode (bar=0, waterfall=1, peaks=2, foxhunt=3, nyan_split=4, nyan_classic=5)",
    )

    p_pre = sub.add_parser("preset", help="Switch active on-device hardware band preset 0-5 (same as single-tapping PRG)")
    p_pre.add_argument("index", type=int, choices=[0, 1, 2, 3, 4, 5], help="Preset index 0-5")

    p_nyan = sub.add_parser("nyan", help="Preview Nyan Cat OLED graphics modes (0/off, 1..5, or 'tour' to demo all 5)")
    p_nyan.add_argument(
        "mode",
        choices=["off", "0", "1", "2", "3", "4", "5", "surfer", "rainbow", "hud", "classic", "split", "tour"],
        help="Nyan Cat mode: 0/off, 1/surfer, 2/rainbow, 3/hud, 4/classic, 5/split, or tour",
    )
    p_nyan.add_argument("-d", "--dwell", type=float, default=5.0, help="Seconds per mode during 'tour' (default 5.0)")

    p_ble = sub.add_parser("ble", help="Run BLE 2.4 GHz scan (Active SCAN_REQ+SCAN_RSP or Passive) with full AD payload dissection")
    p_ble.add_argument("-d", "--duration", type=int, default=8, help="Scan duration in seconds (default 8)")
    p_ble.add_argument("--passive", action="store_true", help="Passive listening only (do not transmit SCAN_REQ packets)")
    p_ble.add_argument("--enum-all", action="store_true", help="Automatically connect and deep-enumerate GATT on every discovered BLE device")
    p_ble.add_argument("--notify-ms", type=int, default=2500, help="Notification listen window (ms) when --enum-all is used (default 2500)")
    p_ble.add_argument("--json", action="store_true", help="Output JSON")

    p_ble_enum = sub.add_parser("ble-enum", help="Active BLE GATT Client connection & deep service/characteristic/descriptor/notification enumeration")
    p_ble_enum.add_argument("mac", help="Target BLE MAC address (e.g. AA:BB:CC:DD:EE:FF) or 'all' to scan & enumerate all discovered devices")
    p_ble_enum.add_argument("-t", "--addr-type", type=int, default=-1, choices=[-1, 0, 1], help="Address type: -1=auto-try Public & Random (default), 0=Public, 1=Random")
    p_ble_enum.add_argument("-n", "--notify-ms", type=int, default=2500, help="Duration in ms to listen for live GATT notifications after subscribing (default 2500)")
    p_ble_enum.add_argument("-d", "--scan-time", type=int, default=6, help="Scan duration in seconds when mac='all' (default 6)")
    p_ble_enum.add_argument("--json", action="store_true", help="Output JSON")

    p_live = sub.add_parser(
        "live",
        aliases=["waterfall"],
        help="Live scrolling ANSI terminal waterfall & spectrum mirror of the Heltec stream",
    )
    p_live.add_argument(
        "preset",
        nargs="?",
        default=None,
        choices=list(BAND_PRESETS.keys()) + ["custom"],
        help="Optional band preset (default: keep radio's current range)",
    )
    p_live.add_argument("--start", type=float, help="Custom start frequency (MHz, 150-960)")
    p_live.add_argument("--stop", type=float, help="Custom stop frequency (MHz, 150-960)")
    p_live.add_argument("--step", type=float, help="Step size in kHz (default from preset)")
    p_live.add_argument("-s", "--samples", type=int, default=25, help="RSSI samples per bin (default 25)")
    p_live.add_argument("--view", choices=["both", "waterfall", "spectrum"], default="both", help="Terminal layout (default: both)")
    p_live.add_argument("--no-color", action="store_true", help="Disable ANSI 256-color heatmap")
    p_live.add_argument("--frames", type=int, default=0, help="Stop after N sweeps (default 0 = continuous until Ctrl+C)")

    args = parser.parse_args()
    fd = open_serial(SERIAL_PORT)
    try:
        if args.subcmd == "sweep":
            if args.start and args.stop:
                f1, f2, st = args.start, args.stop, (args.step or 100.0)
            else:
                f1, f2, st, _ = BAND_PRESETS[args.preset]
                if args.step:
                    st = args.step
            run_sweep(
                fd,
                f1,
                f2,
                st,
                passes=args.passes,
                samples=args.samples,
                as_json=args.json,
                save_baseline=args.save_baseline,
                diff_baseline=args.diff,
                diff_threshold=args.threshold,
            )
        elif args.subcmd == "wifi":
            run_wifi_survey(fd, as_json=args.json)
        elif args.subcmd == "wifi-sniff":
            run_wifi_sniff(fd, ch=args.ch, duration_s=args.duration, bssid_filter=args.bssid, as_json=args.json)
        elif args.subcmd == "sniff":
            run_sniff(fd, args.freq, args.bw, args.sf, args.sync, args.duration, as_json=args.json)
        elif args.subcmd == "status":
            drain_serial(fd)
            res = send_cmd_and_read_json(fd, "STATUS", {"status"}, timeout=3.0)
            out = res[-1] if res else {"error": "No response from scanner"}
            print(json.dumps(out, indent=2))
        elif args.subcmd == "shutdown":
            drain_serial(fd)
            res = send_cmd_and_read_json(fd, "SHUTDOWN", {"ack"}, timeout=3.0)
            out = res[-1] if res else {"error": "No response from scanner"}
            if args.json:
                print(json.dumps(out, indent=2))
            else:
                print("[+] Heltec V3 gracefully parked: SX1262 in sleep mode, Wi-Fi/BLE off, Vext OLED power off.")
                print("[+] Safe to unplug USB cable, or run `python3 rf_scanner.py wake` to resume.")
                print(json.dumps(out, indent=2))
        elif args.subcmd == "wake":
            drain_serial(fd)
            res = send_cmd_and_read_json(fd, "WAKE", {"ack"}, timeout=3.0)
            out = res[-1] if res else {"error": "No response from scanner"}
            if args.json:
                print(json.dumps(out, indent=2))
            else:
                print("[+] Heltec V3 awakened: OLED re-initialized and SX1262 live sweep resumed.")
                print(json.dumps(out, indent=2))
        elif args.subcmd == "led":
            drain_serial(fd)
            m = args.mode.upper()
            if m == "OFF":
                cmd = "LED OFF"
            elif m == "ON":
                cmd = f"LED ON {args.brightness}"
            elif m == "BLINK":
                cmd = f"LED BLINK {args.on_ms} {args.off_ms} {args.brightness}"
            elif m == "BREATHE":
                cmd = f"LED BREATHE {args.period_ms} {args.brightness}"
            elif m == "RSSI":
                cmd = "LED RSSI"
            else:
                cmd = "LED SWEEP"
            res = send_cmd_and_read_json(fd, cmd, {"ack", "error"}, timeout=3.0)
            out = res[-1] if res else {"error": "No response from scanner"}
            print(json.dumps(out, indent=2))
        elif args.subcmd == "morse":
            drain_serial(fd)
            rep = 0 if args.once else 1
            cmd = f"MORSE {args.wpm} {rep} {args.text}"
            res = send_cmd_and_read_json(fd, cmd, {"ack", "error"}, timeout=3.0)
            out = res[-1] if res else {"error": "No response from scanner"}
            print(json.dumps(out, indent=2))
        elif args.subcmd == "view":
            drain_serial(fd)
            vmap = {
                "bar": 0, "waterfall": 1, "peaks": 2, "foxhunt": 3,
                "nyan_split": 4, "nyan_classic": 5,
                "0": 0, "1": 1, "2": 2, "3": 3, "4": 4, "5": 5,
            }
            v = vmap[args.mode]
            res = send_cmd_and_read_json(fd, f"VIEW {v}", {"ack", "error"}, timeout=3.0)
            out = res[-1] if res else {"error": "No response from scanner"}
            print(json.dumps(out, indent=2))
        elif args.subcmd == "preset":
            drain_serial(fd)
            res = send_cmd_and_read_json(fd, f"PRESET {args.index}", {"preset_change", "error"}, timeout=3.0)
            out = res[-1] if res else {"error": "No response from scanner"}
            print(json.dumps(out, indent=2))
        elif args.subcmd == "nyan":
            nmap = {
                "off": 0, "0": 0,
                "surfer": 1, "1": 1,
                "rainbow": 2, "2": 2,
                "hud": 3, "3": 3,
                "classic": 4, "4": 4,
                "split": 5, "5": 5,
            }
            if args.mode == "tour":
                for m_idx, desc in [
                    (1, "Option 1: Spectrum Peak Surfer (Nyan rides strongest RF peak)"),
                    (2, "Option 2: Fox-Hunt Rainbow Bar (Trail length = live RSSI)"),
                    (3, "Option 3: Reactive Top Status HUD (Expression tracks SNR)"),
                    (4, "Option 4: Classic 4-Line ASCII Nyan Cat"),
                    (5, "Option 5: Split-Screen Nyan Spectrum Analyzer"),
                ]:
                    print(f"[*] Activating {desc} for {args.dwell:.1f}s...")
                    drain_serial(fd)
                    res = send_cmd_and_read_json(fd, f"NYAN {m_idx}", {"ack", "error"}, timeout=3.0)
                    if res:
                        print("   ", json.dumps(res[-1]))
                    time.sleep(args.dwell)
                print("[*] Tour complete (leaving Option 5 active; run `python3 rf_scanner.py nyan off` to restore standard UI).")
            else:
                nm = nmap[args.mode]
                drain_serial(fd)
                res = send_cmd_and_read_json(fd, f"NYAN {nm}", {"ack", "error"}, timeout=3.0)
                out = res[-1] if res else {"error": "No response from scanner"}
                print(json.dumps(out, indent=2))
        elif args.subcmd == "ble":
            run_ble_scan(
                fd,
                duration=args.duration,
                active=not args.passive,
                enum_all=args.enum_all,
                notify_ms=args.notify_ms,
                as_json=args.json,
            )
        elif args.subcmd == "ble-enum":
            run_ble_enum(
                fd,
                target_mac=args.mac,
                addr_type=args.addr_type,
                notify_ms=args.notify_ms,
                scan_time=args.scan_time,
                as_json=args.json,
            )
        elif args.subcmd in ("live", "waterfall"):
            f1 = f2 = st = smp = None
            if args.start and args.stop:
                f1, f2, st, smp = args.start, args.stop, (args.step or 100.0), args.samples
            elif args.preset and args.preset != "custom":
                f1, f2, st, _ = BAND_PRESETS[args.preset]
                if args.step:
                    st = args.step
                smp = args.samples
            run_live_waterfall(
                fd,
                f_start=f1,
                f_stop=f2,
                step_khz=st,
                samples=smp,
                view=args.view,
                use_color=not args.no_color,
                max_frames=args.frames,
            )
        elif args.subcmd == "full-survey":
            out = {}
            rf1, rf2, rst, _ = _REG_PROF["ism_sweep"]
            out["ism_regional"] = run_sweep(fd, rf1, rf2, rst, passes=8, samples=35, as_json=args.json)
            if not args.json:
                print()
            out["eu_863_870"] = run_sweep(fd, 863.0, 870.0, 100.0, passes=4, samples=25, as_json=args.json)
            if not args.json:
                print()
            out["ism_433_435"] = run_sweep(fd, 433.0, 435.0, 50.0, passes=4, samples=25, as_json=args.json)
            if not args.json:
                print()
            out["wifi_2_4ghz"] = run_wifi_survey(fd, as_json=args.json)
            if not args.json:
                print()
            out["ble_2_4ghz"] = run_ble_scan(fd, duration=6, active=True, enum_all=False, as_json=args.json)
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()
