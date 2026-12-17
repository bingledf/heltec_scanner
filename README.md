# Heltec WiFi LoRa 32 V3 — Raw RF Spectrum Scanner, Passive 802.11/BLE Dissector & Meshtastic Suite

A complete firmware and host-side RF reconnaissance, spectrum analysis, and mesh networking toolkit built for the **Heltec WiFi LoRa 32 V3 (`ESP32-S3` + `Semtech SX1262`)**.

This repository supports two interchangeable operating personas on the same hardware:
1. **Custom Raw RF Spectrum Scanner (`v1.4.0` — Currently Flashed):** Turns the Heltec V3 into a standalone & host-controlled **150.0–960.0 MHz** Sub-GHz spectrum analyzer (with 6 OLED display views, 6 band presets, and 5 interactive Nyan Cat ASCII/pixel HUD themes), **LoRa Channel Activity Detection (CAD)** & promiscuous packet sniffer, **100% passive 2.4 GHz 802.11 frame/IE dissector**, **passive Bluetooth 5.0 LE advertisement scanner**, and **non-blocking PWM LED / ITU Morse code controller** with a **multi-gesture physical button UI (`PRG` + `RST`)**.
2. **Meshtastic Node (Stock Firmware — Full 8 MB Image Backed Up):** Backed up bit-for-bit in [backup/](backup) for one-command restoration, paired with the [mesh_tool.py](mesh_tool.py) zero-reset background daemon and CLI.

---

## 1. Hardware Specifications & Safety Architecture

| Component | Specification |
| :--- | :--- |
| **Board** | Heltec WiFi LoRa 32 V3 (`ESP32-S3FN8` Dual-Core Xtensa LX7 @ 240 MHz, 8 MB Flash) |
| **Sub-GHz Transceiver** | **Semtech SX1262** (`SPI`: `SCK=9, MISO=11, MOSI=10, CS=8, RST=12, BUSY=13, DIO1=14`) |
| **Sub-GHz Scan Range** | **`150.000 MHz – 960.000 MHz`** continuous (`1 kHz` to `1 MHz` programmable step size) |
| **2.4 GHz Transceiver** | **ESP32-S3** (`2400.0 – 2483.5 MHz`: 802.11b/g/n Ch 1–14 + Bluetooth 5.0 Low Energy) |
| **Onboard Display** | `0.96"` 128×64 SSD1306 I2C OLED (`SDA=17, SCL=18, RST=21`, power-gated via `Vext=GPIO36` Active LOW) |
| **USB-UART Bridge** | Silicon Labs **CP2102** (`VID:PID 10c4:ea60` $\rightarrow$ `/dev/ttyUSB0` @ `115200 8N1`) |
| **Device MAC / Node ID** | Unique per board — read with `esptool.py --port /dev/ttyUSB0 flash_id` (Meshtastic Node ID = `!` + last 4 MAC bytes). Not recorded in this repo. |

### RF Transmit Safety Lock (Hardware + Host Enforced)
- **Receive / Scanning (`RX`) is 100% Unrestricted:** All frequency sweep (`RANGE`/`SWEEP`), LoRa `CAD`, LoRa `SNIFF`, 2.4 GHz `WIFI`, passive 802.11 promiscuous (`WIFIDEEP`), and passive `BLE` modes operate across the hardware's full `150.0–960.0 MHz` and `2400.0–2483.5 MHz` span without limitation.
- **Transmit (`TX`) is Hardware-Locked by Regulatory Region (`UNSET` = TX Disabled):** Both the firmware's `SafeSX1262` class in [spectrum_scanner/src/main.cpp](spectrum_scanner/src/main.cpp) (via `RF_REGION_*` in `spectrum_scanner/src/local_config.h`) and the host module [rf_safety.py](rf_safety.py) (via `HELTEC_REGION` or `region.local.json`, see [region.example.json](region.example.json)) block any Sub-GHz transmission when unconfigured or outside the selected regulatory ISM band (`ANZ`, `US`, `EU_868`, `EU_433`, `JP`). Furthermore, `WIFIDEEP` and `BLE` use strict receive-only monitor modes (`esp_wifi_set_promiscuous(true)` and `setActiveScan(false)`), emitting zero RF packets.

---

## 2. Host Computer Setup (Linux)

When setting up a new Linux host or preparing this workstation after a reboot, complete the following checks:

### 2.1 USB Serial Permissions & Conflict Prevention
1. **Verify the CP2102 USB-UART bridge is detected:**
   ```bash
   lsusb | grep -i 10c4:ea60
   ls -l /dev/ttyUSB0
   ```
   *(Note: Always use a data-capable USB-C cable; charge-only cables will power the OLED but will not enumerate `/dev/ttyUSB0`.)*
2. **Grant non-root serial port access (if running as a normal user):**
   ```bash
   sudo usermod -aG dialout,uucp $USER
   ```
3. **Prevent `ModemManager` or `brltty` from probing/resetting `/dev/ttyUSB0`:**
   `brltty` and `ModemManager` can toggle DTR/RTS on hotplug and reset the ESP32-S3. Disable or mask them if present:
   ```bash
   sudo systemctl stop brltty ModemManager 2>/dev/null || true
   ```

### 2.2 Software & Python Dependencies
Install Python 3 packages and PlatformIO (required only when recompiling firmware):
```bash
pip3 install pyserial cryptography meshtastic platformio esptool
```

### 2.3 Zero-Reset Serial Port Opening (Critical for Scripts & LLMs)
Standard serial utilities (including default `pyserial.Serial("/dev/ttyUSB0")`) pulse `DTR`/`RTS` on port open/close, which triggers the Heltec V3's auto-reset circuit and reboots the ESP32-S3.
- All tools in this project ([rf_scanner.py](rf_scanner.py), [deep_rf_survey.py](deep_rf_survey.py), [iot_ap_enumerator.py](iot_ap_enumerator.py), [mesh_tool.py](mesh_tool.py)) use low-level POSIX `os.open()` with `termios.HUPCL` cleared so the radio **never resets** when scripts connect or disconnect.

---

## 3. Flashing, Backing Up & Restoring Firmware

### 3.1 Taking a Full 8 MB Flash Backup
Before flashing new firmware, you can dump the entire 8 MB SPI flash over `/dev/ttyUSB0` at `921600` baud:
```bash
esptool.py --chip esp32s3 --port /dev/ttyUSB0 --baud 921600 read_flash 0x000000 0x800000 heltec_v3_backup.bin
```
The original factory/user Meshtastic state (node identity, NVS keys, channel config, and LittleFS filesystem) is preserved in [backup/heltec_v3_full_8MB_backup.bin](backup/heltec_v3_full_8MB_backup.bin) along with individual partition images and [backup/SHA256SUMS.txt](backup/SHA256SUMS.txt).

### 3.2 Building & Flashing the Custom Raw Spectrum Scanner (`v1.4.0`)
The custom firmware source lives in [spectrum_scanner/src/main.cpp](spectrum_scanner/src/main.cpp) with build configuration in [spectrum_scanner/platformio.ini](spectrum_scanner/platformio.ini).

To compile and flash over USB:
```bash
cd spectrum_scanner
pio run -t upload --upload-port /dev/ttyUSB0
```
*(Important: Ensure no background process is holding `/dev/ttyUSB0` open before uploading: `fuser -k /dev/ttyUSB0`.)*

### 3.3 Restoring the Original Meshtastic Firmware
To revert the Heltec V3 back to its exact original Meshtastic state (including all NVS cryptographic keys and node history):
```bash
cd backup
./restore_meshtastic.sh /dev/ttyUSB0
```

---

## 4. Standalone On-Device Operation, Button Gestures & Serial Protocol

Once flashed with `spectrum_scanner` (`v1.4.0`), the Heltec V3 boots immediately into **Autonomous Sub-GHz Spectrum Sweep Mode** (with Nyan Cat HUD graphics enabled by default) and can be operated either **completely standalone via its physical buttons and OLED display** (e.g., on a USB power bank in the field) or **over USB Serial (`/dev/ttyUSB0` @ `115200 8N1`)**.

### 4.1 Multi-Gesture Physical Button Controls (`PRG` + `RST`)
The Heltec V3 features two physical buttons beside the USB-C port:
- **`PRG` / `USR` (`GPIO 0`, active-LOW):** Monitored by a non-blocking, sub-millisecond state machine (`updateButtonController()`) that distinguishes single, double, triple, and quadruple clicks as well as long and extra-long holds (with a live progress bar on the OLED).
- **`RST` (`CHIP_PU` Hardware Reset):** Monitored across hardware resets via uninitialized RTC slow memory (`RTC_NOINIT_ATTR`) to distinguish a single reset tap from a rapid double-tap (`< 1.5 s`).

| Physical Gesture | Timing / Trigger | Action Performed |
| :--- | :--- | :--- |
| **`PRG` Single Short Press** | `1 tap (< 0.4 s)` | **Context-Sensitive Cycle / Wake:**<br>• **In Spectrum Sweep Mode:** Cycles through the **6 Built-In Band Presets** (`0..5`) and resets Peak-Hold & Waterfall.<br>• **In LoRa Sniffer Mode:** Toggles between the active region's **Primary** and **Secondary** LoRa sniffer presets.<br>• **In Wi-Fi / BLE Radar Mode:** Advances to the next page of discovered APs/devices (`3 per page`).<br>• **When Parked / Sleeping:** Wakes the OLED (`Vext` ON) and SX1262 and resumes sweeping. |
| **`PRG` Double-Click** | `2 taps (< 0.32 s gap)` | **Switch View / Rescan:**<br>• **In Spectrum Sweep Mode:** Cycles the **6 OLED Display Views** (`0:Bar Graph` $\rightarrow$ `1:Time Waterfall` $\rightarrow$ `2:Top-4 Peaks` $\rightarrow$ `3:Fox-Hunt Meter` $\rightarrow$ `4:Nyan Split Analyzer` $\rightarrow$ `5:Classic 4-Line Nyan`).<br>• **In Wi-Fi / BLE Radar Mode:** Triggers an immediate fresh scan.<br>• **In LoRa Sniffer Mode:** Resets the received packet counter (`sniffPktCount = 0`). |
| **`PRG` Triple-Click** | `3 taps (< 0.32 s gap)` | **Cycle LED & Stealth Profile:** Cycles `GPIO 35` PWM White LED through:<br>1. `SWEEP STROBE` (flashes during sweep)<br>2. `RSSI GEIGER` (brightness tracks live SNR above noise floor)<br>3. `MORSE: <beacon text>` (set `MORSE_BEACON_TEXT` in `local_config.h`, default `CQ CQ`) (continuous 15 WPM ITU Morse code)<br>4. `SMOOTH BREATHE` (gamma-corrected breathing wave)<br>5. `STEALTH MODE` (LED 0% off + OLED dimmed to minimum contrast `10/255`) |
| **`PRG` Quadruple-Click** | `4 taps (< 0.32 s gap)` | **Cycle Nyan Cat Theme (`NYAN 0..5`):** Cycles through all 5 Nyan Cat ASCII/pixel OLED graphics modes (`1:PEAK_SURFER` $\rightarrow$ `2:RAINBOW_BAR` $\rightarrow$ `3:REACTIVE_HUD` $\rightarrow$ `4:CLASSIC_ASCII` $\rightarrow$ `5:SPLIT_ANALYZER` $\rightarrow$ `0:OFF`). |
| **`PRG` Long Press** | `Hold 1.0 – 2.9 s, then release` | **Cycle Operating Mode:** Displays `"RELEASE: SWITCH MODE"` on the OLED progress bar and cycles:<br>`Sub-GHz Sweep` $\rightarrow$ `LoRa Packet Sniffer` $\rightarrow$ `2.4 GHz Wi-Fi Radar` $\rightarrow$ `Passive BLE Radar` $\rightarrow$ `Sub-GHz Sweep`. |
| **`PRG` Extra-Long Hold** | `Hold >= 3.0 s` | **Graceful Hardware Shutdown / Sleep:** Fills the OLED hold progress bar to 100% and calls `parkAndSleepDevice()` (puts SX1262 in sleep, turns off Wi-Fi/BLE/LED, and cuts `Vext` OLED power). Tap `PRG` once to wake back up. |
| **`RST` Single Tap** | `1 tap` | **Instant Reboot & Clear Peak-Hold:** Hardware-resets the ESP32-S3 back to default Sweep Mode (Preset `0`) with fresh Peak-Hold traces. |
| **`RST` Double-Tap** | `2 taps within 1.5 s` | **Boot Directly into Stealth Mode:** Detected via `RTC_NOINIT_ATTR` (`0xCAFEBEEF`); boots with `GPIO 35` LED disabled (`0%`), OLED dimmed to minimum contrast, and `"STEALTH MODE (2x RST)"` confirmation banner. |

### 4.2 On-Device Band Presets (`PRG` Single Tap or `PRESET <0-5>`)
Presets `0–3` adapt automatically to the `RF_REGION_*` macro selected in `spectrum_scanner/src/local_config.h` (default `RF_REGION_NONE` when unconfigured):
| Preset Index | Default (`RF_REGION_NONE`) | Frequency Span | Step Size | Samples / Bin | Primary Target |
| :---: | :--- | :--- | :--- | :---: | :--- |
| **`0`** *(Default)* | `ISM 902-928M` *(or regional ISM)* | `902.000 – 928.000 MHz` | `200.0 kHz` | `25` | Region 2 / 915 MHz ISM band |
| **`1`** | `SRD 863-870M` *(or regional fine)* | `863.000 – 870.000 MHz` | `50.0 kHz` | `25` | Region 1 / 868 MHz SRD band |
| **`2`** | `LPD/ISM 433-435M` | `433.000 – 435.000 MHz` | `15.0 kHz` | `25` | 433.92 MHz keyfobs, garage remotes, weather sensors |
| **`3`** | `UHF 450-480M` *(or regional UHF)* | `450.000 – 480.000 MHz` | `150.0 kHz` | `20` | Regional UHF Land Mobile / CB channels |
| **`4`** | `Cell DL 750-960M` | `750.000 – 960.000 MHz` | `500.0 kHz` | `15` | 700/800/850/900 MHz LTE/5G cellular downlinks |
| **`5`** | `Full Span 150-960M` | `150.000 – 960.000 MHz` | `1600.0 kHz` | `10` | Wideband hardware panorama across VHF & UHF |

### 4.3 OLED Spectrum Display Views (`PRG` Double-Click or `VIEW <0-5>`) & Nyan Cat Themes (`PRG` 4x Click or `NYAN <0-5>`)
1. **`0` — `BAR_GRAPH` *(Default)*:** 128-column real-time vertical RSSI bar chart (`-130` to `-50 dBm`) with floating single-pixel peak-hold markers and the **Nyan Peak Surfer (`~=[=^.^=]`)** riding on top of the strongest active RF signal peak.
2. **`1` — `WATERFALL`:** 128×48 scrolling 1-bit time-frequency waterfall (`48` historical sweeps scrolling downward; illuminates bins exceeding `noise_floor + 6 dB`) with the **Reactive Nyan HUD (`~=[- _ -]:3` / `~=[,,_,,]:3` / `~=[0_0!]:3`)** in the top status bar.
3. **`2` — `TOP_PEAKS`:** Live digital table listing the **Top-4 separated signal peaks** (`Freq MHz`, `Peak dBm`, `Hold dBm`, and `+SNR dB` above floor) with the **Reactive Nyan HUD** header.
4. **`3` — `FOX_HUNT`:** Large-font (`16 pt`) Peak Frequency + RSSI dBm readout paired with the **Nyan RSSI Rainbow Bar** (`~ ~ ~ [=^.^=]*` whose rainbow wave length scales dynamically with live RSSI for transmitter hunting).
5. **`4` — `NYAN_SPLIT`:** Split-screen Nyan Spectrum Analyzer—waving 3-stripe rainbow trail + ASCII Pop-Tart Nyan Cat (`[::]/\_/\`) on the top half, and a 128-bin live RF spectrum bar graph + peak-hold on the bottom half.
6. **`5` — `NYAN_CLASSIC`:** Full-screen 4-line classic animated ASCII Nyan Cat with scrolling starfield (`*` / `+`) and live Peak Frequency / dBm / SNR telemetry header (also automatically displayed on the **LoRa Sniffer Waiting Screen**).
   *(Note: Quadruple-clicking `PRG` or running `python3 rf_scanner.py nyan off` toggles all Nyan graphics off for a pure scientific display.)*

### 4.4 Serial Command Reference (Human & LLM Agent Protocol)
| Serial Command | Description | JSON Response `type` |
| :--- | :--- | :--- |
| `STATUS` | Returns firmware version (`1.5.0`), mode, view, nyan_mode, preset, stealth flag, sweep range, and TX limits | `status` |
| `MODE <SWEEP\|SNIFF\|WIFI\|BLE\|PAUSE>` | Switches active operating mode (`SWEEP`, `SNIFF`, standalone `WIFI` radar, standalone `BLE` radar, or `PAUSE`) | `mode_change` / `ack` |
| `PRESET <0-5>` | Activates one of the 6 built-in Sub-GHz band presets (`0..5`) and resets peak-hold | `preset_change` |
| `VIEW <0-5>` | Switches live OLED spectrum view (`0`=Bar, `1`=Waterfall, `2`=Peaks, `3`=Fox-Hunt, `4`=Nyan Split, `5`=Nyan Classic) | `ack` |
| `NYAN <0-5\|OFF>` | Switches Nyan Cat theme (`0`/`OFF`, `1`=Peak Surfer, `2`=Rainbow Bar, `3`=Reactive HUD, `4`=Classic ASCII, `5`=Split) | `ack` |
| `PAUSE` | Pauses autonomous sweeping so host scripts can issue targeted commands cleanly | `ack` |
| `RESUME` / `WAKE` | Wakes the OLED + SX1262 from sleep/pause and resumes continuous sweeping | `ack` |
| `SHUTDOWN` / `SLEEP` | Parks SX1262 in hardware sleep, disables Wi-Fi/BLE, powers off `Vext` OLED rail | `ack` |
| `SINGLE` | Executes one full FSK RSSI sweep across the configured range and outputs JSON | `sweep` |
| `RESET_HOLD` | Clears the peak-hold trace array (`binHoldDbm`) and waterfall buffer | `ack` |
| `RANGE <f1> <f2> <step_khz> [samples]` | Sets sweep start MHz (`150–960`), stop MHz (`150–960`), step kHz, and RSSI samples/bin | `ack` |
| `CAD <f1> <f2> <step_khz>` | Runs hardware LoRa Channel Activity Detection across `SF7–SF12` (`BW 250 kHz`) | `cad_hit`, `cad_scan_done` |
| `SNIFF <freq> <bw_khz> <sf> [sync_hex]` | Enters continuous promiscuous LoRa packet sniffer (`sync_hex`: `2B`=Meshtastic, `34`=LoRaWAN) | `ack`, then `lora_pkt` |
| `WIFI` | Performs a 2.4 GHz Wi-Fi Access Point survey across Channels 1–14 | `wifi_scan` |
| `WIFIDEEP [ch] [duration_ms]` | **100% Passive** 802.11 promiscuous capture on `ch` (`1–14`) for `duration_ms` (`500–30000`) | `wifideep_bss`, `wifideep_pkt`, `wifideep_done` |
| `BLE [duration_s]` | **100% Passive** Bluetooth 5.0 LE advertisement scan (`setActiveScan(false)`) for `1–30 s` | `ble_dev`, `ble_scan_done` |
| `BLESCAN [duration_s] [active_0_1]` | Passive (`0`) or Active (`1`, transmits `SCAN_REQ` to elicit `SCAN_RSP`) BLE scan with raw LTV AD+ScanRsp payload capture & RSSI stats | `ble_scan_start`, `ble_dev`, `ble_scan_done` |
| `BLEENUM <mac> [addr_type] [notify_ms]` | **Active BLE GATT Client** (`ATT MTU 517`): connects (`-1`=auto Public/Random, `0`=Public, `1`=Random), walks all Primary Services, Characteristics, and Descriptors, reads live values, and subscribes to notifications for `notify_ms` | `ble_enum_connected`, `ble_enum_service`, `ble_enum_char`, `ble_enum_desc`, `ble_enum_notify`, `ble_enum_done` |
| `LED <mode> [args]` | Controls `GPIO 35` PWM White LED (`OFF`, `ON [0-255]`, `BLINK <on_ms> <off_ms> [0-255]`, `BREATHE [period_ms] [0-255]`, `RSSI`, `SWEEP`) | `ack` |
| `MORSE <wpm> <rep_0_1> <text>` | Non-blocking ITU Morse code sequencer (`3–50 WPM`) with live OLED `CW[char .-]` indicator | `ack` |
| `HELP` | Lists all supported serial commands | `help` |

---

## 5. Script Usage Guide (For Human Operators & LLM Agents)

All host scripts live in `.` and log discoveries automatically. When operated by an **LLM Agent**, pass `--json` (where supported) or read the generated `.json` / `.jsonl` artifacts directly to avoid parsing ASCII tables.

### 5.1 [rf_scanner.py](rf_scanner.py) — Primary Spectrum, View, Nyan, Preset, LED & LoRa CLI
```bash
# 1. Query scanner status (JSON output)
python3 rf_scanner.py status

# 2. Sweep the configured regional ISM band (or presets: ism, ism-fine, anz, anz-fine, us915, eu868, ism433, wide)
python3 rf_scanner.py sweep ism --passes 6 --samples 40

# 2a. Save a baseline spectrum and diff later sweeps to flag new/changed emitters (>= +4.0 dB)
python3 rf_scanner.py sweep ism --passes 6 --save-baseline quiet_room
python3 rf_scanner.py sweep ism --passes 6 --diff quiet_room --threshold 4.0

# 2b. Live ANSI color-coded scrolling terminal waterfall + spectrum bar graph (Ctrl+C to exit)
python3 rf_scanner.py live
python3 rf_scanner.py waterfall ism-fine --view both

# 3. Sweep any custom Sub-GHz frequency range (150.0 to 960.0 MHz)
python3 rf_scanner.py sweep custom --start 433.0 --stop 435.0 --step 12.5 --passes 4

# 4. Switch on-device OLED Spectrum View (bar, waterfall, peaks, foxhunt, nyan_split, nyan_classic) or Band Preset (0-5)
python3 rf_scanner.py view waterfall
python3 rf_scanner.py view foxhunt
python3 rf_scanner.py view nyan_split
python3 rf_scanner.py preset 1

# 5. Control Nyan Cat OLED graphics modes (1=surfer, 2=rainbow, 3=hud, 4=classic, 5=split, tour, or off)
python3 rf_scanner.py nyan tour --dwell 4
python3 rf_scanner.py nyan surfer
python3 rf_scanner.py nyan off

# 6. Run a 2.4 GHz Wi-Fi Access Point survey (Channels 1-14)
python3 rf_scanner.py wifi

# 7. Run an Active (SCAN_REQ + SCAN_RSP) or Passive BLE 2.4 GHz scan with full LTV AD dissection
python3 rf_scanner.py ble --duration 8
python3 rf_scanner.py ble --duration 8 --passive
python3 rf_scanner.py ble --duration 8 --enum-all

# 8. Active BLE GATT Client Connection & Deep Enumeration (Services -> Characteristics -> Descriptors -> Live Notifications)
python3 rf_scanner.py ble-enum all --scan-time 6 --notify-ms 2500
python3 rf_scanner.py ble-enum AA:BB:CC:DD:EE:01 --addr-type 0 --notify-ms 3000
python3 rf_scanner.py ble-enum AA:BB:CC:DD:EE:02 --addr-type 1 --notify-ms 3000

# 9. Sniff raw LoRa packets (defaults to active region's primary Meshtastic channel, or specify --freq)
python3 rf_scanner.py sniff --freq 869.525 --bw 250.0 --sf 11 --sync 2B --duration 30

# 10. Run a multi-band Sub-GHz + 2.4 GHz Wi-Fi + BLE survey (append --json for LLM consumption)
python3 rf_scanner.py full-survey --json

# 11. Control the onboard GPIO35 White LED (PWM dimming, strobe, breathing, RSSI meter, or ITU Morse code)
python3 rf_scanner.py led breathe --period-ms 2000 --brightness 255
python3 rf_scanner.py led blink --on-ms 80 --off-ms 80 --brightness 200
python3 rf_scanner.py led rssi
python3 rf_scanner.py morse "SOS" --wpm 15
```
*Appends every survey to [spectrum_surveys.jsonl](spectrum_surveys.jsonl).*

### 5.2 [deep_rf_survey.py](deep_rf_survey.py) — Full-Hardware `150–960 MHz` + `2.4 GHz` Survey Engine
Scans 2,907 frequency bins across 9 sub-bands from `150.0 MHz` to `960.0 MHz` (VHF High, UHF Lower, 433 MHz LPD, UHF Land Mobile, UHF DVB-T TV, 700/850 MHz Cellular, 902–915 MHz & 915–928 MHz ISM at `25 kHz` resolution, 900 MHz Cellular), runs a LoRa CAD matrix scan, and executes a 3-pass 2.4 GHz Wi-Fi sweep:
```bash
python3 deep_rf_survey.py
```
*Writes complete structured telemetry to [full_rf_survey_data.json](full_rf_survey_data.json) (analyzed in [RF_SPECTRUM_ANALYSIS_REPORT.md](RF_SPECTRUM_ANALYSIS_REPORT.md)).*

### 5.3 [iot_ap_enumerator.py](iot_ap_enumerator.py) — Passive 802.11 Frame, IE & BLE Dissector
Performs 100% passive promiscuous 802.11 capture (`WIFIDEEP`) and passive BLE capture (`BLE`) to dissect raw 802.11 Beacon and Probe Response Information Elements (IEs), compute 64-bit hardware TSF uptimes and exact boot timestamps, calculate crystal oscillator clock drift in ppm, decrypt Tuya v3.5 (`0x00006699`) UDP Port `6667` AES-128-GCM discovery broadcasts, and correlate companion BLE advertisements:
```bash
python3 iot_ap_enumerator.py
```
*Writes full packet/IE dissections to [iot_ap_deep_enumeration.json](iot_ap_deep_enumeration.json) (analyzed in [IOT_AP_DEEP_ENUMERATION_REPORT.md](IOT_AP_DEEP_ENUMERATION_REPORT.md)).*

### 5.4 [mesh_tool.py](mesh_tool.py) — Meshtastic Watcher Daemon & CLI *(When Running Meshtastic Firmware)*
When the original Meshtastic firmware is restored via [backup/restore_meshtastic.sh](backup/restore_meshtastic.sh), use [mesh_tool.py](mesh_tool.py) to monitor and interact with the mesh without resetting the radio:
```bash
# Start background watcher daemon (opens /dev/ttyUSB0 with HUPCL cleared and binds mesh_daemon.sock)
python3 mesh_tool.py daemon --bg

# View live node table, send messages, or flush stale nodes unseen for >N hours
python3 mesh_tool.py nodes
python3 mesh_tool.py send "Testing from Heltec V3"
python3 mesh_tool.py flush --hours 12 --dry-run
python3 mesh_tool.py stop
```

---

## 6. Graceful Shutdown & Cold-Start Bring-Up Procedure

### 6.1 Graceful Shutdown (Before Unplugging or Storing the Radio)
To park the radio hardware cleanly so no serial processes hang, the OLED does not suffer burn-in, and the SX1262 RF switch is placed in low-power sleep before disconnecting USB:

1. **Ensure no background daemons or survey scripts are holding `/dev/ttyUSB0`:**
   ```bash
   fuser /dev/ttyUSB0
   ```
   *(If `mesh_tool.py` daemon is running, stop it cleanly with `python3 mesh_tool.py stop`.)*

2. **Issue the Graceful Hardware Shutdown command (via CLI or by holding `PRG` for `>= 3.0 s`):**
   ```bash
   python3 rf_scanner.py shutdown
   ```
   **What this does on the Heltec V3:**
   - Halts active frequency sweeping or packet sniffing (`MODE_PAUSED`).
   - Powers down the ESP32-S3 Wi-Fi and BLE basebands (`WiFi.mode(WIFI_OFF)`).
   - Places the Semtech **SX1262** transceiver into ultra-low-power **Sleep Mode** (`radio.sleep()`) and de-energizes the DIO2 RF switch.
   - Displays `"RADIO PARKED / SLEEP - Safe to unplug USB"` on the OLED for 500 ms, then turns off the SSD1306 controller and cuts the **`Vext` (`GPIO 36` HIGH)** power rail to the OLED and status LED.
   - Returns `{"type": "ack", "cmd": "SHUTDOWN", "status": "parked_low_power", "safe_to_unplug": true}`.

3. **Unplug USB (Optional):**
   The Heltec V3 is now completely parked and safe to unplug from USB (or leave connected in zero-emission low-power standby).

---

### 6.2 Bringing the Radio Back Up for a Future Survey
When reconnecting the Heltec V3 at a later time:

1. **Attach the Sub-GHz Antenna First:**
   Always verify the IPEX/U.FL-to-SMA pigtail and Sub-GHz whip antenna are securely connected **before** plugging in the USB-C cable.
2. **Connect USB-C to the Host Computer:**
   Plug the Heltec V3 into a data-capable USB port and verify `/dev/ttyUSB0` appears:
   ```bash
   ls -l /dev/ttyUSB0
   ```
3. **Wake or Verify the Scanner:**
   - If the radio was freshly plugged in, it automatically boots into live OLED spectrum sweep mode (Preset `0`).
   - If the radio was left plugged in after `rf_scanner.py shutdown` (or a 3-second `PRG` hold), either **tap the physical `PRG` button once** or run:
     ```bash
     python3 rf_scanner.py wake
     ```
   - Verify health and configuration at any time with:
     ```bash
     python3 rf_scanner.py status
     ```
4. **Start Surveying:**
   Run [rf_scanner.py](rf_scanner.py), [deep_rf_survey.py](deep_rf_survey.py), or [iot_ap_enumerator.py](iot_ap_enumerator.py) as documented in Section 5.

---

## 7. Project File Manifest

| File / Directory | Purpose |
| :--- | :--- |
| [README.md](README.md) | Quickstart, flashing, button gestures, operation, script usage, and shutdown/bring-up guide |
| [PROJECT_DOCUMENTATION.md](PROJECT_DOCUMENTATION.md) | Hardware architecture, flash partition table, and engineering notes |
| [RF_SPECTRUM_ANALYSIS_REPORT.md](RF_SPECTRUM_ANALYSIS_REPORT.md) | *(local only, gitignored)* Full `150–960 MHz` + `2.4 GHz` site RF spectrum analysis report |
| [IOT_AP_DEEP_ENUMERATION_REPORT.md](IOT_AP_DEEP_ENUMERATION_REPORT.md) | *(local only, gitignored)* Deep passive 802.11 + BLE dissection report for surveyed target devices |
| [discovery_log.txt](discovery_log.txt) | Chronological master log of all hardware, mesh, and RF discoveries |
| [spectrum_scanner/src/main.cpp](spectrum_scanner/src/main.cpp) | Custom C++ firmware (`v1.5.0`) for ESP32-S3 + SX1262 (`SafeSX1262` TX lock, PWM LED/Morse, Multi-Gesture UI, Nyan Cat HUD, Active BLE Scan + GATT Client Enumerator) |
| [spectrum_scanner/platformio.ini](spectrum_scanner/platformio.ini) | PlatformIO build configuration (`heltec_wifi_lora_32_V3`, `default_8MB.csv`) |
| [rf_scanner.py](rf_scanner.py) | Host CLI for sweeps, LoRa sniffing, Wi-Fi scans, `ble` AD dissection, `ble-enum` GATT tree enumeration, `view`, `nyan`, `preset`, `led`, `morse`, `status`, `shutdown`, and `wake` |
| [deep_rf_survey.py](deep_rf_survey.py) | Automated 9-band (`150–960 MHz`) + LoRa CAD + 2.4 GHz Wi-Fi survey engine |
| [iot_ap_enumerator.py](iot_ap_enumerator.py) | Passive 802.11 frame/IE dissector, Tuya v3.5 UDP `6667` decrypter, and BLE scanner |
| [rf_safety.py](rf_safety.py) | Host-side regional TX safety validator & regulatory band profile loader (TX blocked when `UNSET`; RX unrestricted) |
| [mesh_tool.py](mesh_tool.py) | Meshtastic zero-reset background daemon, message watcher, and stale node cache flusher |
| [backup/](backup) | Full 8 MB flash dump, sliced partitions, `SHA256SUMS.txt`, and `restore_meshtastic.sh` |
| [full_rf_survey_data.json](full_rf_survey_data.json) | Raw 2,907-bin Sub-GHz + CAD + Wi-Fi dataset |
| [iot_ap_deep_enumeration.json](iot_ap_deep_enumeration.json) | Raw passive 802.11 Beacon/ProbeResp/Data frames, decrypted JSON, and BLE captures |
