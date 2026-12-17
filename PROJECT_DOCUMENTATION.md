# Heltec WiFi LoRa 32 V3 — RF Exploration, Mesh Tooling & Raw Spectrum Scanner

## 1. Hardware & Device Summary

| Component | Specification |
|---|---|
| **Board** | Heltec WiFi LoRa 32 V3 (`HELTEC_V3`, `hw_model=43`) |
| **USB-UART Bridge** | Silicon Labs CP2102 (`10c4:ea60`, `/dev/ttyUSB0`) |
| **MCU / SoC** | Espressif ESP32-S3 (QFN56), Dual-Core Xtensa LX7 @ 240 MHz + LP Core, 40 MHz XTAL |
| **SPI Flash** | 8 MB Quad-SPI Flash, 3.3V |
| **Factory MAC** | *(unique per board — read with `esptool.py flash_id`; not recorded in repo)* |
| **Sub-GHz Transceiver** | Semtech SX1262 (`150 MHz – 960 MHz` synth, matched for `863–928 MHz`, LoRa + (G)FSK) |
| **2.4 GHz Radio** | ESP32-S3 integrated 802.11b/g/n Wi-Fi + Bluetooth 5 (BLE) |
| **Display** | 0.96" 128x64 I2C OLED (`SSD1306` at address `0x3C`) |

### Verified GPIO Pinout (Heltec V3)
- **SX1262 LoRa SPI Bus:**
  - `SCK = GPIO 9`, `MISO = GPIO 11`, `MOSI = GPIO 10`, `NSS (CS) = GPIO 8`
  - `RST = GPIO 12`, `BUSY = GPIO 13`, `DIO1 (IRQ) = GPIO 14`
  - `DIO2` = RF Switch control (`setDio2AsRfSwitch(true)`)
  - `DIO3` = 1.80 V TCXO reference voltage
- **SSD1306 128x64 OLED Display:**
  - `Vext Power Control = GPIO 36` (**Active LOW** — pull `LOW` to power display)
  - `OLED_RST = GPIO 21`, `OLED_SDA = GPIO 17`, `OLED_SCL = GPIO 18`
- **Board Controls & Sensors:**
  - `PRG / USR Button = GPIO 0`
  - `White Status LED = GPIO 35`
  - `Battery Voltage ADC = GPIO 1` (ADC1_CH0)

---

## 2. Full 8MB Flash Backup & Restore Guide

Before flashing custom spectrum scanner firmware, a complete bit-for-bit backup of the 8 MB flash and individual partitions was captured from the original **Meshtastic** installation.

### Partition Layout (`8 MB` Flash)
| Partition Name | Flash Offset | Size | Backup File | Description |
|---|---|---|---|---|
| `bootloader` | `0x000000` | `32 KB` (`0x008000`) | `backup/bootloader_0x000000.bin` | ESP32-S3 2nd stage bootloader |
| `partition_table` | `0x008000` | `4 KB` (`0x001000`) | `backup/partition_table_0x008000.bin` | ESP-IDF partition table |
| `nvs` | `0x009000` | `20 KB` (`0x005000`) | `backup/nvs_0x009000.bin` | Non-Volatile Storage (calibration/prefs) |
| `otadata` | `0x00e000` | `8 KB` (`0x002000`) | `backup/otadata_0x00e000.bin` | Active OTA slot selector |
| `app0` | `0x010000` | `3264 KB` (`0x330000`) | `backup/app0_meshtastic_0x010000.bin` | Stock Meshtastic firmware |
| `app1` | `0x340000` | `3264 KB` (`0x330000`) | `backup/app1_ota_0x340000.bin` | MeshtasticOTA `1.0.1` recovery app |
| `spiffs` | `0x670000` | `1536 KB` (`0x180000`) | `backup/spiffs_littlefs_0x670000.bin` | LittleFS (`/prefs/*.proto` identity, keys, NodeDB) |
| `coredump` | `0x7f0000` | `64 KB` (`0x010000`) | `backup/coredump_0x7f0000.bin` | Crash core dump partition |
| **Full 8MB Image** | `0x000000` | `8192 KB` (`0x800000`) | `backup/heltec_v3_full_8MB_backup.bin` | Complete 8,388,608-byte flash image |

> [!NOTE]
> PlatformIO only overwrites `bootloader`, `partition_table`, `otadata`, and `app0` (`0x000000`–`0x340000`). The `spiffs` partition at `0x670000` (containing your Meshtastic Curve25519 keys, channels, and NodeDB) remains untouched on flash AND is backed up in `backup/spiffs_littlefs_0x670000.bin` and `backup/heltec_v3_full_8MB_backup.bin`.

### How to Restore Original Meshtastic Firmware
```bash
# Fast restore (~25 seconds — verifies SHA256SUMS.txt and restores bootloader, partitions, NVS, otadata, and app0):
backup/restore_meshtastic.sh

# Full 8MB bit-for-bit restore (~90 seconds):
backup/restore_meshtastic.sh /dev/ttyUSB0 full
```

---

## 3. Raw Spectrum Scanner & Multi-Band RF Survey System

### Firmware Architecture (`spectrum_scanner/src/main.cpp`)
Built with PlatformIO (`espressif32 @ 6.9.0`, `RadioLib`, `ESP8266 and ESP32 OLED driver for SSD1306 displays`):
1. **High-Speed FSK Direct-RX RSSI Sweeper (`MODE_SWEEP`):**
   - Places the SX1262 into continuous FSK direct receiver mode (`rxBw = 117.3 kHz`, `RxBoostedGain = true`, `DIO2 RF Switch = true`).
   - Steps across any frequency range (`150.0 MHz` to `960.0 MHz`), locks the PLL (`180 µs`), and samples instantaneous RSSI (`radio.getRSSI(false)` / opcode `0x15`) `N` times per frequency bin.
   - Tracks **Average RSSI**, **Peak RSSI**, and **Max-Hold RSSI** per bin.
   - Renders a live 128x64 bar-graph + peak-hold spectrum analyzer on the onboard OLED display.
   - Streams structured JSON sweep frames over `/dev/ttyUSB0` at `115200` baud.
2. **LoRa Channel Activity Detection (CAD) Matrix (`CAD` command):**
   - Sweeps across frequencies and Spreading Factors (`SF7`–`SF12`) using SX1262 hardware CAD (`radio.scanChannel()`) to detect LoRa preambles regardless of encryption key.
3. **Promiscuous Raw LoRa Packet Sniffer (`MODE_SNIFF`):**
   - Tunes to any frequency, bandwidth (`125/250/500 kHz`), spreading factor (`SF7–SF12`), and sync word (`0x2B` Meshtastic, `0x34` LoRaWAN, `0x12` Private/MeshCore/Reticulum) and dumps raw captured frames in hex along with `RSSI`, `SNR`, and `Frequency Error (Hz)`.
4. **2.4 GHz Wi-Fi Channel 1–14 Survey (`WIFI` command):**
   - Scans 2.4 GHz 802.11 networks (including hidden SSIDs) and returns SSID, BSSID, channel, RSSI, and encryption type.

### Host CLI / LLM Survey Tool (`rf_scanner.py`)
```bash
# 1. Sweep the configured regional ISM band (renders ASCII spectrum plot + top peak table)
./rf_scanner.py sweep ism

# 2. High-resolution step sweep around the regional LoRa sub-band
./rf_scanner.py sweep ism-fine

# 3. Sweep 433 MHz ISM band or 868 MHz band, or custom frequency range
./rf_scanner.py sweep ism433
./rf_scanner.py sweep custom --start 900.0 --stop 930.0 --step 100

# 4. Run a 2.4 GHz Wi-Fi spectrum & AP survey
./rf_scanner.py wifi

# 5. Sniff raw LoRa frames (e.g., Meshtastic 0x2B, LoRaWAN 0x34, or MeshCore/Private 0x12)
./rf_scanner.py sniff --freq 869.525 --bw 250 --sf 11 --sync 2B --duration 15

# 6. Run a full multi-band RF survey (915-928 MHz, 863-870 MHz, 433-435 MHz, and 2.4 GHz Wi-Fi)
./rf_scanner.py full-survey
```
All surveys are automatically logged with timestamps to `spectrum_surveys.jsonl`.

---

## 4. Meshtastic Watcher & Interaction Tool (`mesh_tool.py`)

When running the stock Meshtastic firmware:
```bash
# Start background zero-reset serial watcher daemon
./mesh_tool.py watch

# List active nodes, recent messages, or flush stale nodes older than N hours
./mesh_tool.py nodes
./mesh_tool.py messages
./mesh_tool.py flush 24 --dry-run
./mesh_tool.py flush 24

# Send broadcast message, direct message, traceroute, or NodeInfo probe
./mesh_tool.py send "Hello mesh!"
./mesh_tool.py dm mynode "Testing direct link"
./mesh_tool.py traceroute mynode
./mesh_tool.py discover all
```
