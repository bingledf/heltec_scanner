#!/usr/bin/env bash
set -euo pipefail

BACKUP_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PORT="${1:-/dev/ttyUSB0}"
MODE="${2:-fast}"

echo "================================================================"
echo "Restoring Heltec V3 Meshtastic firmware"
echo "Serial Port: ${PORT}"
echo "Mode:        ${MODE} (use 'full' as 2nd arg for full 8MB write)"
echo "================================================================"

cd "${BACKUP_DIR}"
sha256sum -c SHA256SUMS.txt

if [[ "${MODE}" == "full" ]]; then
    esptool --port "${PORT}" --baud 921600 write-flash 0x000000 "${BACKUP_DIR}/heltec_v3_full_8MB_backup.bin"
else
    # Fast restore: writes bootloader, partition table, nvs, otadata, and app0 (leaves app1 and spiffs intact)
    esptool --port "${PORT}" --baud 921600 write-flash \
        0x000000 "${BACKUP_DIR}/bootloader_0x000000.bin" \
        0x008000 "${BACKUP_DIR}/partition_table_0x008000.bin" \
        0x009000 "${BACKUP_DIR}/nvs_0x009000.bin" \
        0x00e000 "${BACKUP_DIR}/otadata_0x00e000.bin" \
        0x010000 "${BACKUP_DIR}/app0_meshtastic_0x010000.bin"
fi

echo "Restore complete!"
