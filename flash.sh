#!/usr/bin/env bash
# Build, upload and open the serial monitor.
# Usage: ./flash.sh [port]   (default: first /dev/cu.usbmodem*)
set -euo pipefail
cd "$(dirname "$0")"
PORT="${1:-$(ls /dev/cu.usbmodem* 2>/dev/null | head -1)}"
FQBN="esp32:esp32:esp32s3:PSRAM=opi,FlashSize=4M,PartitionScheme=huge_app"
[ -f esp32-tracker/secrets.h ] || { echo "Missing esp32-tracker/secrets.h (copy secrets.h.example)"; exit 1; }
arduino-cli compile --fqbn "$FQBN" --build-path build esp32-tracker
arduino-cli upload --fqbn "$FQBN" --input-dir build -p "$PORT" esp32-tracker
arduino-cli monitor -p "$PORT" -c baudrate=115200
