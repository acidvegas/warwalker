#!/bin/bash
# Recompile and reflash the wardrive sketch to the XIAO ESP32-C5.
set -e
CLI=$(command -v arduino-cli || echo ~/bin/arduino-cli)
if [ ! -x "$CLI" ]; then echo "arduino-cli not found in PATH or ~/bin"; exit 1; fi
FQBN=esp32:esp32:XIAO_ESP32C5
SKETCH="$(cd "$(dirname "$0")" && pwd)"

PORT=$(find /dev -maxdepth 1 -name 'cu.usbmodem*' 2>/dev/null | head -1)
if [ -z "$PORT" ]; then echo "No XIAO found. Is it plugged in?"; exit 1; fi

echo "Board on $PORT"
"$CLI" compile --fqbn "$FQBN" "$SKETCH"
"$CLI" upload -p "$PORT" --fqbn "$FQBN" "$SKETCH"
echo "Done."
