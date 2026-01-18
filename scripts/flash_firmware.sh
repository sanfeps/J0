#!/bin/bash
set -e

cd "$(dirname "$0")/../firmware"

if ! command -v pio &> /dev/null; then
    echo "PlatformIO not found. Installing..."
    pip install platformio
fi

pio run -t upload

echo "Firmware uploaded successfully"
