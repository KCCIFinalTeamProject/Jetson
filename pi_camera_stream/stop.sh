#!/usr/bin/env bash
set -euo pipefail

sudo systemctl stop mjpeg-stream.service 2>/dev/null || true
if systemctl is-active --quiet mediamtx.service 2>/dev/null; then
  sudo systemctl stop mediamtx.service
fi

STATE=$(systemctl is-active mjpeg-stream.service 2>/dev/null || true)
echo "mjpeg-stream.service stopped (state: ${STATE:-inactive})"
