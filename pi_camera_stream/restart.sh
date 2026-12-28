#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ "${1:-}" == "--argus" ]]; then
  echo "Restarting nvargus-daemon.service..."
  sudo systemctl restart nvargus-daemon.service
  sleep 1
elif [[ -n "${1:-}" ]]; then
  echo "Usage: $0 [--argus]" >&2
  exit 2
fi

if systemctl is-active --quiet mediamtx.service 2>/dev/null; then
  sudo systemctl stop mediamtx.service
fi

sudo systemctl restart mjpeg-stream.service
sleep 2
"$SCRIPT_DIR/status.sh"
