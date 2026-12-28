#!/usr/bin/env bash
set -euo pipefail

IFACE="${1:-can0}"
BITRATE="${2:-500000}"

echo "[setup_can0] Configuring ${IFACE} @ ${BITRATE} bps..."
sudo ip link set "${IFACE}" down 2>/dev/null || true
sudo ip link set "${IFACE}" type can bitrate "${BITRATE}"
sudo ip link set "${IFACE}" up
ip -details -br link show "${IFACE}"
