#!/usr/bin/env bash
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG_FILE="${SCRIPT_DIR}/servo_bridge.log"

echo "=== Jetson Way A Dual-Joystick Status ==="
echo "[1] Drive (ROS2 remote_cmd_bridge, UDP :9000 / TCP :9001)"
DRIVE_PROCS="$(pgrep -af 'remote_cmd_bridge' || true)"
if [[ -n "${DRIVE_PROCS}" ]]; then
    echo "${DRIVE_PROCS}"
else
    echo "  STOPPED"
fi

echo ""
echo "[2] Servo (Non-ROS2 Jetson/servo_bridge/bridge.py, UDP :5005, /dev/ttyTHS1)"
SERVO_PROCS="$(pgrep -af 'bridge\.py' || true)"
if [[ -n "${SERVO_PROCS}" ]]; then
    echo "${SERVO_PROCS}"
else
    echo "  STOPPED"
fi

echo ""
echo "[3] Active UDP Ports (:9000 Drive, :5005 Servo)"
UDP_OUT="$(ss -ulnp 2>/dev/null | grep -E ':(9000|5005)\b' || true)"
if [[ -n "${UDP_OUT}" ]]; then
    echo "${UDP_OUT}"
else
    echo "  None listening"
fi

echo ""
echo "[4] UART1 Device (/dev/ttyTHS1)"
if [[ -e /dev/ttyTHS1 ]]; then
    ls -l /dev/ttyTHS1
else
    echo "  MISSING"
fi

if [[ -f "${LOG_FILE}" ]]; then
    echo ""
    echo "[5] Recent servo_bridge.log (last 5 lines)"
    tail -n 5 "${LOG_FILE}"
fi
