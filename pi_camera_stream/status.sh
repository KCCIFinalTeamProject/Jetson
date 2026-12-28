#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONF_FILE="$SCRIPT_DIR/mjpeg.conf"
# shellcheck source=/home/jetson/Jetson/pi_camera_stream/mjpeg.conf
source "$CONF_FILE"

PORT="${PORT:-8081}"

describe_cam() {
  local dev="$1"
  if [[ -n "$dev" && -e "$dev" ]]; then
    local real_dev base_dev dev_name
    real_dev=$(readlink -f "$dev")
    base_dev=$(basename "$real_dev")
    dev_name=$(cat "/sys/class/video4linux/${base_dev}/name" 2>/dev/null || echo "V4L2")
    echo "DETECTED (${real_dev} - ${dev_name})"
  else
    echo "NOT DETECTED (${dev:-unset})"
  fi
}

FRONT_REAL=$(readlink -f "${FRONT_CAM_DEVICE:-}" 2>/dev/null || true)
REAR_REAL=$(readlink -f "${REAR_CAM_DEVICE:-}" 2>/dev/null || true)

OTHER_LIST=()
shopt -s nullglob
for name_file in /sys/class/video4linux/video*/name; do
  dev_node="/dev/$(basename "$(dirname "$name_file")")"
  if [[ "$dev_node" == "$FRONT_REAL" || "$dev_node" == "$REAR_REAL" ]]; then
    continue
  fi
  dev_name=$(<"$name_file")
  OTHER_LIST+=("${dev_node} (${dev_name})")
done
shopt -u nullglob

BOOT_STATUS=$(systemctl is-enabled mjpeg-stream.service 2>/dev/null || true)
RUN_STATUS=$(systemctl is-active mjpeg-stream.service 2>/dev/null || true)
LAN_IP=$(hostname -I 2>/dev/null | awk '{print $1}')
[[ -z "$LAN_IP" ]] && LAN_IP="127.0.0.1"

echo "=== Dual Low-Latency MJPEG Streaming Status (nvjpegenc) ==="
echo "Stream Profile : ${WIDTH}x${HEIGHT}@${FPS}fps, quality=${QUALITY}"
echo "Front Cam Dev  : $(describe_cam "${FRONT_CAM_DEVICE:-}")"
echo "Rear Cam Dev   : $(describe_cam "${REAR_CAM_DEVICE:-}")"
if [[ ${#OTHER_LIST[@]} -gt 0 ]]; then
  echo "Other Video    : $(IFS=', '; echo "${OTHER_LIST[*]}")"
fi
echo "Boot Autoboot  : ${BOOT_STATUS:-unknown}"
echo "Service State  : ${RUN_STATUS:-unknown}"
echo "Config File    : $CONF_FILE"
echo "Front Cam URL  : http://${LAN_IP}:${PORT}/frontCam (snapshot: /frontCam/snapshot.jpg)"
echo "Rear Cam URL   : http://${LAN_IP}:${PORT}/rearCam (snapshot: /rearCam/snapshot.jpg)"
echo "Health JSON    : http://${LAN_IP}:${PORT}/health"

if [[ "$RUN_STATUS" == "active" ]]; then
  echo ""
  echo "Listening Ports:"
  ss -tulpn 2>/dev/null | grep -E ":${PORT}\b" || echo "  (waiting for listener on :${PORT}...)"
fi
