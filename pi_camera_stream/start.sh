#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/home/jetson/Jetson/pi_camera_stream/mjpeg.conf
source "$SCRIPT_DIR/mjpeg.conf"

FORCE=0
if [[ "${1:-}" == "--force" ]]; then
  FORCE=1
elif [[ -n "${1:-}" ]]; then
  echo "Usage: $0 [--force]" >&2
  exit 2
fi

FRONT_OK=0
REAR_OK=0
[[ -n "${FRONT_CAM_DEVICE:-}" && -e "$FRONT_CAM_DEVICE" ]] && FRONT_OK=1
[[ -n "${REAR_CAM_DEVICE:-}" && -e "$REAR_CAM_DEVICE" ]] && REAR_OK=1

if [[ "$FORCE" -eq 0 ]]; then
  if [[ "$FRONT_OK" -eq 0 && "$REAR_OK" -eq 0 ]]; then
    echo "ERROR: frontCam(${FRONT_CAM_DEVICE:-unset})과 rearCam(${REAR_CAM_DEVICE:-unset}) 모두 감지되지 않습니다." >&2
    echo "       USB 카메라 연결 상태를 확인하거나 mjpeg.conf를 수정하세요." >&2
    echo "강제로 시작하려면: $0 --force" >&2
    exit 1
  fi
  if [[ "$FRONT_OK" -eq 0 ]]; then
    echo "WARNING: frontCam(${FRONT_CAM_DEVICE})이 감지되지 않습니다. rearCam만 시작합니다." >&2
  fi
  if [[ "$REAR_OK" -eq 0 ]]; then
    echo "WARNING: rearCam(${REAR_CAM_DEVICE})이 감지되지 않습니다. frontCam만 시작합니다." >&2
  fi
fi

if systemctl is-active --quiet mediamtx.service 2>/dev/null; then
  echo "Stopping conflicting mediamtx.service..."
  sudo systemctl stop mediamtx.service
fi

sudo systemctl start mjpeg-stream.service
sleep 2

if ! systemctl is-active --quiet mjpeg-stream.service; then
  echo "ERROR: mjpeg-stream.service 시작에 실패했습니다. 로그를 확인하세요: cam-stream logs" >&2
  systemctl status mjpeg-stream.service --no-pager -l || true
  exit 1
fi

"$SCRIPT_DIR/status.sh"
