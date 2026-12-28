#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/home/jetson/Jetson/pi_camera_stream/mjpeg.conf
source "$SCRIPT_DIR/mjpeg.conf"

PORT="${PORT:-8081}"
BASE_URL="${1:-http://127.0.0.1:${PORT}}"
FRONT_SNAP="/tmp/test_front.jpg"
REAR_SNAP="/tmp/test_rear.jpg"

cleanup() {
  rm -f "$FRONT_SNAP" "$REAR_SNAP"
}
trap cleanup EXIT

echo "=== [1/5] Camera Device Check ==="
for label_dev in "frontCam:${FRONT_CAM_DEVICE:-}" "rearCam:${REAR_CAM_DEVICE:-}"; do
  label="${label_dev%%:*}"
  dev="${label_dev#*:}"
  if [[ -z "$dev" || ! -e "$dev" ]]; then
    echo "ERROR: $label device ($dev) not found." >&2
    exit 1
  fi
  echo "$label -> $(readlink -f "$dev")"
done
v4l2-ctl --list-devices

echo ""
echo "=== [2/5] Systemd Service Status ==="
if ! systemctl is-active --quiet mjpeg-stream.service; then
  echo "ERROR: mjpeg-stream.service is not active." >&2
  systemctl status mjpeg-stream.service --no-pager || true
  exit 1
fi
echo "mjpeg-stream.service: active"

echo ""
echo "=== [3/5] Health & Snapshots Check ==="
curl -fsS "${BASE_URL}/health"
echo ""

for cam_snap in "frontCam:$FRONT_SNAP" "rearCam:$REAR_SNAP"; do
  cam="${cam_snap%%:*}"
  snap="${cam_snap#*:}"
  curl -fsS "${BASE_URL}/${cam}/snapshot.jpg" -o "$snap"
  SNAP_INFO=$(ffprobe -v error -show_entries stream=codec_name,width,height -of default=noprint_wrappers=1 "$snap")
  CODEC=$(echo "$SNAP_INFO" | awk -F= '/^codec_name=/{print $2; exit}')
  SWIDTH=$(echo "$SNAP_INFO" | awk -F= '/^width=/{print $2; exit}')
  SHEIGHT=$(echo "$SNAP_INFO" | awk -F= '/^height=/{print $2; exit}')
  if [[ "$CODEC" != "mjpeg" || "$SWIDTH" != "$WIDTH" || "$SHEIGHT" != "$HEIGHT" ]]; then
    echo "ERROR: $cam expected mjpeg ${WIDTH}x${HEIGHT}, got ${CODEC} ${SWIDTH}x${SHEIGHT}" >&2
    exit 1
  fi
  echo "$cam snapshot OK: ${CODEC} ${SWIDTH}x${SHEIGHT}"
done

echo ""
echo "=== [4/5] Concurrent /frontCam & /rearCam 3-Second FPS Check ==="
python3 - "$BASE_URL" <<'PY'
import concurrent.futures
import sys
import time
import urllib.request

base_url = sys.argv[1].rstrip("/")
SOI = b"\xff\xd8"
EOI = b"\xff\xd9"

def measure_stream(cam_name: str):
    url = f"{base_url}/{cam_name}"
    buf = bytearray()
    frames = 0
    bytes_read = 0
    t0 = time.monotonic()
    with urllib.request.urlopen(url, timeout=6) as resp:
        while True:
            chunk = resp.read(32768)
            if not chunk:
                break
            bytes_read += len(chunk)
            buf.extend(chunk)
            while True:
                start = buf.find(SOI)
                if start == -1:
                    if len(buf) > 1:
                        del buf[:-1]
                    break
                end = buf.find(EOI, start + 2)
                if end == -1:
                    if start > 0:
                        del buf[:start]
                    break
                frames += 1
                del buf[:end + 2]
            if time.monotonic() - t0 >= 3.0 and frames >= 10:
                break
    elapsed = time.monotonic() - t0
    fps = frames / elapsed if elapsed > 0 else 0.0
    mbps = (bytes_read * 8) / (elapsed * 1_000_000) if elapsed > 0 else 0.0
    return cam_name, frames, elapsed, fps, mbps

with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
    results = list(pool.map(measure_stream, ["frontCam", "rearCam"]))

for cam_name, frames, elapsed, fps, mbps in results:
    print(f"{cam_name}: {frames} frames in {elapsed:.2f}s => {fps:.2f} fps ({mbps:.2f} Mbps)")
    if fps < 10.0:
        raise SystemExit(f"ERROR: {cam_name} FPS too low ({fps:.2f} fps)")
PY

echo ""
echo "=== [5/5] Resource Usage Check ==="
CPU_TOTAL=$(top -bn2 -d1 | awk '/^%Cpu/{idle=$8} END{printf "%.1f", 100 - idle}')
echo "Total CPU Usage: ${CPU_TOTAL}%"
ps -eo pid,comm,%cpu,%mem,rss,args --sort=-%cpu | grep -E 'PID|mjpeg_server' | grep -v grep || true
free -h

echo ""
echo "ALL VERIFICATION CHECKS PASSED."
