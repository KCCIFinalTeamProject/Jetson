#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BRIDGE_SCRIPT="${SCRIPT_DIR}/bridge.py"
PID_FILE="${SCRIPT_DIR}/servo_bridge.pid"

PIDS=""
if [[ -f "${PID_FILE}" ]]; then
    pid="$(cat "${PID_FILE}" 2>/dev/null || true)"
    if [[ -n "${pid}" ]] && kill -0 "${pid}" 2>/dev/null; then
        PIDS="${pid}"
    fi
fi

if [[ -z "${PIDS}" ]]; then
    PIDS="$(pgrep -f "python3.*(${BRIDGE_SCRIPT}|bridge\.py)" || true)"
fi

if [[ -z "${PIDS}" ]]; then
    echo "[INFO] servo_bridge is not running."
    rm -f "${PID_FILE}"
    exit 0
fi

for pid in ${PIDS}; do
    echo "[INFO] Sending SIGTERM to servo_bridge (PID=${pid})..."
    kill -TERM "${pid}" 2>/dev/null || true
done

# Wait briefly for graceful shutdown (safe UART hold frame transmission)
for _ in $(seq 1 20); do
    alive=0
    for pid in ${PIDS}; do
        if kill -0 "${pid}" 2>/dev/null; then
            alive=1
        fi
    done
    if [[ "${alive}" -eq 0 ]]; then
        break
    fi
    sleep 0.1
done

for pid in ${PIDS}; do
    if kill -0 "${pid}" 2>/dev/null; then
        echo "[WARN] Force killing PID=${pid}..."
        kill -KILL "${pid}" 2>/dev/null || true
    fi
done

rm -f "${PID_FILE}"
echo "[OK] servo_bridge stopped."
