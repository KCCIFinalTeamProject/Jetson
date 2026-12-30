#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BRIDGE_SCRIPT="${SCRIPT_DIR}/bridge.py"
PID_FILE="${SCRIPT_DIR}/servo_bridge.pid"
LOG_FILE="${SCRIPT_DIR}/servo_bridge.log"

find_running_pid() {
    if [[ -f "${PID_FILE}" ]]; then
        local pid
        pid="$(cat "${PID_FILE}" 2>/dev/null || true)"
        if [[ -n "${pid}" ]] && kill -0 "${pid}" 2>/dev/null; then
            echo "${pid}"
            return 0
        fi
    fi
    pgrep -f "python3.*(${BRIDGE_SCRIPT}|bridge\.py)" | head -n 1 || true
}

EXISTING_PID="$(find_running_pid)"
if [[ -n "${EXISTING_PID}" ]]; then
    echo "[INFO] servo_bridge is already running (PID=${EXISTING_PID})."
    echo "${EXISTING_PID}" > "${PID_FILE}"
    exit 0
fi

cd "${SCRIPT_DIR}"
nohup python3 -u "${BRIDGE_SCRIPT}" "$@" </dev/null >> "${LOG_FILE}" 2>&1 &
NEW_PID=$!
echo "${NEW_PID}" > "${PID_FILE}"

sleep 0.4
if kill -0 "${NEW_PID}" 2>/dev/null; then
    echo "[OK] servo_bridge started (PID=${NEW_PID}, log=${LOG_FILE})."
else
    echo "[ERROR] servo_bridge failed to start. Recent log:" >&2
    tail -n 20 "${LOG_FILE}" >&2 || true
    rm -f "${PID_FILE}"
    exit 1
fi
