#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
START_SERVO="${SCRIPT_DIR}/start_servo.sh"
STOP_SERVO="${SCRIPT_DIR}/stop_servo.sh"

USE_BRINGUP=0
if [[ "${1:-}" == "--bringup" ]]; then
    USE_BRINGUP=1
    shift
fi

STARTED_SERVO=0
if pgrep -f "python3.*(${SCRIPT_DIR}/bridge\.py|bridge\.py)" >/dev/null 2>&1; then
    echo "[INFO] Reusing already-running servo_bridge (UDP :5005)."
else
    "${START_SERVO}"
    STARTED_SERVO=1
fi

cleanup() {
    if [[ "${STARTED_SERVO}" -eq 1 ]]; then
        echo "[INFO] Stopping servo_bridge started by this launcher..."
        "${STOP_SERVO}" || true
    else
        echo "[INFO] Leaving pre-existing servo_bridge running."
    fi
}
trap cleanup EXIT INT TERM

LIDAR_WS_SETUP="${SCRIPT_DIR}/../lidar_nav_ws/install/setup.bash"
if [[ ! -f "${LIDAR_WS_SETUP}" && -f "/home/jetson/lidar_nav_ws_now/install/setup.bash" ]]; then
    LIDAR_WS_SETUP="/home/jetson/lidar_nav_ws_now/install/setup.bash"
    echo "[INFO] Jetson/lidar_nav_ws is not built yet; falling back to ${LIDAR_WS_SETUP}."
fi
if [[ ! -f "${LIDAR_WS_SETUP}" ]]; then
    echo "[ERROR] ROS2 workspace setup.bash not found (${SCRIPT_DIR}/../lidar_nav_ws/install/setup.bash)." >&2
    exit 1
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
# ROS setup scripts may read unset env vars; disable -u temporarily.
set +u
source /opt/ros/jazzy/setup.bash
source "${LIDAR_WS_SETUP}"
set -u

if [[ "${USE_BRINGUP}" -eq 1 ]]; then
    echo "[INFO] Launching robot_navigation bringup.launch.py (ROS_DOMAIN_ID=${ROS_DOMAIN_ID})..."
    ros2 launch robot_navigation bringup.launch.py "$@"
else
    echo "[INFO] Launching robot_base base.launch.py (ROS_DOMAIN_ID=${ROS_DOMAIN_ID})..."
    ros2 launch robot_base base.launch.py "$@"
fi
