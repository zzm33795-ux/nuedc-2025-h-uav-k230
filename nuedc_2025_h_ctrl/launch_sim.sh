#!/usr/bin/env bash
# Launch Gazebo Jetty (2025 NUEDC H 1:1 world) + PX4 SITL GPS-free Optical Flow + ToF
# using our custom 250mm 5-inch full-prop-guard K230 drone (`uav_5inch_k230`),
# plus ros_gz_bridge + live K230 downward-camera vision detector.
#
# Usage:
#   ./nuedc_2025_h_ctrl/launch_sim.sh             # Gazebo GUI + PX4 5-inch Optical Flow + Vision
#   HEADLESS=1 ./nuedc_2025_h_ctrl/launch_sim.sh  # Headless server only
#   ENABLE_VISION=0 ./nuedc_2025_h_ctrl/launch_sim.sh

set -euo pipefail

PROJECT_DIR="/home/zzm/.t3/projects/project-2"
PX4_DIR="/home/zzm/PX4-Autopilot"
PX4_BUILD="${PX4_DIR}/build/px4_sitl_default"
WORLD_SDF="${PROJECT_DIR}/sim/worlds/nuedc_2025_h.sdf"

export GZ_PARTITION="nuedc_2025_h"
export GZ_IP="127.0.0.1"
export GZ_SIM_RESOURCE_PATH="${PROJECT_DIR}/sim/models:${PROJECT_DIR}/sim/worlds:${PX4_DIR}/Tools/simulation/gz/models:${GZ_SIM_RESOURCE_PATH:-}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="${PX4_BUILD}/src/modules/simulation/gz_plugins:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export GZ_SIM_SERVER_CONFIG_PATH="${PX4_DIR}/src/modules/simulation/gz_bridge/server.config"

RUN_DIR=$(mktemp -d "/tmp/nuedc-px4-sitl.XXXXXX")
touch "${RUN_DIR}/gz_env.sh"

cleanup() {
    echo "[launch_sim] Shutting down Vision, Bridge, PX4 & Gazebo..."
    kill "${VISION_PID:-}" "${BRIDGE_PID:-}" "${PX4_PID:-}" "${GZ_PID:-}" 2>/dev/null || true
    wait "${VISION_PID:-}" "${BRIDGE_PID:-}" "${PX4_PID:-}" "${GZ_PID:-}" 2>/dev/null || true
    rm -rf "${RUN_DIR}"
}
trap cleanup EXIT INT TERM

echo "[launch_sim] Starting Gazebo Jetty (${WORLD_SDF}, GZ_PARTITION=${GZ_PARTITION}) ..."
if [ "${HEADLESS:-0}" = "1" ]; then
    env -u EGL_PLATFORM gz sim -s -r --headless-rendering "${WORLD_SDF}" &
else
    export DISPLAY="${DISPLAY:-:0}"
    gz sim -r "${WORLD_SDF}" &
fi
GZ_PID=$!

# Wait for Gazebo world clock topic (fail clearly if world never comes up)
WORLD_READY=0
for _ in $(seq 1 30); do
    if gz topic -l 2>/dev/null | grep -q "^/world/nuedc_2025_h/clock$"; then
        echo "[launch_sim] Gazebo world /world/nuedc_2025_h ready."
        WORLD_READY=1
        break
    fi
    sleep 1
done
if [ "${WORLD_READY}" -ne 1 ]; then
    echo "[launch_sim] ERROR: Timed out waiting for /world/nuedc_2025_h/clock" >&2
    exit 1
fi

echo "[launch_sim] Starting PX4 SITL (4021 GPS-free Optical Flow + ToF, uav_5inch_k230 at A9B1 0,0,${SPAWN_Z:-0.155}) ..."
export PX4_GZ_STANDALONE=1
export PX4_GZ_WORLD=nuedc_2025_h
export PX4_SYS_AUTOSTART=4021
export PX4_SIM_MODEL=gz_uav_5inch_k230
export PX4_GZ_MODELS="${PROJECT_DIR}/sim/models"
export PX4_GZ_MODEL_POSE="0,0,${SPAWN_Z:-0.155},0,0,0"

"${PX4_BUILD}/bin/px4" -d -w "${RUN_DIR}" "${PX4_BUILD}/etc" &
PX4_PID=$!

if [ "${ENABLE_VISION:-1}" = "1" ]; then
    CAM_READY=0
    for _ in $(seq 1 30); do
        if gz topic -l 2>/dev/null | grep -q "^/nuedc/k230/image$"; then
            CAM_READY=1
            break
        fi
        sleep 0.5
    done
    if [ "${CAM_READY}" -ne 1 ]; then
        echo "[launch_sim] ERROR: Timed out waiting for Gazebo camera topic /nuedc/k230/image" >&2
        exit 1
    fi
    echo "[launch_sim] Starting ros_gz_bridge & live K230 vision detector (/nuedc/k230/image, alt=${VISION_ALT:-1.31}m) ..."
    set +u
    source /opt/ros/lyrical/setup.bash
    set -u
    ros2 run ros_gz_bridge parameter_bridge \
        /nuedc/k230/image@sensor_msgs/msg/Image[gz.msgs.Image \
        >/tmp/nuedc_ros_gz_bridge.log 2>&1 &
    BRIDGE_PID=$!
    sleep 1
    if ! kill -0 "${BRIDGE_PID}" 2>/dev/null; then
        echo "[launch_sim] ERROR: ros_gz_bridge exited unexpectedly (see /tmp/nuedc_ros_gz_bridge.log)" >&2
        exit 1
    fi
    YOLO_ARGS=()
    YOLO_MODEL_PATH="${YOLO_MODEL:-${PROJECT_DIR}/nuedc_2025_h_ctrl/models/yolo26n_wildlife.pt}"
    if [ "${USE_YOLO:-1}" = "1" ]; then
        if [ ! -f "${YOLO_MODEL_PATH}" ]; then
            echo "[launch_sim] ERROR: USE_YOLO=1 requested but model not found: ${YOLO_MODEL_PATH}" >&2
            exit 1
        fi
        YOLO_ARGS=(--yolo-model "${YOLO_MODEL_PATH}" --yolo-conf "${YOLO_CONF:-0.50}")
        echo "[launch_sim] Enabling YOLO26n GPU detector (${YOLO_MODEL_PATH}) ..."
    fi
    python3 "${PROJECT_DIR}/nuedc_2025_h_ctrl/vision_k230.py" \
        --ros2 \
        --undistort \
        --alt "${VISION_ALT:-1.31}" \
        --art-dir "${PROJECT_DIR}/sim/scripts/map_art" \
        --save-dir "${PROJECT_DIR}/nuedc_2025_h_ctrl/vision_snapshots" \
        "${YOLO_ARGS[@]}" \
        >/tmp/nuedc_vision_k230.log 2>&1 &
    VISION_PID=$!
    VISION_READY=0
    for _ in $(seq 1 40); do
        if ! kill -0 "${VISION_PID}" 2>/dev/null; then
            echo "[launch_sim] ERROR: vision_k230.py exited unexpectedly (see /tmp/nuedc_vision_k230.log)" >&2
            exit 1
        fi
        if grep -q "K230 vision subscribed" /tmp/nuedc_vision_k230.log 2>/dev/null; then
            VISION_READY=1
            break
        fi
        sleep 0.5
    done
    if [ "${VISION_READY}" -ne 1 ]; then
        echo "[launch_sim] ERROR: vision_k230.py failed to become ready within 20s" >&2
        exit 1
    fi
fi

wait "${PX4_PID}"
