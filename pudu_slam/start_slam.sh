#!/bin/bash
# PuduBot 2 - Start SLAM Mapping Stack
#
# Starts the full pipeline for real-time 2D SLAM while driving via WASD:
#   ADB bridges → TF → LiDAR node → MCU node → Odom relay → slam_toolbox → RViz2
#
# Usage:
#   adb connect 192.168.3.6   # connect robot first
#   cd /home/gokturk/final_project/pudu_slam
#   ./start_slam.sh           # start everything
#
# Then open ../pudu_wasd_controller/index.html in a browser and drive.
# Press Ctrl+C to stop all processes.

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VPORT1="$SCRIPT_DIR/vttyACM1"
VPORT2="$SCRIPT_DIR/vttyACM2"
SLAM_PARAMS="$SCRIPT_DIR/slam_params.yaml"
RVIZ_CFG="$SCRIPT_DIR/slam_rviz.rviz"
ROS_SETUP="/opt/ros/jazzy/setup.bash"

# Direct binary paths — avoids the 'ros2 run' subcommand availability issue
TF_STATIC_PUB="/opt/ros/jazzy/lib/tf2_ros/static_transform_publisher"
SLAM_BINARY="/opt/ros/jazzy/lib/slam_toolbox/async_slam_toolbox_node"
RVIZ2_BIN="/opt/ros/jazzy/lib/rviz2/rviz2"

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

# ── Cleanup on exit ──────────────────────────────────────────────────────────
PIDS=()
cleanup() {
    echo -e "\n${YELLOW}Stopping all SLAM processes...${NC}"
    for pid in "${PIDS[@]}"; do
        kill "$pid" 2>/dev/null || true
    done
    wait 2>/dev/null || true
    rm -f "$VPORT1" "$VPORT2"
    echo -e "${GREEN}Done.${NC}"
}
trap cleanup EXIT INT TERM

# ── Preflight checks ─────────────────────────────────────────────────────────
echo -e "${CYAN}╔══════════════════════════════════════════╗${NC}"
echo -e "${CYAN}║     PuduBot 2 — SLAM Mapping Stack       ║${NC}"
echo -e "${CYAN}╚══════════════════════════════════════════╝${NC}"
echo ""

if ! [ -f "$ROS_SETUP" ]; then
    echo -e "${RED}ERROR: ROS2 Jazzy not found at $ROS_SETUP${NC}"; exit 1
fi

if ! adb devices | grep -q "device$"; then
    echo -e "${RED}ERROR: No ADB device connected. Run: adb connect 192.168.3.6${NC}"; exit 1
fi
echo -e "${GREEN}✓ ADB device connected${NC}"

if ! [ -d "/opt/ros/jazzy/share/slam_toolbox" ]; then
    echo -e "${RED}ERROR: slam_toolbox not installed. Run: sudo apt install ros-jazzy-slam-toolbox${NC}"; exit 1
fi
echo -e "${GREEN}✓ slam_toolbox found${NC}"
echo ""

# Source ROS2 so Python nodes can import rclpy etc.
# shellcheck disable=SC1090
source "$ROS_SETUP"
# Also set AMENT_PREFIX_PATH so rclpy finds all packages
export AMENT_PREFIX_PATH="/opt/ros/jazzy"
export PYTHONPATH="/opt/ros/jazzy/lib/python3.12/site-packages:${PYTHONPATH}"

# ── Step 1: ADB bridge — LiDAR (/dev/ttyACM1, LD06, 230400 baud) ─────────────
echo -e "${CYAN}[1/7] Starting ADB bridge: /dev/ttyACM1 (LiDAR, 230400)...${NC}"
python3 "$SCRIPT_DIR/pudu_bridge.py" /dev/ttyACM1 --baud 230400 &
PIDS+=($!)

echo -e "      Waiting for $VPORT1 ..."
for i in $(seq 1 30); do
    if [ -L "$VPORT1" ] || [ -e "$VPORT1" ]; then
        echo -e "${GREEN}      ✓ LiDAR virtual port ready: $VPORT1${NC}"
        break
    fi
    sleep 0.5
    if [ "$i" -eq 30 ]; then
        echo -e "${RED}TIMEOUT: LiDAR virtual port did not appear. Check ADB connection.${NC}"; exit 1
    fi
done

# Wait for the proxy binary to fully start on robot before second bridge
# (avoids "Text file busy" when MCU bridge tries to upload the same binary)
echo -e "      Waiting for proxy to stabilise on robot..."
sleep 3

# ── Step 2: ADB bridge — MCU (/dev/ttyACM2, STM32, 115200 baud) ──────────────
echo -e "${CYAN}[2/7] Starting ADB bridge: /dev/ttyACM2 (MCU, 115200)...${NC}"
python3 "$SCRIPT_DIR/pudu_bridge.py" /dev/ttyACM2 --baud 115200 &
PIDS+=($!)

echo -e "      Waiting for $VPORT2 ..."
for i in $(seq 1 30); do
    if [ -L "$VPORT2" ] || [ -e "$VPORT2" ]; then
        echo -e "${GREEN}      ✓ MCU virtual port ready: $VPORT2${NC}"
        break
    fi
    sleep 0.5
    if [ "$i" -eq 30 ]; then
        echo -e "${YELLOW}WARNING: MCU virtual port not ready — odometry will be absent.${NC}"
        break
    fi
done

sleep 1  # let MCU bridge fully stabilise before publishers open the port

# ── Step 3: Static TF publishers ──────────────────────────────────────────────
# NOTE: Do NOT publish map→odom — slam_toolbox owns that transform dynamically.
# odom→base_link static: acts as a fallback so slam_toolbox can start before
# the robot moves. Once wheels turn, pudu_mcu_publisher broadcasts a dynamic
# odom→base_link on /tf which takes precedence over this static one on /tf_static.
echo -e "${CYAN}[3/7] Publishing static TF: odom→base_link (fallback), base_link→laser (z=0.15m), base_link→imu...${NC}"

"$TF_STATIC_PUB" \
    --frame-id odom --child-frame-id base_link \
    --x 0.0 --y 0.0 --z 0.0 --roll 0 --pitch 0 --yaw 0 &
PIDS+=($!)

"$TF_STATIC_PUB" \
    --frame-id base_link --child-frame-id laser \
    --x 0.0 --y 0.0 --z 0.15 --roll 0 --pitch 0 --yaw 0 &
PIDS+=($!)

"$TF_STATIC_PUB" \
    --frame-id base_link --child-frame-id imu \
    --x 0.0 --y 0.0 --z 0.0 --roll 0 --pitch 0 --yaw 0 &
PIDS+=($!)

# ── Step 4: Sensor ROS2 nodes ─────────────────────────────────────────────────
echo -e "${CYAN}[4/7] Starting LiDAR publisher (→ /scan)...${NC}"
python3 "$SCRIPT_DIR/pudu_ld06_publisher.py" --port "$VPORT1" &
PIDS+=($!)

echo -e "${CYAN}[4/7] Starting MCU publisher (→ /pudu/odom, /pudu/imu + TF odom→base_link)...${NC}"
python3 "$SCRIPT_DIR/pudu_mcu_publisher.py" --port "$VPORT2" &
PIDS+=($!)

# ── Step 5: Odometry relay ────────────────────────────────────────────────────
echo -e "${CYAN}[5/7] Starting odom relay (/pudu/odom → /odom)...${NC}"
python3 "$SCRIPT_DIR/pudu_odom_relay.py" &
PIDS+=($!)

sleep 2  # give sensor nodes time to start before SLAM

# ── Step 6: slam_toolbox ──────────────────────────────────────────────────────
SLAM_LOG="/tmp/slam_toolbox.log"
echo -e "${CYAN}[6/7] Starting slam_toolbox (async mapping mode, lifecycle node)...${NC}"
echo -e "      Logs → $SLAM_LOG"
"$SLAM_BINARY" \
    --ros-args \
    --params-file "$SLAM_PARAMS" \
    --log-level slam_toolbox:=DEBUG \
    2>&1 | tee "$SLAM_LOG" &
# NOTE: $! is the PID of tee; slam_toolbox is in the same process group
PIDS+=($!)

# slam_toolbox is a LifecycleNode — it starts in "unconfigured" state and
# does nothing until explicitly configured+activated (the official ros2 launch
# file does this automatically). We replicate that here.
echo -e "${CYAN}[6b] Activating slam_toolbox lifecycle (configure → activate)...${NC}"
sleep 3  # give the node time to register its services
python3 "$SCRIPT_DIR/pudu_slam_activate.py" &
PIDS+=($!)

sleep 2  # give slam_toolbox time to fully activate

# ── Step 7: RViz2 ────────────────────────────────────────────────────────────
echo -e "${CYAN}[7/7] Opening RViz2...${NC}"
# Clear VS Code snap GTK module injection (avoids glibc symbol conflict)
GTK_MODULES="" GTK_PATH="" LD_PRELOAD="" \
    "$RVIZ2_BIN" -d "$RVIZ_CFG" 2>/dev/null &
PIDS+=($!)

echo ""
echo -e "${GREEN}╔══════════════════════════════════════════════════════╗${NC}"
echo -e "${GREEN}║  All processes running!                              ║${NC}"
echo -e "${GREEN}║                                                      ║${NC}"
echo -e "${GREEN}║  Open ../pudu_wasd_controller/index.html in browser  ║${NC}"
echo -e "${GREEN}║  Connect to robot IP (e.g. 192.168.3.6)              ║${NC}"
echo -e "${GREEN}║  Drive with W/A/S/D — watch the map grow in RViz2!  ║${NC}"
echo -e "${GREEN}║                                                      ║${NC}"
echo -e "${GREEN}║  Save map when done:                                 ║${NC}"
echo -e "${GREEN}║    ros2 run nav2_map_server map_saver_cli -f ~/mymap ║${NC}"
echo -e "${GREEN}║                                                      ║${NC}"
echo -e "${GREEN}║  Press Ctrl+C to stop everything.                    ║${NC}"
echo -e "${GREEN}╚══════════════════════════════════════════════════════╝${NC}"
echo ""

# Block until the LiDAR bridge exits (or Ctrl+C)
wait "${PIDS[0]}"
