#!/bin/bash
# ──────────────────────────────────────────────────────────────────────────────
# PuduBot 2 — Docker SLAM Container Entrypoint
#
# Startup sequence:
#   [1] Xvfb        — headless virtual display (so RViz2 has somewhere to draw)
#   [2] x11vnc      — VNC server attached to Xvfb display
#   [3] noVNC       — WebSocket proxy so you can view VNC in a browser tab
#   [4] ADB connect — connect to robot tablet over Wi-Fi
#   [5] start_slam.sh — robot sensor bridges + ROS 2 nodes + slam_toolbox + RViz2
# ──────────────────────────────────────────────────────────────────────────────

ROBOT_IP="${ROBOT_IP:-192.168.3.6}"
ROBOT_ADB_PORT="${ROBOT_ADB_PORT:-5555}"
VNC_RESOLUTION="${VNC_RESOLUTION:-1280x800}"

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

echo -e "${CYAN}╔══════════════════════════════════════════╗${NC}"
echo -e "${CYAN}║  PuduBot 2 — Docker SLAM Container       ║${NC}"
echo -e "${CYAN}╚══════════════════════════════════════════╝${NC}"
echo ""

# ── 1. Virtual display (Xvfb) ─────────────────────────────────────────────────
echo -e "${CYAN}[1/5] Starting virtual display Xvfb :1 (${VNC_RESOLUTION})...${NC}"
# Remove stale lock files left by a previous container run (docker stop doesn't
# destroy the container filesystem, so /tmp/.X1-lock persists across restarts)
rm -f /tmp/.X1-lock /tmp/.X11-unix/X1 2>/dev/null || true
Xvfb :1 -screen 0 "${VNC_RESOLUTION}x24" -ac +extension GLX +render -noreset &
XVFB_PID=$!
sleep 2

# Export DISPLAY so every child process (including RViz2 via start_slam.sh)
# uses the virtual framebuffer
export DISPLAY=:1
echo -e "${GREEN}      ✓ Display :1 ready (PID $XVFB_PID)${NC}"

# ── 2. VNC server (x11vnc) ────────────────────────────────────────────────────
echo -e "${CYAN}[2/5] Starting VNC server on port 5900...${NC}"
x11vnc -display :1 -nopw -forever -shared \
       -rfbport 5900 -bg -quiet -xkb 2>/dev/null
sleep 1
echo -e "${GREEN}      ✓ VNC server ready on :5900${NC}"

# ── 3. noVNC web interface ────────────────────────────────────────────────────
echo -e "${CYAN}[3/5] Starting noVNC web proxy on port 6080...${NC}"
websockify --web /usr/share/novnc/ --daemon 6080 localhost:5900
sleep 1
echo -e "${GREEN}      ✓ noVNC ready${NC}"

echo ""
echo -e "   🖥️  ${YELLOW}Open RViz2 in your browser:  http://localhost:6080/vnc.html${NC}"
echo ""

# ── 4. ADB connect to robot (Wi-Fi) ──────────────────────────────────────────
echo -e "${CYAN}[4/5] Connecting ADB to robot at ${ROBOT_IP}:${ROBOT_ADB_PORT}...${NC}"

MAX_RETRIES=6
ADB_OK=false

for i in $(seq 1 $MAX_RETRIES); do
    OUTPUT=$(adb connect "${ROBOT_IP}:${ROBOT_ADB_PORT}" 2>&1)
    if echo "$OUTPUT" | grep -qiE "connected|already connected"; then
        echo -e "${GREEN}      ✓ ADB connected: ${OUTPUT}${NC}"
        ADB_OK=true
        break
    fi
    echo -e "${YELLOW}      Attempt $i/$MAX_RETRIES — ${OUTPUT}${NC}"
    sleep 3
done

if [ "$ADB_OK" = false ]; then
    echo ""
    echo -e "${RED}  ✗ Could not connect ADB to the robot after $MAX_RETRIES attempts.${NC}"
    echo -e "${RED}    Check that:${NC}"
    echo -e "${RED}      • The robot is powered on and on Wi-Fi${NC}"
    echo -e "${RED}      • Your PC can reach ${ROBOT_IP} (try: ping ${ROBOT_IP})${NC}"
    echo -e "${RED}      • ADB over TCP is enabled on the robot tablet${NC}"
    echo -e "${RED}      • ROBOT_IP is correct (edit .env or docker-compose.yml)${NC}"
    echo ""
    exit 1
fi

# ── 5. SLAM stack ─────────────────────────────────────────────────────────────
echo -e "${CYAN}[5/5] Launching SLAM stack...${NC}"
cd /app/pudu_slam

# Source ROS 2 so Python nodes can import rclpy, etc.
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
export AMENT_PREFIX_PATH="/opt/ros/jazzy"
export PYTHONPATH="/opt/ros/jazzy/lib/python3.12/site-packages:${PYTHONPATH:-}"

# Hand off to the existing orchestrator script.
# 'exec' replaces this shell with start_slam.sh so signals (Ctrl+C) are
# forwarded correctly and the container stops cleanly.
exec ./start_slam.sh
