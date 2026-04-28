# PuduBot 2 — Docker Quick Start (Windows)

> Run the full SLAM pipeline on Windows without installing ROS 2, ADB, or any Linux tools.
> Everything runs inside a container. RViz2 appears in your browser via noVNC.

## Prerequisites

| Requirement | Notes |
|---|---|
| **Docker Desktop for Windows** | Running with WSL 2 backend |
| **Robot on Wi-Fi** | Must be reachable from your PC at `192.168.3.6` |
| **PuduControlRelay APK** | Installed and running on the robot tablet |

---

## Quick Start

Open **PowerShell** or **Windows Terminal** in this folder:

```powershell
# 1 — Build both images  (first build ~5-10 min, downloads ROS 2 base)
docker compose build

# 2 — Start everything
docker compose up
```

Then open your browser:

| URL | What you get |
|---|---|
| `http://localhost:6080/vnc.html` | **RViz2** — watch the map grow live |
| `http://localhost:8080` | **WASD Controller** — drive the robot |

In the WASD controller, enter `192.168.3.6` as the robot IP and click **Connect**.  
Drive with **W / A / S / D** keys and watch the map update in RViz2.

## Stop Everything

```powershell
# Ctrl+C in the running terminal, or:
docker compose down
```

---

## Saving a Map

While the SLAM container is running, open another terminal:

```powershell
docker exec -it pudubot_slam bash
# Inside the container:
source /opt/ros/jazzy/setup.bash
ros2 run nav2_map_server map_saver_cli -f /app/maps/mymap
```

The map files (`mymap.pgm` + `mymap.yaml`) will appear in the `maps/` folder
next to this README on your Windows machine.

---

## Changing the Robot IP

If your robot is not at `192.168.3.6`, either:

**Option A — one-off override:**
```powershell
ROBOT_IP=192.168.1.100 docker compose up
```

**Option B — persistent:**
```powershell
# Copy the example and edit it
copy docker\.env.example .env
notepad .env
```

---

## Troubleshooting

| Symptom | Fix |
|---|---|
| `docker compose build` fails | Make sure Docker Desktop is running |
| noVNC page is blank | Wait 10-15 s for RViz2 to start, then refresh |
| ADB connection failed | Check the robot IP with `ping 192.168.3.6` from PowerShell |
| WASD controller can't connect | Confirm `PuduControlRelay` app is open on the robot tablet |
| RViz2 is slow / laggy | Reduce `VNC_RESOLUTION` in `.env` (e.g. `1024x600`) |

---

## Architecture

```
Windows Host
├─ Browser tab 1:  http://localhost:6080/vnc.html   ← RViz2 (noVNC)
├─ Browser tab 2:  http://localhost:8080             ← WASD Controller
│
├─ Docker: pudubot_slam  (ROS 2 Jazzy + slam_toolbox + ADB)
│     Xvfb :1  →  x11vnc :5900  →  noVNC :6080
│     pudu_bridge.py ×2  (ADB Wi-Fi to robot serial ports)
│     pudu_ld06_publisher  →  /scan
│     pudu_mcu_publisher   →  /pudu/odom  /pudu/imu
│     slam_toolbox  →  /map  map→odom TF
│     RViz2
│
└─ Docker: pudubot_controller  (nginx)
      serves  pudu_wasd_controller/index.html

Robot (192.168.3.6)
└─ PuduControlRelay.apk  →  WebSocket :8765  →  IMotionManager.goMotion()
```
