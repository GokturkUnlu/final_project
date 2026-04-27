# PuduBot 2 Integration & SLAM Pipeline
This document summarizes the working state of the PuduBot 2 real-time 2D SLAM and motion control pipeline. Read this first to understand the architecture, data flows, and quirks before continuing development.

## 🎯 Primary Objective
Enable real-time 2D incremental mapping for a PuduBot 2 using its internal LiDAR and MCU sensors, mapped locally via ROS 2 (`slam_toolbox`) while the robot is manually driven from a PC over Wi-Fi.

## ⚙️ Environment
- **Host System:** Ubuntu 24.04
- **ROS Version:** ROS 2 Jazzy
- **Robot Connection:** Wi-Fi (e.g., `192.168.3.6`) and ADB bridging to access internal serial ports (`/dev/ttyACM1` and `/dev/ttyACM2`).

---

## 1. SLAM & Sensor Pipeline (`/home/gokturk/final_project/pudu_slam`)
**Status: WORKING.** The robot successfully builds a clean map in RViz2 without spiraling or drifting.

### Orchestration
- **`start_slam.sh`**: The orchestrator script. It establishes ADB forward rules, pushes and starts the sensor proxy binaries on the Android robot, launches the local bridges, starts the ROS publishers, and finally spins up `slam_toolbox` and `RViz2`. 
- **`pudu_slam_activate.py`**: `slam_toolbox` runs as a lifecycle node directly from its binary. This script explicitly sends `CONFIGURE` and `ACTIVATE` transitions to start the SLAM processing. Without this, the solver hangs silently.

### Sensor Nodes
- **`pudu_ld06_publisher.py`**: Parses and publishes the LiDAR stream to `/scan`.
- **`pudu_mcu_publisher.py`**: Parses the raw MCU stream containing accelerometer, gyroscope, and wheel velocities, publishing to `/pudu/imu` and `/pudu/odom`.
  - *Quirk #1 & Fix:* MCU wheel packets (type `0xC7`/`0xC8`) will sometimes send a sentinel value (`y=2048`) when the motor is off. This value used to be interpreted as velocity (~0.96 m/s), causing extreme map drift and spiraling. This logic is strictly filtered out now in the script.
  - *Quirk #2 & Fix:* The scale of the encoder ticks is not yet perfectly calibrated. To prevent bad odometry from poisoning SLAM, **the dynamic `odom -> base_link` broadcast inside the py script is intentionally commented out**.

### Transforms (TF Tree)
- `map -> odom`: Maintained by `slam_toolbox`.
- `odom -> base_link`: Handled via a **static TF identity fallback** in `start_slam.sh`.
- `base_link -> laser/imu`: Handled via static TFs in `start_slam.sh`.

### SLAM Config (`slam_params.yaml`)
- Since the robot effectively appears stationary to the generic TF tree (owing to the static `odom -> base_link`), `slam_toolbox` distance-based updates will not trigger.
- **Fix Applied:** We set `minimum_travel_distance: 0.0` and `minimum_travel_heading: 0.0`, and rely strictly on time-based updates (`minimum_time_interval: 0.5`). SLAM relies entirely on pure scan-matching geometry to calculate the graph displacement.

---

## 2. WASD Motion Control (`/home/gokturk/final_project/pudu_wasd_controller`)
**Status: PARTIALLY WORKING.** Capable of moving the robot, but experiences intermittent connection drops.

### Architecture
- **Robot Side:** Runs an Android app called `PuduControlRelay` fielding WebSockets on port `8765`.
- **Host Side:** `app.js` runs a browser-based controller driving WebSocket payloads.
- **Payload Format:** `{"action": "move", "linear": 0.15, "angular": 0.0}` or `{"action": "stop"}`

### Known Issues & Limitations (For the Next Agent)
1. **Flaky Connections:** The browser currently drops the WebSocket connection frequently with `code 1006` or `1001`, requiring manual disconnects/reconnects. 
2. **Server Fragility:** The Android `PuduControlRelay` is very rigid. **DO NOT** send unsupported JSON actions (like `{"action": "ping"}`) as a heartbeat logic check—the Android system crashes parsing the payload and violently closes the socket. 
3. **Motion Halt:** While trying to drive the robot, user input can occasionally hang or go unresponsive during these network drops.

---

## ⏭️ Next Steps / How to Improve
1. **Stabilize Remote Control:** Implement a robust, connection-resilient controller logic (potentially abandoning the browser-based JS if a Python terminal-based websocket client provides lower latency and better stability, which was previously attempted). 
2. **Odometry Calibration:** Calibrate the `SPEED_SCALE` variable in `pudu_mcu_publisher.py` by observing physical encoder ticks manually. Once exact, uncomment the TF broadcast for `odom -> base_link` in the MCU publisher to give `slam_toolbox` an initial wheel-aware pose guess during fast rotations.
