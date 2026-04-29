/**
 * PuduBot WASD Controller
 * 
 * Connects to the PuduBot's Android relay app via WebSocket
 * and sends motion commands based on WASD keyboard input.
 * 
 * Protocol:
 *   {"action": "move", "linear": 0.15, "angular": 0.0}  — move forward
 *   {"action": "move", "linear": -0.15, "angular": 0.0}  — move backward
 *   {"action": "move", "linear": 0.0, "angular": -30.0}  — rotate left (CCW)
 *   {"action": "move", "linear": 0.0, "angular": 30.0}   — rotate right (CW)
 *   {"action": "stop"}                                     — stop
 */

// ── State ───────────────────────────────────────────────
let ws = null;
let isConnected = false;
let commandInterval = null;
let commandCount = 0;
let speedMultiplier = 1.0;
let eStopActive = false;
let lastPose = null;
let lastMapInfo = null;

let currentLinearVel = 0.0;
let currentAngularVel = 0.0;
let idleTicks = 0;

// Web Worker for unthrottled command loop
let commandWorker = null;
try {
    commandWorker = new Worker('worker.js');
    commandWorker.onmessage = () => {
        if (!isConnected) return;
        sendMotionCommand();
    };
} catch (e) {
    console.warn("Web Worker failed, falling back to setInterval", e);
}

// Base velocities (before multiplier)
const BASE_LINEAR_SPEED = 0.4;   // m/s
const BASE_ANGULAR_SPEED = 0.8;  // rad/s (approx 45 deg/s)
const ANGULAR_SPEED_RATIO = 0.5;   // ← tune this to change default angular sensitivity
const COMMAND_INTERVAL_MS = 100;   // Send commands every 100ms

// Currently pressed keys
const pressedKeys = new Set();

// Key → direction mapping
const KEY_MAP = {
    'w': { linear: 1, angular: 0, label: 'Forward', arrow: { x2: 40, y2: 10 } },
    's': { linear: -1, angular: 0, label: 'Backward', arrow: { x2: 40, y2: 70 } },
    'a': { linear: 0, angular: 1, label: 'Rotate Left', arrow: { x2: 10, y2: 40 } },
    'd': { linear: 0, angular: -1, label: 'Rotate Right', arrow: { x2: 70, y2: 40 } },
};


// ── Connection ──────────────────────────────────────────

function toggleConnection() {
    if (isConnected) {
        disconnect();
    } else {
        connect();
    }
}

function connect() {
    const ipInput = document.getElementById('robotIp');
    const ip = ipInput.value.trim();

    if (!ip) {
        addLog('Please enter the robot IP address', 'error');
        ipInput.focus();
        return;
    }

    const url = `ws://${ip}:8765`;
    addLog(`Connecting to ${url}...`, 'info');
    updateStatus('Connecting...', false);

    try {
        ws = new WebSocket(url);

        ws.onopen = () => {
            isConnected = true;
            updateStatus('Connected', true);
            addLog(`Connected to ${url}`, 'success');
            updateConnectButton(true);
            startCommandLoop();
        };

        ws.onmessage = (event) => {
            try {
                const data = JSON.parse(event.data);
                if (data.type === 'pose') {
                    updatePose(data.data);
                } else if (data.type === 'map') {
                    updateMapInfo(data.data);
                } else if (data.type === 'ack') {
                    // Silently handle acks to avoid log spam
                } else if (data.type === 'status') {
                    addLog(`Server: ${data.clients} client(s) connected`, 'info');
                } else if (data.type === 'pong') {
                    // Heartbeat response
                } else if (data.type === 'error') {
                    addLog(`Server error: ${data.msg}`, 'error');
                }
            } catch (e) {
                // Non-JSON message
            }
        };

        ws.onerror = (error) => {
            addLog('WebSocket error occurred', 'error');
            console.error('WebSocket error:', error);
        };

        ws.onclose = (event) => {
            const wasConnected = isConnected;
            isConnected = false;
            updateStatus('Disconnected', false);
            updateConnectButton(false);
            stopCommandLoop();
            releaseAllKeys();

            if (wasConnected) {
                addLog(`Disconnected (code: ${event.code})`, 'error');
            } else {
                addLog('Connection failed. Check IP and ensure relay app is running.', 'error');
            }
        };

    } catch (e) {
        addLog(`Connection error: ${e.message}`, 'error');
    }
}

function disconnect() {
    if (ws) {
        // Send stop command before disconnecting
        sendCommand({ action: 'stop' });
        ws.close();
        ws = null;
    }
    isConnected = false;
    updateStatus('Disconnected', false);
    updateConnectButton(false);
    stopCommandLoop();
    releaseAllKeys();
    addLog('Disconnected', 'info');
}


// ── Command Loop ────────────────────────────────────────

function startCommandLoop() {
    stopCommandLoop();
    if (commandWorker) {
        commandWorker.postMessage({ action: 'start', interval: COMMAND_INTERVAL_MS });
    } else {
        commandInterval = setInterval(() => {
            if (!isConnected) return;
            sendMotionCommand();
        }, COMMAND_INTERVAL_MS);
    }
}

function stopCommandLoop() {
    if (commandWorker) {
        commandWorker.postMessage({ action: 'stop' });
    }
    if (commandInterval) {
        clearInterval(commandInterval);
        commandInterval = null;
    }
}

function sendMotionCommand() {
    if (eStopActive) {
        currentLinearVel = 0;
        currentAngularVel = 0;
        return; // Block motion entirely while e-stop is active
    }

    let targetLinear = 0;
    let targetAngular = 0;

    // Aggregate pressed keys
    pressedKeys.forEach(key => {
        const mapping = KEY_MAP[key];
        if (mapping) {
            targetLinear += mapping.linear;
            targetAngular += mapping.angular;
        }
    });

    // Clamp values
    targetLinear = Math.max(-1, Math.min(1, targetLinear));
    targetAngular = Math.max(-1, Math.min(1, targetAngular));

    // Desired velocities
    const desiredLinearVel = targetLinear * BASE_LINEAR_SPEED * speedMultiplier;
    const desiredAngularVel = targetAngular * BASE_ANGULAR_SPEED * ANGULAR_SPEED_RATIO * speedMultiplier;

    // Fast software smoothing (300ms ramp) to prevent violent physical oscillation (caster walking)
    // when spamming keys, but still feel extremely responsive and punchy.
    const ACCEL_STEPS = 3;
    const linearStep = BASE_LINEAR_SPEED / ACCEL_STEPS;
    const angularStep = BASE_ANGULAR_SPEED / ACCEL_STEPS;

    // Approach desired linear
    if (Math.abs(desiredLinearVel - currentLinearVel) <= linearStep) {
        currentLinearVel = desiredLinearVel;
    } else if (desiredLinearVel > currentLinearVel) {
        currentLinearVel += linearStep;
    } else {
        currentLinearVel -= linearStep;
    }

    // Approach desired angular
    if (Math.abs(desiredAngularVel - currentAngularVel) <= angularStep) {
        currentAngularVel = desiredAngularVel;
    } else if (desiredAngularVel > currentAngularVel) {
        currentAngularVel += angularStep;
    } else {
        currentAngularVel -= angularStep;
    }

    // If fully stopped and no keys, don't spam — keyup already sent stop
    const fullyIdle = Math.abs(currentLinearVel) < 0.001 && Math.abs(currentAngularVel) < 0.001;
    if (fullyIdle && pressedKeys.size === 0) {
        currentLinearVel = 0;
        currentAngularVel = 0;

        // Active Heartbeat: send ping every 500ms when idle to detect silent connection drops
        idleTicks++;
        if (idleTicks >= 5) { // 5 ticks * 100ms = 500ms
            idleTicks = 0;
            sendCommand({ action: 'ping' });
        }
        return;
    }

    idleTicks = 0;

    sendCommand({
        action: 'move',
        linear: parseFloat(currentLinearVel.toFixed(4)),
        angular: parseFloat(currentAngularVel.toFixed(2))
    });

    updateTelemetry(currentLinearVel, currentAngularVel);
}

function sendCommand(cmd) {
    if (!ws || ws.readyState !== WebSocket.OPEN) return;

    try {
        ws.send(JSON.stringify(cmd));
        commandCount++;
        document.getElementById('cmdCount').textContent = commandCount;
    } catch (e) {
        console.error('Failed to send command:', e);
    }
}


// ── Keyboard Handling ───────────────────────────────────

document.addEventListener('keydown', (e) => {
    const key = e.key.toLowerCase();

    // Ignore if typing in input field
    if (e.target.tagName === 'INPUT') return;

    if (eStopActive && KEY_MAP[key]) return; // Block all input if E-STOP is active

    if (KEY_MAP[key] && !pressedKeys.has(key)) {
        e.preventDefault();
        pressedKeys.add(key);
        activateKey(key);
        updateDirectionIndicator();
        if (isConnected) sendMotionCommand(); // Send immediately on first press
    }
});

document.addEventListener('keyup', (e) => {
    const key = e.key.toLowerCase();

    if (e.target.tagName === 'INPUT') return;

    if (KEY_MAP[key]) {
        e.preventDefault();
        pressedKeys.delete(key);
        deactivateKey(key);
        updateDirectionIndicator();
        if (isConnected) {
            if (pressedKeys.size === 0) {
                currentLinearVel = 0;
                currentAngularVel = 0;
                sendCommand({ action: 'stop' }); // Explicit stop when all keys released
                updateTelemetry(0, 0);
            } else {
                sendMotionCommand(); // Recalculate with remaining keys
            }
        }
    }
});

// Handle window blur / tab switch — release all keys
window.addEventListener('blur', () => {
    if (pressedKeys.size > 0) {
        releaseAllKeys();
    }
});

function releaseAllKeys() {
    pressedKeys.forEach(key => deactivateKey(key));
    pressedKeys.clear();
    updateDirectionIndicator();
}

// ── Emergency Stop ───────────────────────────────────────

function toggleEStop() {
    eStopActive = !eStopActive;
    const btn = document.getElementById('btnEStop');
    const text = document.getElementById('eStopText');

    if (eStopActive) {
        currentLinearVel = 0;
        currentAngularVel = 0;
        btn.classList.add('engaged');
        text.textContent = 'E-STOP ENGAGED (CLICK TO RELEASE)';
        addLog('🚨 EMERGENCY STOP ENGAGED 🚨', 'error');
        releaseAllKeys();
        sendCommand({ action: 'stop' });
        updateTelemetry(0, 0);
    } else {
        btn.classList.remove('engaged');
        text.textContent = 'EMERGENCY STOP';
        addLog('✅ Emergency Stop Released', 'success');
    }
}

// ── Map & Pose ──────────────────────────────────────────

function updatePose(pose) {
    if (!pose) return;
    lastPose = pose;
    document.getElementById('poseX').innerHTML = `${pose.x.toFixed(2)} <small>m</small>`;
    document.getElementById('poseY').innerHTML = `${pose.y.toFixed(2)} <small>m</small>`;
    // orientation arrives in radians — convert to degrees for display
    const angleDeg = (pose.orientation ?? pose.angle ?? 0) * (180 / Math.PI);
    document.getElementById('poseAngle').innerHTML = `${angleDeg.toFixed(2)} <small>°</small>`;
    drawMap();
}

function updateMapInfo(mapInfo) {
    if (!mapInfo) return;
    lastMapInfo = mapInfo;
    drawMap();
}

function drawMap() {
    const canvas = document.getElementById('mapCanvas');
    if (!canvas) { console.error('canvas not found!'); return; }
    const ctx = canvas.getContext('2d');
    console.log('drawMap running. canvas:', canvas.width, canvas.height, 'pose:', lastPose, 'mapInfo:', lastMapInfo);

    // Background
    ctx.fillStyle = 'rgba(15, 20, 40, 0.8)';
    ctx.fillRect(0, 0, canvas.width, canvas.height);

    // Draw grid
    ctx.strokeStyle = 'rgba(255,255,255,0.12)';
    ctx.lineWidth = 1;
    for (let i = 0; i <= canvas.width; i += 40) {
        ctx.beginPath(); ctx.moveTo(i, 0); ctx.lineTo(i, canvas.height); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(0, i); ctx.lineTo(canvas.width, i); ctx.stroke();
    }

    // Default coordinate scale (adjust based on actual robot map size, default to 20m x 20m)
    let minX = -10, maxX = 10;
    let minY = -10, maxY = 10;

    if (lastMapInfo && lastMapInfo.rect) {
        // Android Rect: left=minX, right=maxX, top=minY (south), bottom=maxY (north)
        // Use ?? so 0 is NOT treated as falsy (fixes maxX=0 case)
        minX = lastMapInfo.rect.left ?? -10;
        maxX = lastMapInfo.rect.right ?? 10;
        minY = lastMapInfo.rect.top ?? -10;  // smallest Y
        maxY = lastMapInfo.rect.bottom ?? 10;   // largest Y
    }

    // Add 15% padding so robot near map edges stays on screen
    const PAD_X = (maxX - minX) * 0.15;
    const PAD_Y = (maxY - minY) * 0.15;
    minX -= PAD_X; maxX += PAD_X;
    minY -= PAD_Y; maxY += PAD_Y;

    let mapWidth = Math.abs(maxX - minX);
    let mapHeight = Math.abs(maxY - minY);
    if (mapWidth < 1) mapWidth = 20;
    if (mapHeight < 1) mapHeight = 20;

    // Helper to map robot coords to canvas coords
    const mapToCanvas = (x, y) => {
        const cx = ((x - minX) / mapWidth) * canvas.width;
        const cy = canvas.height - (((y - minY) / mapHeight) * canvas.height); // flip Y
        return { cx, cy };
    };

    // Draw destinations
    if (lastMapInfo && lastMapInfo.destination) {
        lastMapInfo.destination.forEach(dest => {
            const pos = mapToCanvas(dest.x, dest.y);
            ctx.fillStyle = '#3b82f6';
            ctx.beginPath(); ctx.arc(pos.cx, pos.cy, 6, 0, Math.PI * 2); ctx.fill();
            ctx.fillStyle = 'rgba(255,255,255,0.85)';
            ctx.font = '10px monospace';
            // Use key or id as fallback since name can be empty string
            const label = dest.name || dest.key || dest.id || 'Point';
            ctx.fillText(label, pos.cx + 9, pos.cy + 4);
        });
    }

    // Draw Robot Pose
    if (lastPose) {
        const rPos = mapToCanvas(lastPose.x, lastPose.y);
        // orientation is already in radians; negate because canvas Y is flipped
        const orientRad = lastPose.orientation ?? (lastPose.angle * Math.PI / 180) ?? 0;
        const rAngle = -orientRad;

        ctx.save();
        ctx.translate(rPos.cx, rPos.cy);
        ctx.rotate(rAngle);

        ctx.fillStyle = '#10b981';
        ctx.beginPath();
        ctx.moveTo(12, 0);       // Nose
        ctx.lineTo(-8, 8);       // Back relative left
        ctx.lineTo(-6, 0);       // Back center indent
        ctx.lineTo(-8, -8);      // Back relative right
        ctx.closePath();
        ctx.fill();

        ctx.shadowColor = '#10b981';
        ctx.shadowBlur = 10;
        ctx.stroke();
        ctx.restore();
    }
}


// ── UI Updates ──────────────────────────────────────────

function activateKey(key) {
    const keyEl = document.getElementById(`key-${key}`);
    if (keyEl) {
        keyEl.classList.add('active');
    }
}

function deactivateKey(key) {
    const keyEl = document.getElementById(`key-${key}`);
    if (keyEl) {
        keyEl.classList.remove('active');
    }
}

function updateDirectionIndicator() {
    const line = document.getElementById('directionLine');
    const dot = document.getElementById('centerDot');

    if (pressedKeys.size === 0) {
        line.setAttribute('x2', '40');
        line.setAttribute('y2', '40');
        dot.setAttribute('fill', 'rgba(233,69,96,0.4)');
        return;
    }

    // Calculate combined direction
    let dx = 0, dy = 0;
    pressedKeys.forEach(key => {
        const mapping = KEY_MAP[key];
        if (mapping) {
            dx += (mapping.arrow.x2 - 40);
            dy += (mapping.arrow.y2 - 40);
        }
    });

    // Normalize to circle radius
    const mag = Math.sqrt(dx * dx + dy * dy);
    if (mag > 0) {
        const scale = 28 / Math.max(mag, 28);
        dx = 40 + dx * scale;
        dy = 40 + dy * scale;
    }

    line.setAttribute('x2', dx);
    line.setAttribute('y2', dy);
    dot.setAttribute('fill', '#E94560');
}

function updateStatus(text, connected) {
    const dot = document.getElementById('statusDot');
    const textEl = document.getElementById('statusText');
    const panel = document.getElementById('connectionPanel');

    textEl.textContent = text;

    if (connected) {
        dot.classList.add('connected');
        panel.classList.add('connected');
    } else {
        dot.classList.remove('connected');
        panel.classList.remove('connected');
    }
}

function updateConnectButton(connected) {
    const btn = document.getElementById('btnConnect');
    const icon = document.getElementById('btnConnectIcon');
    const text = document.getElementById('btnConnectText');

    if (connected) {
        btn.classList.add('connected');
        icon.textContent = '🔌';
        text.textContent = 'Disconnect';
    } else {
        btn.classList.remove('connected');
        icon.textContent = '⚡';
        text.textContent = 'Connect';
    }
}

function updateTelemetry(linear, angular) {
    document.getElementById('linearVel').innerHTML =
        `${linear.toFixed(2)} <small>m/s</small>`;
    document.getElementById('angularVel').innerHTML =
        `${angular.toFixed(1)} <small>°/s</small>`;

    let direction = '— <small>stopped</small>';
    if (linear > 0 && angular === 0) direction = '↑ <small>forward</small>';
    else if (linear < 0 && angular === 0) direction = '↓ <small>backward</small>';
    else if (angular < 0 && linear === 0) direction = '↺ <small>rotate left</small>';
    else if (angular > 0 && linear === 0) direction = '↻ <small>rotate right</small>';
    else if (linear > 0 && angular < 0) direction = '↖ <small>forward-left</small>';
    else if (linear > 0 && angular > 0) direction = '↗ <small>forward-right</small>';
    else if (linear < 0 && angular < 0) direction = '↙ <small>back-left</small>';
    else if (linear < 0 && angular > 0) direction = '↘ <small>back-right</small>';

    document.getElementById('direction').innerHTML = direction;
}

function updateSpeed(value) {
    speedMultiplier = parseFloat(value);
    document.getElementById('speedValue').textContent = `${speedMultiplier.toFixed(1)}x`;
}


// ── Logging ─────────────────────────────────────────────

function addLog(message, type = 'info') {
    const container = document.getElementById('logContainer');
    const entry = document.createElement('div');
    entry.className = `log-entry log-${type}`;

    const time = new Date().toLocaleTimeString('en-US', { hour12: false });
    entry.textContent = `[${time}] ${message}`;

    container.appendChild(entry);
    container.scrollTop = container.scrollHeight;

    // Keep only last 100 entries
    while (container.children.length > 100) {
        container.removeChild(container.firstChild);
    }
}

function clearLog() {
    const container = document.getElementById('logContainer');
    container.innerHTML = '<div class="log-entry log-info">Log cleared.</div>';
}


// ── Mouse/Touch support for on-screen keys ──────────────

document.querySelectorAll('.key[data-key]').forEach(keyEl => {
    const key = keyEl.dataset.key;

    const onDown = (e) => {
        e.preventDefault();
        if (!pressedKeys.has(key)) {
            pressedKeys.add(key);
            activateKey(key);
            updateDirectionIndicator();
            if (isConnected) sendMotionCommand();
        }
    };

    const onUp = (e) => {
        e.preventDefault();
        pressedKeys.delete(key);
        deactivateKey(key);
        updateDirectionIndicator();
        if (isConnected) {
            if (pressedKeys.size === 0) {
                currentLinearVel = 0;
                currentAngularVel = 0;
                sendCommand({ action: 'stop' });
                updateTelemetry(0, 0);
            } else {
                sendMotionCommand();
            }
        }
    };

    // Mouse events
    keyEl.addEventListener('mousedown', onDown);
    keyEl.addEventListener('mouseup', onUp);
    keyEl.addEventListener('mouseleave', onUp);

    // Touch events
    keyEl.addEventListener('touchstart', onDown, { passive: false });
    keyEl.addEventListener('touchend', onUp, { passive: false });
    keyEl.addEventListener('touchcancel', onUp, { passive: false });
});


// ── Enter key on IP input connects ──────────────────────
document.getElementById('robotIp').addEventListener('keydown', (e) => {
    if (e.key === 'Enter') {
        e.preventDefault();
        toggleConnection();
    }
});


// ── Init ────────────────────────────────────────────────
addLog('PuduBot WASD Controller ready', 'info');
addLog('Enter robot IP address and click Connect', 'info');
