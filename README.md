# Distributed Vision-Control System — Phase 2
**Course:** Intelligent Robotics | **Team:** `team355`

---

## Architecture

```
PC (Vision Node)          MQTT Broker (VPS)         ESP8266 (Edge)
[ face_locking.py ]  →   [ 157.173.101.159:1883 ]  →  [ esp8266_servo.ino ]
        ↓                         ↓
vision/team355/movement   [ ws_relay.py (VPS) ]
                                  ↓ WebSocket :9002
                          [ Browser / Dashboard ]
```

**Golden Rule:** Vision computes → MQTT carries → ESP8266 actuates → Backend relays → Browser displays.

---

## Component Overview

| Component | File | Role |
|---|---|---|
| Vision Engine | `src/face_locking.py` | Faces → MQTT states |
| Edge Controller | `src/esp8266_servo/esp8266_servo.ino` | MQTT → Servo |
| Backend Relay | `dashboard/ws_relay.py` | MQTT → WebSocket |
| Dashboard | `dashboard/index.html` | WebSocket → Display |

---

## MQTT Topics

| Topic | Publisher | Payload |
|---|---|---|
| `vision/team355/movement` | PC | `{"status":"MOVE_LEFT","confidence":0.87,"timestamp":1730000000}` |
| `vision/team355/heartbeat` | PC | `{"node":"pc","status":"ONLINE","timestamp":...}` |

**Status values:** `MOVE_LEFT` · `MOVE_RIGHT` · `CENTERED` · `NO_FACE`

---

## Setup

### Prerequisites
- Python 3.11+, Arduino IDE
- Hardware: ESP8266, Servo Motor, Webcam (mounted on servo)

### 1. PC — Vision Engine

```bash
python -m venv .venv
.venv\Scripts\activate
pip install opencv-python numpy onnxruntime mediapipe==0.10.21 paho-mqtt

# Download ArcFace model
curl -L -o models/embedder_arcface.onnx \
  "https://github.com/yakhyo/facial-analysis/releases/download/v0.0.1/w600k_r50.onnx"

# Enroll target face
python src/enroll.py

# Run
python src/face_locking.py
```

### 2. ESP8266 — Servo Controller

1. Open `src/esp8266_servo/esp8266_servo.ino` in Arduino IDE.
2. Set `WIFI_SSID` and `WIFI_PASSWORD`.
3. Install libraries: **PubSubClient**, **ArduinoJson**.
4. Select board: `NodeMCU 1.0`.
5. Upload and open Serial Monitor (115200 baud).

**Wiring:**

| Servo Wire | ESP8266 Pin |
|---|---|
| Black/Brown (GND) | `GND` |
| Red (VCC) | `VIN` (5V) |
| Orange/Yellow (Signal) | `D5` |

### 3. VPS — WebSocket Relay

SSH into the VPS and run once:
```bash
pip install paho-mqtt websockets

# Upload ws_relay.py first (from local machine):
scp dashboard/ws_relay.py user355@157.173.101.159:~/site/

# Then on VPS:
nohup python3 ~/site/ws_relay.py >> ~/site/relay.log 2>&1 &
```

### 4. Dashboard

Upload and serve `dashboard/index.html`:
```bash
scp dashboard/index.html user355@157.173.101.159:~/site/

# On VPS (if not already running):
nohup python3 -m http.server 8888 --directory ~/site >> ~/site/http.log 2>&1 &
```

Open: `http://157.173.101.159:8888`

---

## System Behaviour

| PC State | MQTT Published | ESP8266 Action |
|---|---|---|
| No target found | `NO_FACE` | Autonomous pendulum sweep |
| Face left of centre | `MOVE_LEFT` | Decrement angle by step |
| Face right of centre | `MOVE_RIGHT` | Increment angle by step |
| Face centred | `CENTERED` | Hold position |
| Target leaves frame | `NO_FACE` | Resume sweep |

---

## Tuning

| Parameter | File | Default | Effect |
|---|---|---|---|
| `CENTRED_DEAD_ZONE` | `face_locking.py` | `0.10` | Fraction of frame treated as "centered" |
| `LOCK_TIMEOUT_FRAMES` | `face_locking.py` | `15` | Frames before releasing lock |
| `STEP_MOVE` | `esp8266_servo.ino` | `4°` | Servo step per MOVE command |
| `STEP_SWEEP` | `esp8266_servo.ino` | `2°` | Servo step during sweep |
| `SWEEP_INTERVAL_MS` | `esp8266_servo.ino` | `40ms` | Sweep update rate |
