#!/usr/bin/env python3
"""
VPS WebSocket Relay — vision/team355
=====================================
Architecture role: Backend API Service

- Subscribes to MQTT topic:  vision/team355/movement
- Pushes every message to all connected WebSocket browsers
- Browsers MUST connect here (ws://157.173.101.159:9002)
  and MUST NOT connect to MQTT directly.

Run on VPS:
  pip install paho-mqtt websockets
  nohup python3 ws_relay.py >> ~/site/relay.log 2>&1 &

Stop:
  pkill -f ws_relay.py
"""

import asyncio
import json
import threading
import time
import paho.mqtt.client as mqtt
import websockets

# ── Config ──
MQTT_BROKER  = "157.173.101.159"
MQTT_PORT    = 1883
TEAM_ID      = "team355"
TOPICS       = [
    f"vision/{TEAM_ID}/movement",
    f"vision/{TEAM_ID}/heartbeat",
]
WS_PORT      = 9002

# ── Shared state ──
connected_browsers: set = set()
loop: asyncio.AbstractEventLoop = None


async def ws_handler(websocket):
    """Register a browser client and keep the connection alive."""
    connected_browsers.add(websocket)
    addr = websocket.remote_address
    print(f"[WS] Browser connected from {addr} — total={len(connected_browsers)}")
    try:
        await websocket.wait_closed()
    finally:
        connected_browsers.discard(websocket)
        print(f"[WS] Browser disconnected {addr} — total={len(connected_browsers)}")


def broadcast(payload: str):
    """Thread-safe broadcast to all connected browsers."""
    if not connected_browsers or loop is None:
        return

    async def _send_all():
        dead = set()
        for ws in list(connected_browsers):
            try:
                await ws.send(payload)
            except Exception:
                dead.add(ws)
        connected_browsers.difference_update(dead)

    asyncio.run_coroutine_threadsafe(_send_all(), loop)


# ── MQTT callbacks ──
def on_message(client, userdata, msg):
    try:
        data = json.loads(msg.payload.decode())
    except Exception:
        data = {"raw": msg.payload.decode()}

    data["topic"] = msg.topic
    payload = json.dumps(data)
    print(f"[MQTT] {msg.topic} → {payload}")
    broadcast(payload)


def mqtt_thread():
    client = mqtt.Client()
    client.on_message = on_message
    client.connect(MQTT_BROKER, MQTT_PORT, 60)
    for topic in TOPICS:
        client.subscribe(topic)
        print(f"[MQTT] Subscribed to {topic}")
    client.loop_forever()


# ── Main ──
async def main():
    global loop
    loop = asyncio.get_running_loop()

    # Start MQTT subscriber in a background thread
    t = threading.Thread(target=mqtt_thread, daemon=True)
    t.start()

    print(f"[WS] WebSocket relay listening on ws://0.0.0.0:{WS_PORT}")
    async with websockets.serve(ws_handler, "0.0.0.0", WS_PORT):
        await asyncio.Future()   # run forever


if __name__ == "__main__":
    asyncio.run(main())
