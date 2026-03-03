# src/face_locking.py
"""
Closed-Loop Camera-On-Servo Face Tracking System.

Behaviour:
  SCANNING: servo sweeps autonomously (NO_FACE published).
  LOCKED:   servo holds completely still (CENTERED always published).
            The camera simply watches the target until they leave frame.
  LOST:     servo resumes sweeping.

Topic: vision/team355/movement
"""

from __future__ import annotations

import time
import json
from enum import Enum, auto
from pathlib import Path
from typing import Dict, Optional

import cv2
import numpy as np
import paho.mqtt.client as mqtt

try:
    import mediapipe as mp
except Exception as e:
    mp = None

from .haar_5pt import align_face_5pt
from .recognize import HaarFaceMesh5pt, ArcFaceEmbedderONNX, FaceDBMatcher, FaceDet, cosine_distance

mp_face_mesh = mp.solutions.face_mesh

# ─────────────────────────── Config ───────────────────────────────────────────

TARGET_IDENTITY     = "Babou"   # Change to your enrolled name
LOCK_TIMEOUT_FRAMES = 15        # Frames of absence before releasing lock

# How many pixels off-centre counts as "CENTERED"
CENTRED_DEAD_ZONE   = 0.10      # fraction of half-frame width (10%)

# MQTT
MQTT_BROKER          = "157.173.101.159"
MQTT_PORT            = 1883
TEAM_ID              = "team355"
MQTT_TOPIC_MOVEMENT  = f"vision/{TEAM_ID}/movement"
MQTT_TOPIC_HEARTBEAT = f"vision/{TEAM_ID}/heartbeat"

# Action detection thresholds
EAR_BLINK_THRESHOLD   = 0.2
MAR_SMILE_THRESHOLD   = 0.30
SMILE_WIDTH_THRESHOLD = 1.15

HISTORY_DIR = Path("data") / "history"

# Eye & mouth landmark indices
LEFT_EYE_IDXS  = [362, 385, 387, 263, 373, 380]
RIGHT_EYE_IDXS = [33,  160, 158, 133, 153, 144]
MOUTH_IDXS     = [61,  291, 13,  14]


# ─────────────────────────── Helpers ──────────────────────────────────────────

class MovementStatus(str, Enum):
    MOVE_LEFT  = "MOVE_LEFT"
    MOVE_RIGHT = "MOVE_RIGHT"
    CENTERED   = "CENTERED"
    NO_FACE    = "NO_FACE"


def compute_ear(eye_pts: np.ndarray) -> float:
    vert1 = np.linalg.norm(eye_pts[1] - eye_pts[5])
    vert2 = np.linalg.norm(eye_pts[2] - eye_pts[4])
    horiz = np.linalg.norm(eye_pts[0] - eye_pts[3])
    return (vert1 + vert2) / (2.0 * horiz + 1e-6)


def compute_mar(mouth_pts: np.ndarray) -> float:
    vert  = np.linalg.norm(mouth_pts[2] - mouth_pts[3])
    horiz = np.linalg.norm(mouth_pts[0] - mouth_pts[1])
    return vert / (horiz + 1e-6)


def publish_movement(client: Optional[mqtt.Client],
                     status: MovementStatus,
                     confidence: float = 1.0) -> None:
    """Publish a movement message to vision/<team_id>/movement."""
    if not client:
        return
    payload = json.dumps({
        "status":     status.value,
        "confidence": round(confidence, 3),
        "timestamp":  int(time.time()),
    })
    client.publish(MQTT_TOPIC_MOVEMENT, payload)


def publish_heartbeat(client: Optional[mqtt.Client]) -> None:
    if not client:
        return
    payload = json.dumps({
        "node":      "pc",
        "status":    "ONLINE",
        "timestamp": int(time.time()),
    })
    client.publish(MQTT_TOPIC_HEARTBEAT, payload)


def log_action(file_path: Optional[Path], action_type: str, desc: str) -> None:
    if file_path:
        ts = time.strftime("%Y-%m-%d %H:%M:%S")
        with file_path.open("a") as f:
            f.write(f"{ts} - {action_type} - {desc}\n")


def load_db_npz(db_path: Path) -> Dict[str, np.ndarray]:
    if not db_path.exists():
        return {}
    data = np.load(str(db_path), allow_pickle=True)
    return {k: np.asarray(data[k], dtype=np.float32).reshape(-1)
            for k in data.files}


# ─────────────────────────── Main Loop ────────────────────────────────────────

def main():
    db_path = Path("data/db/face_db.npz")
    HISTORY_DIR.mkdir(parents=True, exist_ok=True)

    det      = HaarFaceMesh5pt(min_size=(70, 70), debug=False)
    embedder = ArcFaceEmbedderONNX("models/embedder_arcface.onnx", (112, 112), debug=False)
    db       = load_db_npz(db_path)
    matcher  = FaceDBMatcher(db, dist_thresh=0.61)

    full_mesh = mp_face_mesh.FaceMesh(
        static_image_mode=False,
        max_num_faces=1,
        refine_landmarks=True,
        min_detection_confidence=0.5,
        min_tracking_confidence=0.5,
    )

    # ── MQTT ──
    client = mqtt.Client()
    try:
        client.connect(MQTT_BROKER, MQTT_PORT, 60)
        client.loop_start()
        print(f"[MQTT] Connected to {MQTT_BROKER}  topic={MQTT_TOPIC_MOVEMENT}")
        publish_heartbeat(client)
    except Exception as e:
        print(f"[MQTT] Connection failed: {e}")
        client = None

    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        raise RuntimeError("Camera not available")

    frame_w  = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    frame_cx = frame_w / 2.0
    dead_px  = CENTRED_DEAD_ZONE * frame_cx   # absolute pixel dead-zone

    print(f"[INFO] Tracking '{TARGET_IDENTITY}' | {frame_w}px wide | q=quit r=reload")

    # ── State ──
    locked_face   : Optional[FaceDet] = None
    lock_timeout  : int               = 0
    history_file  : Optional[Path]    = None
    active_actions: Dict[str, float]  = {}

    last_heartbeat = 0.0
    t0, frames, fps = time.time(), 0, None

    while True:
        ok, frame = cap.read()
        if not ok:
            break

        vis = frame.copy()
        now = time.time()

        # FPS
        frames += 1
        dt = now - t0
        if dt >= 1.0:
            fps, frames, t0 = frames / dt, 0, now

        # Periodic heartbeat every 10 s
        if now - last_heartbeat >= 10:
            publish_heartbeat(client)
            last_heartbeat = now

        faces = det.detect(frame, max_faces=5)

        # ══════════════════ SCANNING (no locked face) ════════════════════════
        if locked_face is None:
            publish_movement(client, MovementStatus.NO_FACE, 0.0)

            for f in faces:
                try:
                    aligned, _ = align_face_5pt(frame, f.kps, (112, 112))
                    emb        = embedder.embed(aligned)
                    mr         = matcher.match(emb)
                except Exception:
                    continue

                if mr.name == TARGET_IDENTITY and mr.accepted:
                    locked_face  = f
                    lock_timeout = 0
                    print(f"[LOCK] Target '{TARGET_IDENTITY}' acquired")
                    break

                # Non-target: draw in grey
                cv2.rectangle(vis, (f.x1, f.y1), (f.x2, f.y2), (100, 100, 100), 1)
                cv2.putText(vis, "IGNORED", (f.x1, f.y1 - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (100, 100, 100), 1)

            label = "SCANNING — searching for target"
            cv2.putText(vis, label, (10, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 200, 255), 2)

        # ══════════════════ LOCKED ════════════════════════════════════════════
        else:
            # Re-identify closest face to last known position
            if faces:
                prev_cx = (locked_face.x1 + locked_face.x2) / 2.0
                prev_cy = (locked_face.y1 + locked_face.y2) / 2.0
                dists   = [
                    np.linalg.norm(((f.x1+f.x2)/2 - prev_cx,
                                    (f.y1+f.y2)/2 - prev_cy))
                    for f in faces
                ]
                candidate = faces[int(np.argmin(dists))]

                try:
                    aligned, _ = align_face_5pt(frame, candidate.kps, (112, 112))
                    emb        = embedder.embed(aligned)
                    mr         = matcher.match(emb)
                    is_target  = mr.name == TARGET_IDENTITY
                except Exception:
                    is_target = False

                if is_target or lock_timeout < LOCK_TIMEOUT_FRAMES:
                    locked_face  = candidate
                    lock_timeout = 0 if is_target else lock_timeout + 1
                else:
                    locked_face = None
            else:
                lock_timeout += 1
                if lock_timeout >= LOCK_TIMEOUT_FRAMES:
                    locked_face = None

            # ── Target lost → drop to SCANNING ──
            if locked_face is None:
                lock_timeout = 0
                if history_file:
                    log_action(history_file, "lock released", "Target left frame")
                    history_file = None
                print("[SCAN] Target lost — resuming search")
                publish_movement(client, MovementStatus.NO_FACE, 0.0)
                continue

            # ── When locked: hold servo still, just watch ──
            # Always publish CENTERED so the ESP8266 stops sweeping and holds.
            # We compute the visual offset only for the HUD display.
            cx     = (locked_face.x1 + locked_face.x2) / 2.0
            offset = cx - frame_cx   # for display only
            publish_movement(client, MovementStatus.CENTERED, 1.0)

            # HUD label shows real offset for debugging
            offset_pct = (offset / frame_cx) * 100
            hud_colour = (0, 200, 0)
            hud = f"LOCKED — holding  offset={offset_pct:+.0f}%"
            cv2.rectangle(vis, (locked_face.x1, locked_face.y1),
                          (locked_face.x2, locked_face.y2), (0, 255, 0), 3)
            cv2.putText(vis, f"LOCKED: {TARGET_IDENTITY}",
                        (locked_face.x1, locked_face.y1 - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            cv2.line(vis, (int(cx), locked_face.y1),
                     (int(cx), locked_face.y2), (0, 255, 0), 1)
            cv2.putText(vis, hud, (10, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.75, hud_colour, 2)

            # ── FaceMesh actions ──
            rx1, ry1, rx2, ry2 = (locked_face.x1, locked_face.y1,
                                   locked_face.x2, locked_face.y2)
            roi     = frame[ry1:ry2, rx1:rx2]
            rgb_roi = cv2.cvtColor(roi, cv2.COLOR_BGR2RGB)
            res     = full_mesh.process(rgb_roi)

            if res.multi_face_landmarks:
                lm   = res.multi_face_landmarks[0].landmark
                H, W = roi.shape[:2]
                pts  = np.array([[lm[i].x*W + rx1, lm[i].y*H + ry1]
                                  for i in range(len(lm))])

                ear = (compute_ear(pts[LEFT_EYE_IDXS]) +
                       compute_ear(pts[RIGHT_EYE_IDXS])) / 2.0
                if ear < EAR_BLINK_THRESHOLD:
                    log_action(history_file, "eye blink", f"EAR:{ear:.2f}")
                    active_actions["BLINK"] = now + 0.5

                mar               = compute_mar(pts[MOUTH_IDXS])
                eye_dist          = np.linalg.norm(pts[33] - pts[263])
                mouth_width       = np.linalg.norm(pts[61] - pts[291])
                smile_width_ratio = mouth_width / (eye_dist + 1e-6)
                mouth_center_y    = (pts[0][1] + pts[17][1]) / 2.0
                corner_y          = (pts[61][1] + pts[291][1]) / 2.0
                smile_curve       = mouth_center_y - corner_y

                is_smiling, reason = False, ""
                if mar > MAR_SMILE_THRESHOLD:
                    is_smiling, reason = True, f"MAR:{mar:.2f}"
                elif smile_width_ratio > SMILE_WIDTH_THRESHOLD:
                    is_smiling, reason = True, f"Width:{smile_width_ratio:.2f}"
                elif smile_curve > 5.0:
                    is_smiling, reason = True, f"Curve:{smile_curve:.1f}"

                if is_smiling:
                    log_action(history_file, "smile", reason)
                    active_actions["SMILE"] = now + 1.0

            # Open history file on first lock frame
            if history_file is None:
                ts           = time.strftime("%Y%m%d%H%M%S")
                history_file = HISTORY_DIR / f"{TARGET_IDENTITY.lower()}_history_{ts}.txt"
                log_action(history_file, "lock started", "Target acquired")

        # ── Overlay active actions ──
        y_off = 60
        for action, expiry in list(active_actions.items()):
            if now < expiry:
                cv2.putText(vis, action, (10, y_off),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.1, (0, 255, 255), 3)
                y_off += 40
            else:
                del active_actions[action]

        if fps:
            cv2.putText(vis, f"fps={fps:.0f}",
                        (frame_w - 90, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

        cv2.imshow("Face Tracker", vis)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        elif key == ord("r"):
            matcher.reload_from(db_path)
            print("[DB] Reloaded")

    cap.release()
    cv2.destroyAllWindows()
    if client:
        client.loop_stop()
        client.disconnect()


if __name__ == "__main__":
    main()