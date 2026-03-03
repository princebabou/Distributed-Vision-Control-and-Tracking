/*
 * ESP8266 Servo Controller — Closed-Loop Face Tracking
 * Team: team355
 *
 * Subscribes to:  vision/team355/movement
 * Payload keys:   status (string), confidence (float), timestamp (int)
 *
 * Behaviour:
 *   NO_FACE    → sweep servo back-and-forth until target found
 *   MOVE_LEFT  → decrement servo angle (turn left)
 *   MOVE_RIGHT → increment servo angle (turn right)
 *   CENTERED   → hold position
 *
 * Note: MicroPython is recommended by the instructor. This Arduino
 *       implementation is functionally equivalent and provided for
 *       teams using the Arduino IDE toolchain.
 *
 * Libraries required:
 *   PubSubClient (Nick O'Leary)
 *   ArduinoJson  (Benoit Blanchon)
 */

#include <ESP8266WiFi.h>
#include <PubSubClient.h>
#include <Servo.h>
#include <ArduinoJson.h>

// ─── WiFi — UPDATE BEFORE FLASHING ──────────────────────────────────────────
const char* WIFI_SSID     = "God-Only-Knows";
const char* WIFI_PASSWORD = "Arlene+250";

// ─── MQTT ────────────────────────────────────────────────────────────────────
const char* MQTT_SERVER   = "157.173.101.159";
const int   MQTT_PORT     = 1883;
const char* TOPIC_IN      = "vision/team355/movement";
const char* TOPIC_HB      = "vision/team355/heartbeat";

// ─── Servo ───────────────────────────────────────────────────────────────────
const int SERVO_PIN       = 14;  // GPIO14 = D5 on NodeMCU. Change to 2 (D4) if needed.
const int SERVO_MIN       = 10;
const int SERVO_MAX       = 170;
const int SERVO_START     = 90;

// Movement step sizes (degrees per MQTT message)
const int STEP_MOVE       = 2;    // Step when MOVE_LEFT / MOVE_RIGHT received (smooth follow)
const int STEP_SWEEP      = 2;    // Step during NO_FACE autonomous sweep

WiFiClient   espClient;
PubSubClient mqttClient(espClient);
Servo        myServo;

int  currentAngle   = SERVO_START;
int  sweepDir       = 1;          // +1 = increasing, -1 = decreasing

// Last received status
String lastStatus    = "NO_FACE";
float  lastConfidence= 0.0;

// ─── WiFi Setup ──────────────────────────────────────────────────────────────
void setup_wifi() {
  delay(10);
  Serial.print("[WiFi] Connecting to ");
  Serial.println(WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("[WiFi] Connected — IP: ");
  Serial.println(WiFi.localIP());
}

// ─── Servo Helper ────────────────────────────────────────────────────────────
void setAngle(int angle) {
  currentAngle = constrain(angle, SERVO_MIN, SERVO_MAX);
  myServo.write(currentAngle);
}

// ─── MQTT Callback ───────────────────────────────────────────────────────────
void callback(char* topic, byte* payload, unsigned int length) {
  String msg;
  for (unsigned int i = 0; i < length; i++) msg += (char)payload[i];

  DynamicJsonDocument doc(256);
  if (deserializeJson(doc, msg)) {
    Serial.println("[MQTT] JSON parse error");
    return;
  }

  const char* status = doc["status"] | "NO_FACE";
  lastStatus     = String(status);
  lastConfidence = doc["confidence"] | 0.0f;

  Serial.print("[MQTT] status=");
  Serial.print(lastStatus);
  Serial.print("  conf=");
  Serial.print(lastConfidence, 2);
  Serial.print("  angle_before=");
  Serial.println(currentAngle);

  if (lastStatus == "MOVE_LEFT") {
    setAngle(currentAngle - STEP_MOVE);
  } else if (lastStatus == "MOVE_RIGHT") {
    setAngle(currentAngle + STEP_MOVE);
  } else if (lastStatus == "CENTERED") {
    // Hold — no change
  }
  // NO_FACE is handled in loop() via autonomous sweep
}

// ─── MQTT Reconnect ──────────────────────────────────────────────────────────
void reconnect() {
  String clientId = "ESP8266-T355-" + WiFi.macAddress();
  clientId.replace(":", "");

  while (!mqttClient.connected()) {
    Serial.print("[MQTT] Connecting as ");
    Serial.print(clientId);
    if (mqttClient.connect(clientId.c_str())) {
      Serial.println(" — OK");
      mqttClient.subscribe(TOPIC_IN);
    } else {
      Serial.print(" — failed rc=");
      Serial.print(mqttClient.state());
      Serial.println("  retry in 5s");
      delay(5000);
    }
  }
}

// ─── Setup ───────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  myServo.attach(SERVO_PIN);
  setAngle(SERVO_START);

  setup_wifi();
  mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
  mqttClient.setCallback(callback);
  Serial.println("[INFO] ESP8266 ready — waiting for MQTT commands");
}

// ─── Loop ────────────────────────────────────────────────────────────────────
unsigned long lastSweepMs = 0;
const unsigned long SWEEP_INTERVAL_MS = 40;   // ms between sweep steps (≈25 Hz)

void loop() {
  if (!mqttClient.connected()) reconnect();
  mqttClient.loop();

  // Autonomous sweep when no face is detected
  if (lastStatus == "NO_FACE") {
    unsigned long now = millis();
    if (now - lastSweepMs >= SWEEP_INTERVAL_MS) {
      lastSweepMs = now;

      currentAngle += sweepDir * STEP_SWEEP;
      if (currentAngle >= SERVO_MAX) {
        currentAngle = SERVO_MAX;
        sweepDir = -1;
      } else if (currentAngle <= SERVO_MIN) {
        currentAngle = SERVO_MIN;
        sweepDir = 1;
      }
      myServo.write(currentAngle);
    }
  }
}
