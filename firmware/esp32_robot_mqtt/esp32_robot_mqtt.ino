/*
 * Firmware del robot (ESP32 DevKit V1)
 *
 * Controlado por el control remoto de mano (firmware/remote_control_mqtt) mediante MQTT.
 * Consulta firmware/remote_control_mqtt/README.md para ver el contrato completo.
 *
 * Suscripciones:
 *   equipo1/robot/command  {"command":"DRIVE","left":-255..255,"right":-255..255,...,"seq":n}  (10 Hz)
 *                  {"command":"STOP","seq":n}
 *                  {"command":"PATROL","seq":n}
 *   equipo1/robot/camera   {"pan":-255..255,"tilt":-255..255}   (velocidades, integradas en los ángulos de los servos)
 *                  {"command":"CENTER"}
 * Publicaciones:
 *   equipo1/robot/response   {"ok","state","detail","left","right","patrol","uptimeMs"} al cambiar + cada 2 s
 *   equipo1/robot/telemetry  {"sensor":"ultrasonic_distance","unit":"cm","valid","value"} a 5 Hz
 *                    {"sensor":"gas","unit":"raw","valid","value","voltage"} a 1 Hz
 *
 * Seguridad:
 *   - Dead-man: los motores se detienen si no llega ningún equipo1/robot/command durante DEADMAN_MS.
 *   - Los motores se detienen cuando se pierde la conexión Wi-Fi o MQTT.
 *   - El avance se bloquea mientras haya un obstáculo a menos de OBSTACLE_STOP_CM.
 *   - PATROL avanza en línea recta, gira a la derecha ante cada obstáculo y repite hasta
 *     que se cancela; nunca avanza sin una lectura ultrasónica reciente.
 *   - Los cambios de velocidad se aplican en rampa para limitar picos de corriente (brownouts).
 *
 * Bibliotecas: PubSubClient, ArduinoJson 7.x, ESP32Servo, wifi_secrets (compartida).
 * Todo funciona con millis(); loop() nunca llama a delay().
 */

#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <ESP32Servo.h>

#include <wifi_secrets.h>

// ======================================
// 1. RED
// ======================================

const char* MQTT_SERVER = "broker.hivemq.com";
const uint16_t MQTT_PORT = 1883;

const char* TOPIC_CMD = "equipo1/robot/command";
const char* TOPIC_CAMERA = "equipo1/robot/camera";
const char* TOPIC_RESPONSE = "equipo1/robot/response";
const char* TOPIC_TELEMETRY = "equipo1/robot/telemetry";

const uint32_t WIFI_RETRY_MS = 5000;
const uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;
const uint32_t MQTT_RETRY_MS = 3000;

// ======================================
// 2. PINES
// ======================================

// Servos de la cámara
const uint8_t PIN_SERVO_PAN = 18;   // servo1
const uint8_t PIN_SERVO_TILT = 19;  // servo2

// Ultrasónico HC-SR04
const uint8_t PIN_TRIG = 23;
const uint8_t PIN_ECHO = 22;

// L298N: canal A (2 motores en paralelo) y canal B (2 motores en paralelo)
const uint8_t PIN_ENA = 26;
const uint8_t PIN_IN1 = 27;
const uint8_t PIN_IN2 = 14;
const uint8_t PIN_IN3 = 13;
const uint8_t PIN_IN4 = 16;
const uint8_t PIN_ENB = 17;

// Sensor de gas MQ (ADC1, funciona con el Wi-Fi encendido). Máximo 3.3 V en el pin.
const uint8_t PIN_MQ = 34;

// ======================================
// 3. AJUSTES
// ======================================

// Orientación del cableado. Si el robot avanza en reversa, invierte INVERT_*.
// Si el giro sale reflejado (joystick a la derecha gira a la izquierda), invierte LEFT_IS_CHANNEL_A.
const bool LEFT_IS_CHANNEL_A = true;
const bool INVERT_CHANNEL_A = false;
const bool INVERT_CHANNEL_B = false;

// Los comandos con |valor| <= DEADBAND se tratan como 0. Por encima, el PWM empieza en
// MIN_PWM para que los motores no zumben sin moverse con poca inclinación del joystick.
const int DRIVE_DEADBAND = 12;
const int MIN_PWM = 90;

// Rampa: cambio máximo de PWM por MOTOR_UPDATE_MS (0 -> 255 en ~60 ms).
const uint32_t MOTOR_UPDATE_MS = 10;
const int RAMP_STEP = 45;

// Dead-man: detenerse si el control remoto deja de transmitir (envía DRIVE a 10 Hz).
const uint32_t DEADMAN_MS = 500;
// Tras este tiempo sin mensajes se acepta cualquier seq (el control remoto se reinició).
const uint32_t SEQ_RESET_GAP_MS = 1000;

// Protección contra obstáculos
const bool OBSTACLE_GUARD = true;
const float OBSTACLE_STOP_CM = 20.0f;
const uint32_t DISTANCE_FRESH_MS = 500;

// Ultrasónico
const uint32_t ULTRASONIC_INTERVAL_MS = 200;
const uint32_t ULTRASONIC_TIMEOUT_US = 12000;  // ~2 m, mantiene corta la lectura bloqueante
const float ULTRASONIC_MAX_CM = 200.0f;

// Gas
const uint32_t GAS_INTERVAL_MS = 1000;
const int GAS_SAMPLES = 8;

// Servos de la cámara
const uint32_t CAMERA_UPDATE_MS = 20;
const uint32_t CAMERA_RATE_TIMEOUT_MS = 300;  // la velocidad cae a 0 si dejan de llegar mensajes
const float CAMERA_MAX_DEG_PER_S = 90.0f;     // con el joystick a fondo
const int CAMERA_RATE_DEADBAND = 15;
const bool INVERT_PAN = false;
const bool INVERT_TILT = false;
const float PAN_MIN = 0, PAN_MAX = 180, PAN_CENTER = 90;
const float TILT_MIN = 30, TILT_MAX = 150, TILT_CENTER = 90;

// Latido de estado en equipo1/robot/response
const uint32_t STATUS_HEARTBEAT_MS = 2000;

// ======================================
// 4. RUTINA DE PATRULLA (avanzar hasta un obstáculo, girar a la derecha, repetir)
// ======================================

const int PATROL_SPEED = 180;
const uint32_t PATROL_TURN_MS = 650;   // giro a la derecha; ajustar sobre el piso real
// Mayor que ULTRASONIC_INTERVAL_MS, para que exista una lectura reciente tras cada giro.
const uint32_t PATROL_PAUSE_MS = 400;

enum PatrolPhase {
  PATROL_FORWARD,       // avanzar recto mientras una lectura reciente indique que el camino está libre
  PATROL_PAUSE_BEFORE,  // detenerse antes de girar
  PATROL_TURN,          // girar a la derecha sobre su eje
  PATROL_PAUSE_AFTER,   // detenerse y dejar que el ultrasónico tome una nueva lectura
};

// ======================================
// 5. ESTADO
// ======================================

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
Servo servoPan;
Servo servoTilt;

// Comandos de manejo (-255..255): solicitados por el control remoto / la patrulla
int targetLeft = 0;
int targetRight = 0;
// Valores con rampa realmente aplicados
int appliedLeft = 0;
int appliedRight = 0;
bool obstacleBlocked = false;

unsigned long lastCommandMs = 0;
bool commandSeen = false;
uint32_t lastSeq = 0;
bool haveSeq = false;

bool patrolActive = false;
PatrolPhase patrolPhase = PATROL_FORWARD;
unsigned long patrolPhaseStartedMs = 0;
bool patrolWaitingSensor = false;

float distanceCm = 0;
bool distanceValid = false;
unsigned long distanceAtMs = 0;

float panAngle = PAN_CENTER;
float tiltAngle = TILT_CENTER;
int panRate = 0;
int tiltRate = 0;
unsigned long lastCameraMsgMs = 0;
int writtenPan = -1;
int writtenTilt = -1;

String lastPublishedState = "";
unsigned long lastStatusMs = 0;

unsigned long lastMotorUpdateMs = 0;
unsigned long lastCameraUpdateMs = 0;
unsigned long lastUltrasonicMs = 0;
unsigned long lastGasMs = 0;

unsigned long lastWifiAttemptMs = 0;
unsigned long wifiAttemptStartedMs = 0;
unsigned long lastMqttAttemptMs = 0;
bool wifiAttemptActive = false;
bool wasWiFiConnected = false;

// ======================================
// 6. MOTORES
// ======================================

int shapePwm(int magnitude) {
  if (magnitude <= DRIVE_DEADBAND) return 0;
  return map(magnitude, DRIVE_DEADBAND + 1, 255, MIN_PWM, 255);
}

void driveChannel(uint8_t en, uint8_t in1, uint8_t in2, bool invert, int command) {
  int pwm = shapePwm(abs(command));

  if (pwm == 0) {
    analogWrite(en, 0);
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    return;
  }

  bool forward = (command > 0) != invert;
  digitalWrite(in1, forward ? HIGH : LOW);
  digitalWrite(in2, forward ? LOW : HIGH);
  analogWrite(en, pwm);
}

void applyMotors(int left, int right) {
  int a = LEFT_IS_CHANNEL_A ? left : right;
  int b = LEFT_IS_CHANNEL_A ? right : left;
  driveChannel(PIN_ENA, PIN_IN1, PIN_IN2, INVERT_CHANNEL_A, a);
  driveChannel(PIN_ENB, PIN_IN3, PIN_IN4, INVERT_CHANNEL_B, b);
}

// Paro inmediato, sin rampa.
void hardStopMotors() {
  targetLeft = targetRight = 0;
  appliedLeft = appliedRight = 0;
  applyMotors(0, 0);
}

int rampToward(int current, int target) {
  int delta = constrain(target - current, -RAMP_STEP, RAMP_STEP);
  return current + delta;
}

// Un eco válido medido dentro de DISTANCE_FRESH_MS.
bool distanceFresh() {
  return distanceValid && millis() - distanceAtMs < DISTANCE_FRESH_MS;
}

bool obstacleAhead() {
  return OBSTACLE_GUARD && distanceFresh() && distanceCm < OBSTACLE_STOP_CM;
}

void updateMotors() {
  if (millis() - lastMotorUpdateMs < MOTOR_UPDATE_MS) return;
  lastMotorUpdateMs = millis();

  int left = targetLeft;
  int right = targetRight;

  // Bloquea el avance neto cerca de un obstáculo; girar sobre el eje y retroceder siguen permitidos.
  obstacleBlocked = obstacleAhead() && (left + right) > 0;
  if (obstacleBlocked) {
    left = 0;
    right = 0;
  }

  int newLeft = rampToward(appliedLeft, left);
  int newRight = rampToward(appliedRight, right);

  if (newLeft != appliedLeft || newRight != appliedRight) {
    appliedLeft = newLeft;
    appliedRight = newRight;
    applyMotors(appliedLeft, appliedRight);
  }
}

// ======================================
// 7. REPORTE DE ESTADO
// ======================================

void publishStatus(const char* state, const char* detail = nullptr) {
  JsonDocument doc;
  doc["ok"] = strcmp(state, "ERROR") != 0;
  doc["state"] = state;
  if (detail) doc["detail"] = detail;
  doc["left"] = targetLeft;
  doc["right"] = targetRight;
  doc["patrol"] = patrolActive;
  doc["uptimeMs"] = millis();

  char buffer[256];
  size_t n = serializeJson(doc, buffer, sizeof(buffer));

  if (mqtt.connected()) {
    mqtt.publish(TOPIC_RESPONSE, (const uint8_t*)buffer, n, false);
  }

  lastPublishedState = state;
  lastStatusMs = millis();
  Serial.println(buffer);
}

const char* currentState() {
  if (obstacleBlocked) return "OBSTACLE";
  if (patrolActive) return "PATROL";
  if (targetLeft != 0 || targetRight != 0) return "DRIVE";
  return "IDLE";
}

// Publica cuando cambia el estado, además de un latido lento.
void updateStatus() {
  const char* state = currentState();
  bool changed = lastPublishedState != state;
  bool heartbeat = millis() - lastStatusMs >= STATUS_HEARTBEAT_MS;
  if (changed || heartbeat) {
    publishStatus(state);
  }
}

void stopRobot(const char* state, const char* detail) {
  patrolActive = false;
  hardStopMotors();
  publishStatus(state, detail);
}

// ======================================
// 8. PATRULLA
// ======================================

void setPatrolPhase(PatrolPhase phase) {
  patrolPhase = phase;
  patrolPhaseStartedMs = millis();
  if (phase == PATROL_TURN) {
    targetLeft = PATROL_SPEED;    // izquierda adelante, derecha atrás = giro a la derecha
    targetRight = -PATROL_SPEED;
  } else {
    targetLeft = 0;               // PATROL_FORWARD fija su velocidad en updatePatrol()
    targetRight = 0;
  }
}

void startPatrol() {
  patrolActive = true;
  patrolWaitingSensor = false;
  setPatrolPhase(PATROL_FORWARD);
  publishStatus("PATROL", "Patrulla iniciada");
}

// Se ejecuta hasta que la cancela el joystick, STOP o el tiempo límite del dead-man.
void updatePatrol() {
  if (!patrolActive) return;
  uint32_t elapsed = millis() - patrolPhaseStartedMs;

  switch (patrolPhase) {
    case PATROL_FORWARD: {
      // Sin eco (nada dentro del rango o un sensor defectuoso): nunca avanzar a ciegas.
      bool waiting = !distanceFresh();
      if (waiting != patrolWaitingSensor) {
        patrolWaitingSensor = waiting;
        publishStatus("PATROL", waiting ? "Esperando lectura ultrasónica" : "Lectura ultrasónica OK");
      }
      if (waiting) {
        targetLeft = 0;
        targetRight = 0;
      } else if (obstacleAhead()) {
        setPatrolPhase(PATROL_PAUSE_BEFORE);
      } else {
        targetLeft = PATROL_SPEED;
        targetRight = PATROL_SPEED;
      }
      break;
    }
    case PATROL_PAUSE_BEFORE:
      if (elapsed >= PATROL_PAUSE_MS) setPatrolPhase(PATROL_TURN);
      break;
    case PATROL_TURN:
      if (elapsed >= PATROL_TURN_MS) setPatrolPhase(PATROL_PAUSE_AFTER);
      break;
    case PATROL_PAUSE_AFTER:
      // De vuelta a FORWARD; si el camino sigue bloqueado, vuelve a girar a la derecha.
      if (elapsed >= PATROL_PAUSE_MS) setPatrolPhase(PATROL_FORWARD);
      break;
  }
}

// ======================================
// 9. MENSAJES MQTT
// ======================================

// Devuelve false si el mensaje es más antiguo que el último aceptado.
bool acceptSeq(JsonDocument& doc, unsigned long now) {
  if (!doc["seq"].is<uint32_t>()) return true;

  uint32_t seq = doc["seq"].as<uint32_t>();
  bool longGap = !commandSeen || now - lastCommandMs > SEQ_RESET_GAP_MS;

  if (haveSeq && !longGap && seq <= lastSeq) return false;

  lastSeq = seq;
  haveSeq = true;
  return true;
}

void handleCommand(JsonDocument& doc) {
  if (!doc["command"].is<const char*>()) {
    publishStatus("ERROR", "Falta el texto \"command\"");
    return;
  }

  unsigned long now = millis();
  if (!acceptSeq(doc, now)) return;

  lastCommandMs = now;
  commandSeen = true;

  String command = doc["command"].as<const char*>();
  command.toUpperCase();

  if (command == "DRIVE") {
    int left = constrain(doc["left"] | 0, -255, 255);
    int right = constrain(doc["right"] | 0, -255, 255);
    bool idle = abs(left) <= DRIVE_DEADBAND && abs(right) <= DRIVE_DEADBAND;

    if (patrolActive) {
      if (idle) return;  // con el joystick centrado la patrulla sigue en marcha
      patrolActive = false;
      publishStatus("DRIVE", "Patrulla cancelada por el joystick");
    }

    targetLeft = idle ? 0 : left;
    targetRight = idle ? 0 : right;
  }
  else if (command == "STOP") {
    stopRobot("STOP", "Botón de paro");
  }
  else if (command == "PATROL") {
    if (!patrolActive) startPatrol();
  }
  else {
    String detail = "Comando desconocido: " + command;
    publishStatus("ERROR", detail.c_str());
  }
}

void handleCamera(JsonDocument& doc) {
  lastCameraMsgMs = millis();

  if (doc["command"].is<const char*>()) {
    String command = doc["command"].as<const char*>();
    command.toUpperCase();
    if (command == "CENTER") {
      panRate = tiltRate = 0;
      panAngle = PAN_CENTER;
      tiltAngle = TILT_CENTER;
    }
    return;
  }

  int pan = constrain(doc["pan"] | 0, -255, 255);
  int tilt = constrain(doc["tilt"] | 0, -255, 255);
  panRate = abs(pan) <= CAMERA_RATE_DEADBAND ? 0 : pan;
  tiltRate = abs(tilt) <= CAMERA_RATE_DEADBAND ? 0 : tilt;
}

void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  JsonDocument doc;
  DeserializationError error = deserializeJson(doc, payload, length);

  if (error || !doc.is<JsonObject>()) {
    publishStatus("ERROR", "El payload debe ser un objeto JSON");
    return;
  }

  if (strcmp(topic, TOPIC_CMD) == 0) {
    handleCommand(doc);
  }
  else if (strcmp(topic, TOPIC_CAMERA) == 0) {
    handleCamera(doc);
  }
}

// ======================================
// 10. SERVOS DE LA CÁMARA
// ======================================

void writeServos() {
  int pan = (int)roundf(panAngle);
  int tilt = (int)roundf(tiltAngle);
  if (pan != writtenPan) {
    servoPan.write(pan);
    writtenPan = pan;
  }
  if (tilt != writtenTilt) {
    servoTilt.write(tilt);
    writtenTilt = tilt;
  }
}

void updateCamera() {
  unsigned long now = millis();
  unsigned long dt = now - lastCameraUpdateMs;
  if (dt < CAMERA_UPDATE_MS) return;
  lastCameraUpdateMs = now;

  if (now - lastCameraMsgMs > CAMERA_RATE_TIMEOUT_MS) {
    panRate = tiltRate = 0;
  }

  float seconds = dt / 1000.0f;
  float panStep = panRate / 255.0f * CAMERA_MAX_DEG_PER_S * seconds;
  float tiltStep = tiltRate / 255.0f * CAMERA_MAX_DEG_PER_S * seconds;

  panAngle = constrain(panAngle + (INVERT_PAN ? -panStep : panStep), PAN_MIN, PAN_MAX);
  tiltAngle = constrain(tiltAngle + (INVERT_TILT ? -tiltStep : tiltStep), TILT_MIN, TILT_MAX);

  writeServos();
}

// ======================================
// 11. SENSORES / TELEMETRÍA
// ======================================

bool readUltrasonic(float& cm) {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  unsigned long durationUs = pulseIn(PIN_ECHO, HIGH, ULTRASONIC_TIMEOUT_US);
  if (durationUs == 0) return false;

  cm = durationUs * 0.0343f / 2.0f;
  return cm > 0 && cm <= ULTRASONIC_MAX_CM;
}

void publishJson(const char* topic, JsonDocument& doc) {
  if (!mqtt.connected()) return;
  char buffer[256];
  size_t n = serializeJson(doc, buffer, sizeof(buffer));
  mqtt.publish(topic, (const uint8_t*)buffer, n, false);
}

void updateUltrasonic() {
  if (millis() - lastUltrasonicMs < ULTRASONIC_INTERVAL_MS) return;
  lastUltrasonicMs = millis();

  float cm = 0;
  bool valid = readUltrasonic(cm);
  distanceValid = valid;
  if (valid) distanceCm = cm;
  distanceAtMs = millis();

  JsonDocument doc;
  doc["sensor"] = "ultrasonic_distance";
  doc["unit"] = "cm";
  doc["valid"] = valid;
  if (valid) doc["value"] = roundf(cm * 10) / 10;
  else doc["value"] = nullptr;
  doc["uptimeMs"] = millis();
  publishJson(TOPIC_TELEMETRY, doc);
}

void updateGas() {
  if (millis() - lastGasMs < GAS_INTERVAL_MS) return;
  lastGasMs = millis();

  uint32_t sum = 0;
  for (int i = 0; i < GAS_SAMPLES; i++) sum += analogRead(PIN_MQ);
  int raw = sum / GAS_SAMPLES;

  // Sin calibrar: ADC crudo (0-4095). Reemplazar por ppm cuando el sensor esté calibrado.
  JsonDocument doc;
  doc["sensor"] = "gas";
  doc["unit"] = "raw";
  doc["valid"] = true;
  doc["value"] = raw;
  doc["voltage"] = roundf(raw / 4095.0f * 3.3f * 100) / 100;
  doc["uptimeMs"] = millis();
  publishJson(TOPIC_TELEMETRY, doc);
}

// ======================================
// 12. CONEXIÓN WIFI / MQTT
// ======================================

void connectWiFi() {
  if (WiFi.status() == WL_CONNECTED) {
    wifiAttemptActive = false;
    return;
  }

  if (wifiAttemptActive) {
    if (millis() - wifiAttemptStartedMs < WIFI_CONNECT_TIMEOUT_MS) return;
    Serial.println("Tiempo de espera de Wi-Fi agotado, reintentando...");
    WiFi.disconnect();
    wifiAttemptActive = false;
  }

  if (millis() - lastWifiAttemptMs < WIFI_RETRY_MS) return;

  lastWifiAttemptMs = millis();
  wifiAttemptStartedMs = millis();
  wifiAttemptActive = true;

  Serial.print("Conectando a Wi-Fi: ");
  Serial.println(WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void connectMqtt() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (mqtt.connected()) return;
  if (millis() - lastMqttAttemptMs < MQTT_RETRY_MS) return;
  lastMqttAttemptMs = millis();

  String clientId = "esp32-robot-" + String((uint32_t)ESP.getEfuseMac(), HEX);
  const char* willPayload = "{\"ok\":false,\"state\":\"OFFLINE\"}";

  if (mqtt.connect(clientId.c_str(), nullptr, nullptr, TOPIC_RESPONSE, 0, false, willPayload)) {
    Serial.println("MQTT conectado");
    // Desactiva Nagle: el socket solo existe después de connect. Al enviar cada 100 ms
    // con el RTT de internet, Nagle retendría cada paquete pequeño hasta que el
    // anterior reciba su ACK.
    wifiClient.setNoDelay(true);
    mqtt.subscribe(TOPIC_CMD, 0);
    mqtt.subscribe(TOPIC_CAMERA, 0);
    haveSeq = false;
    publishStatus("ONLINE", "MQTT listo");
  }
  else {
    Serial.print("Falló la conexión MQTT, estado ");
    Serial.println(mqtt.state());
  }
}

// ======================================
// 13. CONFIGURACIÓN (setup)
// ======================================

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== INICIANDO ROBOT ===");

  // Primero los servos, para que tomen sus temporizadores PWM antes que el PWM de los motores.
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  servoPan.setPeriodHertz(50);
  servoTilt.setPeriodHertz(50);
  servoPan.attach(PIN_SERVO_PAN, 500, 2400);
  servoTilt.attach(PIN_SERVO_TILT, 500, 2400);
  writeServos();

  pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  pinMode(PIN_ENB, OUTPUT);
  hardStopMotors();

  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  digitalWrite(PIN_TRIG, LOW);

  analogReadResolution(12);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // el modem sleep agrega más de 100 ms de latencia a los mensajes MQTT entrantes

  mqtt.setServer(MQTT_SERVER, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);
  mqtt.setKeepAlive(5);
  mqtt.setSocketTimeout(3);

  Serial.println("Esperando Wi-Fi y MQTT...");
}

// ======================================
// 14. BUCLE PRINCIPAL (loop)
// ======================================

void loop() {
  bool online = WiFi.status() == WL_CONNECTED && mqtt.connected();
  bool moving = patrolActive || targetLeft != 0 || targetRight != 0 ||
    appliedLeft != 0 || appliedRight != 0;

  if (!online && moving) {
    stopRobot("STOP", "Conexión perdida");
  }

  connectWiFi();
  if (WiFi.status() == WL_CONNECTED && !wasWiFiConnected) {
    wasWiFiConnected = true;
    Serial.print("Wi-Fi conectado. IP: ");
    Serial.println(WiFi.localIP());
  }
  else if (WiFi.status() != WL_CONNECTED) {
    wasWiFiConnected = false;
  }

  connectMqtt();
  if (mqtt.connected()) mqtt.loop();

  if (moving && commandSeen && millis() - lastCommandMs > DEADMAN_MS) {
    stopRobot("STOP", "Dead-man: el control remoto no responde");
  }

  updatePatrol();
  updateMotors();
  updateCamera();
  updateUltrasonic();
  updateGas();
  updateStatus();
}
