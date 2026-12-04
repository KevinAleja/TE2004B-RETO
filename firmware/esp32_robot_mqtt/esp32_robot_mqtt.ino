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
 *   - Dead-man (solo modo manual): los motores se detienen si no llega ningún
 *     equipo1/robot/command durante DEADMAN_MS. Si maneja el dashboard ({"source":"dashboard"}),
 *     se vigilan sus mensajes; los DRIVE en reposo del control remoto no lo interrumpen.
 *     El modo autónomo sigue sin el control; se detiene con STOP, el joystick o si se pierde la red.
 *   - Los motores se detienen cuando se pierde la conexión Wi-Fi o MQTT.
 *   - El avance se bloquea mientras haya un obstáculo a menos de OBSTACLE_STOP_CM.
 *   - PATROL (modo autónomo) avanza en línea recta, baja la velocidad al acercarse a un
 *     obstáculo y, a menos de PATROL_STOP_CM, gira a la derecha en pasos cortos hasta tener
 *     más de PATROL_CLEAR_CM libres; repite hasta que se cancela. Si tras una vuelta completa
 *     no encuentra salida, se detiene.
 *     Sin eco (nada a menos de ~2 m) avanza a velocidad reducida; sin ninguna medición
 *     reciente no avanza.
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
// Potencia de transmisión reducida: el pico de corriente al conectar el Wi-Fi provocaba
// brownouts con la alimentación actual. Subirla (p. ej. WIFI_POWER_19_5dBm) si la señal no alcanza.
const wifi_power_t WIFI_TX_POWER = WIFI_POWER_8_5dBm;

// ======================================
// 2. PINES
// ======================================

// Servos de la cámara
// Según el cableado actual, el servo que inclina la cámara está en GPIO18 y el de la base en GPIO19.
const uint8_t PIN_SERVO_PAN = 19;   // servo2: base, gira la cámara a izquierda/derecha
const uint8_t PIN_SERVO_TILT = 18;  // servo1: inclina la cámara arriba/abajo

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
// Verificado con el dashboard: con el frente en el lado del ultrasónico, el canal A es la rueda izquierda.
const bool LEFT_IS_CHANNEL_A = true;
// Ambos canales invertidos: el frente del robot es el lado del sensor ultrasónico.
const bool INVERT_CHANNEL_A = true;
const bool INVERT_CHANNEL_B = true;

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
// Tiempo para que cada servo llegue al centro al arrancar antes de conectar el siguiente.
const uint32_t SERVO_SETTLE_MS = 500;

// Latido de estado en equipo1/robot/response
const uint32_t STATUS_HEARTBEAT_MS = 2000;

// ======================================
// 4. RUTINA DE PATRULLA (avanzar hasta un obstáculo, girar a la derecha, repetir)
// ======================================

const int PATROL_SPEED = 180;
// Giro a la derecha en pasos cortos hasta encontrar camino libre: tras cada paso se detiene,
// toma una lectura nueva y sigue girando mientras haya algo a menos de PATROL_CLEAR_CM.
const uint32_t PATROL_TURN_STEP_MS = 250;  // duración de cada paso de giro; ajustar sobre el piso real
const int PATROL_MAX_TURN_STEPS = 24;      // ~una vuelta completa; si no hay salida, se detiene
// Tiempo para que el robot se detenga antes de aceptar una lectura (la rampa tarda ~60 ms).
const uint32_t PATROL_SETTLE_MS = 100;
// El ultrasónico mide cada 200 ms: el umbral deja margen para lo avanzado entre lecturas.
const float PATROL_STOP_CM = 35.0f;    // girar por debajo de esta distancia
// Mayor que PATROL_STOP_CM (histéresis): el cono del ultrasónico (~30°) todavía ve el borde
// del obstáculo tras un giro corto, así que solo se avanza con este margen libre.
const float PATROL_CLEAR_CM = 50.0f;
const float PATROL_SLOW_CM = 80.0f;    // por debajo, la velocidad baja en proporción a la distancia
const int PATROL_SLOW_SPEED = 110;     // velocidad al llegar a PATROL_STOP_CM (>= MIN_PWM)
// Sin eco = nada a menos de ~2 m. Se avanza, pero con cautela: una pared en ángulo
// también puede desviar el eco.
const int PATROL_NO_ECHO_SPEED = 140;
// Pausa antes de empezar a girar.
const uint32_t PATROL_PAUSE_MS = 400;

enum PatrolPhase {
  PATROL_FORWARD,       // avanzar recto mientras una lectura reciente indique que el camino está libre
  PATROL_PAUSE_BEFORE,  // detenerse antes de girar
  PATROL_TURN,          // un paso de giro a la derecha sobre su eje
  PATROL_SCAN,          // detenerse, esperar una lectura nueva y decidir: otro paso o avanzar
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

// Manejo desde el dashboard ({"source":"dashboard"}, sin seq): mientras esté activo, el
// dead-man vigila sus mensajes y no los del control remoto.
bool dashboardDriving = false;
unsigned long lastDashboardMs = 0;

bool patrolActive = false;
PatrolPhase patrolPhase = PATROL_FORWARD;
unsigned long patrolPhaseStartedMs = 0;
bool patrolWaitingSensor = false;
int patrolTurnSteps = 0;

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

// Una medición reciente, haya tenido eco o no.
bool measurementFresh() {
  return distanceAtMs != 0 && millis() - distanceAtMs < DISTANCE_FRESH_MS;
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
  dashboardDriving = false;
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

// Ajuste automático de velocidad según la distancia libre al frente.
int patrolSpeed() {
  if (!distanceValid) return PATROL_NO_ECHO_SPEED;
  if (distanceCm >= PATROL_SLOW_CM) return PATROL_SPEED;
  float t = (distanceCm - PATROL_STOP_CM) / (PATROL_SLOW_CM - PATROL_STOP_CM);
  return PATROL_SLOW_SPEED + (int)(t * (PATROL_SPEED - PATROL_SLOW_SPEED));
}

void startPatrol() {
  patrolActive = true;
  dashboardDriving = false;
  patrolWaitingSensor = false;
  patrolTurnSteps = 0;
  setPatrolPhase(PATROL_FORWARD);
  publishStatus("PATROL", "Modo autónomo iniciado");
}

// Se ejecuta hasta que la cancela el joystick, STOP o el tiempo límite del dead-man.
void updatePatrol() {
  if (!patrolActive) return;
  uint32_t elapsed = millis() - patrolPhaseStartedMs;

  switch (patrolPhase) {
    case PATROL_FORWARD: {
      // Sin ninguna medición reciente (con o sin eco) nunca avanzar a ciegas.
      bool waiting = !measurementFresh();
      if (waiting != patrolWaitingSensor) {
        patrolWaitingSensor = waiting;
        publishStatus("PATROL", waiting ? "Esperando lectura ultrasónica" : "Lectura ultrasónica OK");
      }
      if (waiting) {
        targetLeft = 0;
        targetRight = 0;
      } else if (distanceValid && distanceCm < PATROL_STOP_CM) {
        setPatrolPhase(PATROL_PAUSE_BEFORE);
      } else {
        int speed = patrolSpeed();
        targetLeft = speed;
        targetRight = speed;
      }
      break;
    }
    case PATROL_PAUSE_BEFORE:
      if (elapsed >= PATROL_PAUSE_MS) setPatrolPhase(PATROL_TURN);
      break;
    case PATROL_TURN:
      if (elapsed >= PATROL_TURN_STEP_MS) {
        patrolTurnSteps++;
        setPatrolPhase(PATROL_SCAN);
      }
      break;
    case PATROL_SCAN: {
      // Solo cuenta una lectura tomada con el robot ya detenido.
      bool newReading = elapsed >= PATROL_SETTLE_MS &&
                        distanceAtMs >= patrolPhaseStartedMs + PATROL_SETTLE_MS;
      if (newReading) {
        if (distanceValid && distanceCm < PATROL_CLEAR_CM) {
          if (patrolTurnSteps >= PATROL_MAX_TURN_STEPS) {
            stopRobot("STOP", "Patrulla: sin camino libre tras una vuelta completa");
          } else {
            setPatrolPhase(PATROL_TURN);
          }
        } else {
          patrolTurnSteps = 0;
          setPatrolPhase(PATROL_FORWARD);
        }
      } else if (elapsed >= PATROL_SETTLE_MS + DISTANCE_FRESH_MS) {
        // Sin lecturas nuevas: FORWARD no avanza a ciegas y reporta que espera al sensor.
        patrolTurnSteps = 0;
        setPatrolPhase(PATROL_FORWARD);
      }
      break;
    }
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
    bool fromDashboard = doc["source"] == "dashboard";

    if (fromDashboard) {
      lastDashboardMs = now;
      dashboardDriving = !idle;
    }
    else if (dashboardDriving) {
      // El control remoto envía DRIVE en reposo a 10 Hz: no debe pisar al dashboard.
      // Mover el joystick sí toma el control.
      if (idle) return;
      dashboardDriving = false;
    }

    if (patrolActive) {
      if (idle) return;  // con el joystick centrado la patrulla sigue en marcha
      patrolActive = false;
      publishStatus("DRIVE", "Modo autónomo cancelado por manejo manual");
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
  WiFi.setTxPower(WIFI_TX_POWER);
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
  // Un servo a la vez: si los dos se mueven juntos al centro, el pico de corriente
  // provoca un brownout. Solo setup() espera; loop() sigue sin delay().
  servoPan.attach(PIN_SERVO_PAN, 500, 2400);
  servoPan.write((int)roundf(panAngle));
  writtenPan = (int)roundf(panAngle);
  delay(SERVO_SETTLE_MS);
  servoTilt.attach(PIN_SERVO_TILT, 500, 2400);
  servoTilt.write((int)roundf(tiltAngle));
  writtenTilt = (int)roundf(tiltAngle);
  delay(SERVO_SETTLE_MS);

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

  // Dead-man solo en modo manual: el modo autónomo no depende de que el control transmita.
  if (moving && !patrolActive && commandSeen) {
    if (dashboardDriving) {
      if (millis() - lastDashboardMs > DEADMAN_MS) stopRobot("STOP", "Dead-man: el dashboard dejó de enviar");
    }
    else if (millis() - lastCommandMs > DEADMAN_MS) {
      stopRobot("STOP", "Dead-man: el control remoto no responde");
    }
  }

  updatePatrol();
  updateMotors();
  updateCamera();
  updateUltrasonic();
  updateGas();
  updateStatus();
}
