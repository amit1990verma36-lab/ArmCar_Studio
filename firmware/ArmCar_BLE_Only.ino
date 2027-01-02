/*
 * ArmCar_BLE_Only.ino
 * ===================
 * ESP32-C3 SuperMini — 4WD Robot Car + 5/6-DOF Arm (BLE ONLY, NO WiFi!)
 *
 * 100% compatible with ArmCar_Studio BLE + Agora RTC Bridge (Nordic UART Service)
 *
 * Arduino IDE Setup:
 *   - Board:   "ESP32C3 Dev Module" (Core 2.x ya 3.x dono supported!)
 *   - USB CDC On Boot: "Enabled" (Serial Monitor ke liye!)
 *   - Library: "Adafruit PWM Servo Driver Library" (Library Manager se install karein)
 *   - Built-in: Wire, Preferences, BLEDevice, BLEServer, BLEUtils, BLE2902
 *   - POWER RULE: 5V pin par external Buck ya USB-C — dono ek saath KABHI mat lagao!
 *
 * ESP32-C3 SuperMini Pinout (NO strapping conflicts on motors/I2C!):
 *   L298N Left  IN1=GPIO 0, IN2=GPIO 1, ENA(PWM)=GPIO 6 (jumper hatao!)
 *   L298N Right IN3=GPIO 3, IN4=GPIO 10, ENB(PWM)=GPIO 7 (jumper hatao!)
 *   PCA9685     SDA=GPIO 4, SCL=GPIO 5, addr=0x40 (50Hz, CH0..CH4 + CH5 Aux*)
 *   IR Sensors  Left=GPIO 20 (RX), Right=GPIO 21 (TX), Front=GPIO 2 (Active LOW*)
 *   Dock Switch GPIO 8 (INPUT_PULLUP + onboard blue LED, optional)
 *   BOOT Button GPIO 9 (FREE — untouched!)
 */

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_PWMServoDriver.h>

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ===================== BLE CONFIG (Nordic UART) =====================
#define BLE_DEVICE_NAME   "ArmCar-ESP32"
#define UART_SERVICE_UUID "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define UART_RX_UUID      "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define UART_TX_UUID      "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

// ===================== ESP32-C3 SUPERMINI PIN DEFINITIONS ===========
static const uint8_t PIN_IN1      = 0;   // L298N Left A
static const uint8_t PIN_IN2      = 1;   // L298N Left B
static const uint8_t PIN_IN3      = 3;   // L298N Right A
static const uint8_t PIN_IN4      = 10;  // L298N Right B
static const uint8_t PIN_ENA      = 6;   // L298N Left PWM (remove jumper!)
static const uint8_t PIN_ENB      = 7;   // L298N Right PWM (remove jumper!)

static const uint8_t PIN_SDA      = 4;   // PCA9685 SDA (off strapping pins!)
static const uint8_t PIN_SCL      = 5;   // PCA9685 SCL (off strapping pins!)
static const uint8_t PCA9685_ADDR = 0x40;

static const uint8_t PIN_IR_L     = 20;  // Active LOW (UART0 RX pin — safe w/ USB CDC)
static const uint8_t PIN_IR_R     = 21;  // Active LOW (UART0 TX pin — safe w/ USB CDC)
static const uint8_t PIN_IR_F     = 2;   // Active LOW (strapping: power-on pe front clear rakho!)
static const uint8_t PIN_DOCK     = 8;   // Optional Dock switch (INPUT_PULLUP; onboard blue LED)

// Motor PWM config (ESP32 Core 2.x & 3.x compatible)
static const uint32_t PWM_FREQ   = 20000;
static const uint8_t  PWM_RES    = 8;    // 0..255
static const uint8_t  CH_ENA     = 0;
static const uint8_t  CH_ENB     = 1;

// ===================== PCA9685 SERVO CONFIG =========================
// MG90S Metal Gear 180 deg servos (agar end-stop par buzz kare to 600..2400 use karein)
static const uint16_t SERVO_MIN_US = 500;
static const uint16_t SERVO_MAX_US = 2500;
static const uint8_t  NUM_SERVOS   = 6;  // CH0=Base, CH1=Shoulder, CH2=Elbow, CH3=Wrist, CH4=Gripper, CH5=Aux*

static const int GRIP_OPEN_DEG  = 140;
static const int GRIP_CLOSE_DEG = 40;
static const int HOME_ANGLES[NUM_SERVOS] = {90, 90, 90, 90, 90, 90};

// Pick & Drop macro step struct (non-blocking!)
struct ArmStep {
  int ch;       // 0..5, ya -1 = sabhi servos wait step
  int angle;
  uint16_t holdMs;
};

static const ArmStep PICK_SEQ[] = {
  {4, GRIP_OPEN_DEG,  350},  // Gripper open
  {1, 125,            400},  // Shoulder neeche
  {2, 130,            400},  // Elbow aage
  {3, 110,            300},  // Wrist align
  {4, GRIP_CLOSE_DEG, 500},  // Object pakdo
  {2, 85,             400},  // Elbow upar
  {1, 75,             450},  // Shoulder lift
  {3, 90,             250},  // Wrist level
};

static const ArmStep DROP_SEQ[] = {
  {0, 145,            500},  // Base side mein ghumao
  {1, 120,            400},  // Shoulder neeche
  {2, 125,            400},  // Elbow aage
  {4, GRIP_OPEN_DEG,  500},  // Object chhodo
  {1, 90,             400},  // Home height
  {2, 90,             350},
  {3, 90,             250},
  {0, 90,             450},  // Base wapas center
};

// ===================== GLOBAL STATE =================================
Preferences prefs;
Adafruit_PWMServoDriver pca(PCA9685_ADDR);
bool pcaReady = false;

BLEServer *pServer = nullptr;
BLECharacteristic *pTxChar = nullptr;
volatile bool deviceConnected = false;
bool oldDeviceConnected = false;

// Thread-safe BLE RX ring buffer (Core 0 callback -> Core 1 loop)
portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
static const size_t RX_BUF_SIZE = 512;
char rxBuf[RX_BUF_SIZE];
volatile size_t rxHead = 0, rxTail = 0;

// Line assembly buffer (sirf loop() mein use hota hai)
char lineBuf[128];
size_t lineLen = 0;

// Car state
int motorSpeed = 180;      // 80..255
char lastDrive = 'S';      // F, B, L, R, S
uint8_t robotMode = 0;     // 0=Manual, 1=Auto Obstacle, 2=RL Q-table AI

// Learned 8-state RL policy: index = (f<<2)|(l<<1)|r, value: 0=F, 1=L, 2=R
uint8_t rlPolicy[8] = {0, 1, 2, 0, 1, 1, 2, 2};

// IR sensor state
int irF = 0, irL = 0, irR = 0;
int lastSentF = -1, lastSentL = -1, lastSentR = -1;
bool dockPressed = false;
uint32_t lastIrMs = 0;
uint32_t lastAutoMs = 0;

// Smooth servo state
float servoCur[NUM_SERVOS] = {90, 90, 90, 90, 90, 90};
int   servoTgt[NUM_SERVOS] = {90, 90, 90, 90, 90, 90};
uint32_t lastServoMs = 0;

// Non-blocking arm macro state machine
const ArmStep *activeSeq = nullptr;
uint8_t activeSeqLen = 0;
uint8_t activeSeqIdx = 0;
uint32_t seqStepStartMs = 0;

// ===================== HELPER FUNCTIONS =============================
void pwmWritePin(uint8_t pin, uint8_t ch, uint8_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(ch, duty);
#endif
}

void setupMotorPins() {
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_ENA, PWM_FREQ, PWM_RES);
  ledcAttach(PIN_ENB, PWM_FREQ, PWM_RES);
#else
  ledcSetup(CH_ENA, PWM_FREQ, PWM_RES);
  ledcSetup(CH_ENB, PWM_FREQ, PWM_RES);
  ledcAttachPin(PIN_ENA, CH_ENA);
  ledcAttachPin(PIN_ENB, CH_ENB);
#endif
}

void setDrive(char dir) {
  dir = (char)toupper(dir);
  lastDrive = dir;

  switch (dir) {
    case 'F':
      digitalWrite(PIN_IN1, HIGH); digitalWrite(PIN_IN2, LOW);
      digitalWrite(PIN_IN3, HIGH); digitalWrite(PIN_IN4, LOW);
      pwmWritePin(PIN_ENA, CH_ENA, motorSpeed);
      pwmWritePin(PIN_ENB, CH_ENB, motorSpeed);
      break;
    case 'B':
      digitalWrite(PIN_IN1, LOW);  digitalWrite(PIN_IN2, HIGH);
      digitalWrite(PIN_IN3, LOW);  digitalWrite(PIN_IN4, HIGH);
      pwmWritePin(PIN_ENA, CH_ENA, motorSpeed);
      pwmWritePin(PIN_ENB, CH_ENB, motorSpeed);
      break;
    case 'L':
      digitalWrite(PIN_IN1, LOW);  digitalWrite(PIN_IN2, HIGH);
      digitalWrite(PIN_IN3, HIGH); digitalWrite(PIN_IN4, LOW);
      pwmWritePin(PIN_ENA, CH_ENA, motorSpeed);
      pwmWritePin(PIN_ENB, CH_ENB, motorSpeed);
      break;
    case 'R':
      digitalWrite(PIN_IN1, HIGH); digitalWrite(PIN_IN2, LOW);
      digitalWrite(PIN_IN3, LOW);  digitalWrite(PIN_IN4, HIGH);
      pwmWritePin(PIN_ENA, CH_ENA, motorSpeed);
      pwmWritePin(PIN_ENB, CH_ENB, motorSpeed);
      break;
    default:  // 'S'
      lastDrive = 'S';
      digitalWrite(PIN_IN1, LOW);  digitalWrite(PIN_IN2, LOW);
      digitalWrite(PIN_IN3, LOW);  digitalWrite(PIN_IN4, LOW);
      pwmWritePin(PIN_ENA, CH_ENA, 0);
      pwmWritePin(PIN_ENB, CH_ENB, 0);
      break;
  }
}

void writeServoDeg(uint8_t ch, float deg) {
  if (!pcaReady || ch >= NUM_SERVOS) return;
  deg = constrain(deg, 0.0f, 180.0f);
  uint16_t us = (uint16_t)(SERVO_MIN_US + (deg / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US));
  pca.writeMicroseconds(ch, us);
}

void cancelSequence() {
  activeSeq = nullptr;
  activeSeqLen = 0;
  activeSeqIdx = 0;
}

void startSequence(const ArmStep *seq, uint8_t len) {
  activeSeq = seq;
  activeSeqLen = len;
  activeSeqIdx = 0;
  seqStepStartMs = millis();
  if (len > 0 && seq[0].ch >= 0 && seq[0].ch < NUM_SERVOS) {
    servoTgt[seq[0].ch] = constrain(seq[0].angle, 0, 180);
  }
}

void setHomeAll() {
  cancelSequence();
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    servoTgt[i] = HOME_ANGLES[i];
  }
}

void bleSendLine(const char *msg) {
  if (!deviceConnected || !pTxChar) return;
  String out = String(msg) + "\n";
  // 20-byte safe chunking
  size_t len = out.length();
  for (size_t i = 0; i < len; i += 20) {
    size_t n = min((size_t)20, len - i);
    pTxChar->setValue((uint8_t *)(out.c_str() + i), n);
    pTxChar->notify();
  }
}

void sendTelemetry(bool force) {
  if (!deviceConnected) return;
  if (force || irF != lastSentF || irL != lastSentL || irR != lastSentR) {
    char msg[16];
    snprintf(msg, sizeof(msg), "S:%d%d%d", irF, irL, irR);
    bleSendLine(msg);
    lastSentF = irF;
    lastSentL = irL;
    lastSentR = irR;
  }
  if (force) {
    bleSendLine("W:0");  // BLE-only version: WiFi AP hamesha OFF
  }
}

void saveSettings() {
  prefs.begin("armcar", false);
  prefs.putBytes("qpol", rlPolicy, sizeof(rlPolicy));
  prefs.putInt("spd", motorSpeed);
  prefs.end();
}

void loadSettings() {
  prefs.begin("armcar", true);
  if (prefs.getBytesLength("qpol") == sizeof(rlPolicy)) {
    prefs.getBytes("qpol", rlPolicy, sizeof(rlPolicy));
  }
  motorSpeed = constrain(prefs.getInt("spd", 180), 80, 255);
  prefs.end();
}

// ===================== BLE CALLBACKS ================================
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *s) override {
    (void)s;
    deviceConnected = true;
    Serial.println("[BLE] Client connected");
  }
  void onDisconnect(BLEServer *s) override {
    (void)s;
    deviceConnected = false;
    // Safety: BLE disconnect hone par turant car stop!
    robotMode = 0;
    setDrive('S');
    cancelSequence();
    Serial.println("[BLE] Client disconnected — motors stopped");
  }
};

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pChar) override {
    const auto val = pChar->getValue();
    size_t len = val.length();
    const char *data = val.c_str();
    if (len == 0) return;

    portENTER_CRITICAL(&rxMux);
    for (size_t i = 0; i < len; i++) {
      size_t next = (rxHead + 1) % RX_BUF_SIZE;
      if (next != rxTail) {
        rxBuf[rxHead] = data[i];
        rxHead = next;
      }
    }
    portEXIT_CRITICAL(&rxMux);
  }
};

void setupBLE() {
  BLEDevice::init(BLE_DEVICE_NAME);
  BLEDevice::setMTU(247);

  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  BLEService *pService = pServer->createService(UART_SERVICE_UUID);

  pTxChar = pService->createCharacteristic(
    UART_TX_UUID,
    BLECharacteristic::PROPERTY_NOTIFY
  );
  pTxChar->addDescriptor(new BLE2902());

  BLECharacteristic *pRxChar = pService->createCharacteristic(
    UART_RX_UUID,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  pRxChar->setCallbacks(new RxCallbacks());

  pService->start();

  BLEAdvertising *pAdv = BLEDevice::getAdvertising();
  pAdv->addServiceUUID(UART_SERVICE_UUID);
  pAdv->setScanResponse(true);
  pAdv->setMinPreferred(0x06);
  BLEDevice::startAdvertising();
  Serial.println("[BLE] Advertising as: " BLE_DEVICE_NAME);
}

// ===================== COMMAND PARSER ===============================
void handleCommand(char *cmd) {
  // Trim leading/trailing spaces
  while (*cmd == ' ' || *cmd == '\t') cmd++;
  size_t len = strlen(cmd);
  while (len > 0 && (cmd[len - 1] == ' ' || cmd[len - 1] == '\r' || cmd[len - 1] == '\n')) {
    cmd[--len] = '\0';
  }
  if (len == 0) return;

  // Drive command: D:F / D:B / D:L / D:R / D:S
  if (cmd[0] == 'D' && cmd[1] == ':' && cmd[2] != '\0') {
    robotMode = 0;
    setDrive(cmd[2]);
    return;
  }

  // Speed command: V:80..255 (app connect hote hi V: bhejta hai, isliye RAM mein fast update!)
  if (cmd[0] == 'V' && cmd[1] == ':') {
    motorSpeed = constrain(atoi(cmd + 2), 80, 255);
    if (lastDrive != 'S') setDrive(lastDrive);
    return;
  }

  // Arm servo angle: A:<0..5>:<0..180>
  if (cmd[0] == 'A' && cmd[1] == ':') {
    int ch = -1, ang = -1;
    if (sscanf(cmd + 2, "%d:%d", &ch, &ang) == 2) {
      if (ch >= 0 && ch < NUM_SERVOS) {
        cancelSequence();
        servoTgt[ch] = constrain(ang, 0, 180);
      }
    }
    return;
  }

  // Mode: M:0 (Manual), M:1 (Auto Obstacle), M:2 (Robot RL AI)
  if (cmd[0] == 'M' && cmd[1] == ':') {
    int m = atoi(cmd + 2);
    if (m >= 0 && m <= 2) {
      robotMode = (uint8_t)m;
      if (robotMode == 0) setDrive('S');
    }
    return;
  }

  // RL Q-table policy upload: Q:a0,a1,a2,a3,a4,a5,a6,a7 (0=F, 1=L, 2=R)
  if (cmd[0] == 'Q' && cmd[1] == ':') {
    uint8_t tmp[8];
    int count = 0;
    char *tok = strtok(cmd + 2, ",");
    while (tok && count < 8) {
      tmp[count++] = (uint8_t)constrain(atoi(tok), 0, 2);
      tok = strtok(nullptr, ",");
    }
    if (count == 8) {
      memcpy(rlPolicy, tmp, 8);
      saveSettings();
      Serial.println("[RL] Policy updated & saved to NVS");
    }
    return;
  }

  // WiFi AP command (BLE-only firmware: always report OFF)
  if (cmd[0] == 'W' && cmd[1] == ':') {
    bleSendLine("W:0");
    return;
  }

  // Single / macro commands
  if (strcmp(cmd, "GO") == 0) {
    cancelSequence();
    servoTgt[4] = GRIP_OPEN_DEG;
  } else if (strcmp(cmd, "GC") == 0) {
    cancelSequence();
    servoTgt[4] = GRIP_CLOSE_DEG;
  } else if (strcmp(cmd, "H") == 0) {
    setHomeAll();
  } else if (strcmp(cmd, "P") == 0) {
    startSequence(PICK_SEQ, sizeof(PICK_SEQ) / sizeof(PICK_SEQ[0]));
  } else if (strcmp(cmd, "X") == 0) {
    startSequence(DROP_SEQ, sizeof(DROP_SEQ) / sizeof(DROP_SEQ[0]));
  } else if (strcmp(cmd, "?") == 0) {
    sendTelemetry(true);
  } else {
    Serial.printf("[CMD] Unknown: %s\n", cmd);
  }
}

void processBleRx() {
  char c;
  while (true) {
    bool hasByte = false;
    portENTER_CRITICAL(&rxMux);
    if (rxTail != rxHead) {
      c = rxBuf[rxTail];
      rxTail = (rxTail + 1) % RX_BUF_SIZE;
      hasByte = true;
    }
    portEXIT_CRITICAL(&rxMux);

    if (!hasByte) break;

    if (c == '\n') {
      lineBuf[lineLen] = '\0';
      handleCommand(lineBuf);
      lineLen = 0;
    } else if (c != '\r') {
      if (lineLen < sizeof(lineBuf) - 1) {
        lineBuf[lineLen++] = c;
      } else {
        lineLen = 0;  // overflow guard
      }
    }
  }
}

// ===================== UPDATE LOOPS =================================
void updateSensors(uint32_t now) {
  if (now - lastIrMs < 100) return;
  lastIrMs = now;

  // IR modules Active LOW (obstacle = LOW -> bit = 1)
  irF = (digitalRead(PIN_IR_F) == LOW) ? 1 : 0;
  irL = (digitalRead(PIN_IR_L) == LOW) ? 1 : 0;
  irR = (digitalRead(PIN_IR_R) == LOW) ? 1 : 0;

  bool dock = (digitalRead(PIN_DOCK) == LOW);
  if (dock != dockPressed) {
    dockPressed = dock;
    Serial.printf("[DOCK] %s\n", dock ? "PRESSED" : "RELEASED");
    if (dock && robotMode != 0) {
      robotMode = 0;
      setDrive('S');
    }
  }

  sendTelemetry(false);
}

void updateArm(uint32_t now) {
  // Non-blocking macro step progression
  if (activeSeq != nullptr) {
    if (now - seqStepStartMs >= activeSeq[activeSeqIdx].holdMs) {
      activeSeqIdx++;
      if (activeSeqIdx >= activeSeqLen) {
        cancelSequence();
      } else {
        seqStepStartMs = now;
        int ch = activeSeq[activeSeqIdx].ch;
        if (ch >= 0 && ch < NUM_SERVOS) {
          servoTgt[ch] = constrain(activeSeq[activeSeqIdx].angle, 0, 180);
        }
      }
    }
  }

  // Smooth servo ramp (15ms tick, max 3 deg/tick = ~200 deg/s — low current spikes!)
  if (now - lastServoMs < 15) return;
  lastServoMs = now;

  const float maxStep = 3.0f;
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    float diff = (float)servoTgt[i] - servoCur[i];
    if (fabsf(diff) > 0.2f) {
      if (fabsf(diff) <= maxStep) servoCur[i] = (float)servoTgt[i];
      else servoCur[i] += (diff > 0) ? maxStep : -maxStep;
      writeServoDeg(i, servoCur[i]);
    }
  }
}

void updateAutoMode(uint32_t now) {
  if (robotMode == 0) return;
  if (now - lastAutoMs < 120) return;
  lastAutoMs = now;

  if (robotMode == 1) {
    // Auto Obstacle Avoidance
    if (irF && irL && irR) {
      setDrive('B');
    } else if (irF) {
      if (!irL) setDrive('L');
      else if (!irR) setDrive('R');
      else setDrive('B');
    } else if (irL && !irR) {
      setDrive('R');
    } else if (irR && !irL) {
      setDrive('L');
    } else {
      setDrive('F');
    }
  } else if (robotMode == 2) {
    // Robot RL Q-table AI: state = (f<<2)|(l<<1)|r
    uint8_t state = (uint8_t)((irF << 2) | (irL << 1) | irR);
    uint8_t act = rlPolicy[state];
    if (state == 7) {
      setDrive('B');  // sab taraf block ho to reverse
    } else if (act == 0) {
      setDrive('F');
    } else if (act == 1) {
      setDrive('L');
    } else {
      setDrive('R');
    }
  }
}

// ===================== SETUP & LOOP =================================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== ArmCar BLE-Only Firmware ===");

  setupMotorPins();
  setDrive('S');

  pinMode(PIN_IR_L, INPUT);
  pinMode(PIN_IR_R, INPUT);
  pinMode(PIN_IR_F, INPUT);           // GPIO 2 (strapping: power-on pe IR unobstructed rakho!)
  pinMode(PIN_DOCK, INPUT_PULLUP);

  loadSettings();

  // PCA9685 I2C init
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  Wire.beginTransmission(PCA9685_ADDR);
  if (Wire.endTransmission() == 0) {
    pca.begin();
    pca.setOscillatorFrequency(27000000);
    pca.setPWMFreq(50);
    pcaReady = true;
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
      servoCur[i] = (float)HOME_ANGLES[i];
      servoTgt[i] = HOME_ANGLES[i];
      writeServoDeg(i, servoCur[i]);
    }
    Serial.println("[I2C] PCA9685 ready at 0x40 (50Hz)");
  } else {
    Serial.println("[I2C] WARNING: PCA9685 not found at 0x40 — drive & BLE still active");
  }

  setupBLE();
  Serial.printf("[INIT] Ready! Saved speed=%d, RL policy=%d,%d,%d,%d,%d,%d,%d,%d\n",
    motorSpeed,
    rlPolicy[0], rlPolicy[1], rlPolicy[2], rlPolicy[3],
    rlPolicy[4], rlPolicy[5], rlPolicy[6], rlPolicy[7]);
}

void loop() {
  uint32_t now = millis();

  // BLE reconnect advertising management
  if (!deviceConnected && oldDeviceConnected) {
    delay(200);
    pServer->startAdvertising();
    Serial.println("[BLE] Restarting advertising");
    oldDeviceConnected = false;
  }
  if (deviceConnected && !oldDeviceConnected) {
    oldDeviceConnected = true;
    sendTelemetry(true);
  }

  processBleRx();
  updateSensors(now);
  updateArm(now);
  updateAutoMode(now);
}
