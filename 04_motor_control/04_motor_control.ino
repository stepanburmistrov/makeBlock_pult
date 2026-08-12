#include <Arduino.h>
#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>

// Этап 4. Полная версия: декодирование MBBTCTR01 и управление моторами.

// Makeblock BLE-UART profile used by newer modules.
static const char *DEVICE_NAME = "Makeblock_LE";
static const char *SERVICE_NEW = "0000ffe1-0000-1000-8000-00805f9b34fb";
static const char *CHAR_NEW_TX = "0000ffe2-0000-1000-8000-00805f9b34fb";
static const char *CHAR_NEW_RX = "0000ffe3-0000-1000-8000-00805f9b34fb";

// Legacy Makeblock/HM-10-compatible profile. It is advertised at the same
// time, so the sketch works with different MBBTCTR01 firmware revisions.
static const char *SERVICE_LEGACY = "0000ffe0-0000-1000-8000-00805f9b34fb";
static const char *CHAR_LEGACY_IO = "0000ffe1-0000-1000-8000-00805f9b34fb";

static const uint32_t FAILSAFE_MS = 350;
static const int16_t AXIS_DEAD_ZONE = 8;
static const bool PRINT_RAW_PACKETS = false;

// Differential-drive motor driver.
// The physical sides were checked on this robot:
// left motor: GPIO 25/33, right motor: GPIO 27/26.
static const uint8_t LEFT_MOTOR_FORWARD_PIN = 25;
static const uint8_t LEFT_MOTOR_REVERSE_PIN = 33;
static const uint8_t RIGHT_MOTOR_FORWARD_PIN = 27;
static const uint8_t RIGHT_MOTOR_REVERSE_PIN = 26;

// The robot starts moving reliably from PWM 100.
static const uint8_t MIN_MOTOR_PWM = 100;
static const int16_t MOTOR_COMMAND_DEAD_ZONE = 8;

// Steering sensitivity: 0.0 = no steering, 1.0 = the inner wheel can stop
// at the maximum stick deflection. Values around 0.6...0.8 give smooth arcs.
static const float TURN_SENSITIVITY = 0.75f;

// Change to true if one side runs backwards during the first test.
static const bool INVERT_LEFT_MOTOR = false;
static const bool INVERT_RIGHT_MOTOR = false;

enum PadButton : uint32_t {
  BTN_R1          = 1UL << 0,
  BTN_R2          = 1UL << 1,
  BTN_L1          = 1UL << 2,
  BTN_L2          = 1UL << 3,
  BTN_LEFT_STICK  = 1UL << 4,
  BTN_1           = 1UL << 5,
  BTN_2           = 1UL << 6,
  BTN_3           = 1UL << 7,
  BTN_4           = 1UL << 8,
  BTN_PLUS        = 1UL << 9,
  BTN_UP          = 1UL << 10,
  BTN_DOWN        = 1UL << 11,
  BTN_LEFT        = 1UL << 12,
  BTN_RIGHT       = 1UL << 13,
  BTN_MENU        = 1UL << 14, // Button marked with three horizontal lines.
  BTN_RIGHT_STICK = 1UL << 15,
  BTN_BT_MODE     = 1UL << 16
};

struct ControllerState {
  int16_t lx = 0;
  int16_t ly = 0;
  int16_t rx = 0;
  int16_t ry = 0;
  uint32_t buttons = 0;
  bool online = false; // True only while valid controller packets arrive.

  bool pressed(PadButton button) const {
    return (buttons & static_cast<uint32_t>(button)) != 0;
  }
};

static ControllerState controller;
static portMUX_TYPE controllerMux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t lastValidPacketMs = 0;

static volatile bool connectedEvent = false;
static volatile bool disconnectedEvent = false;
static volatile bool restartAdvertising = false;

static int16_t decodeAxis(uint8_t raw, bool invert) {
  int16_t value = 2 * (static_cast<int16_t>(raw) - 128);
  if (invert) {
    value = -value;
  }

  // The original Makeblock range is -255...255.
  if (value <= -254) value = -255;
  if (value >= 254) value = 255;
  if (abs(value) <= AXIS_DEAD_ZONE) value = 0;
  return value;
}

static bool statesEqual(const ControllerState &a, const ControllerState &b) {
  return a.lx == b.lx && a.ly == b.ly &&
         a.rx == b.rx && a.ry == b.ry &&
         a.buttons == b.buttons && a.online == b.online;
}

static ControllerState readController() {
  ControllerState copy;
  portENTER_CRITICAL(&controllerMux);
  copy = controller;
  portEXIT_CRITICAL(&controllerMux);
  return copy;
}

static void setControllerOffline() {
  portENTER_CRITICAL(&controllerMux);
  controller.lx = 0;
  controller.ly = 0;
  controller.rx = 0;
  controller.ry = 0;
  controller.buttons = 0;
  controller.online = false;
  portEXIT_CRITICAL(&controllerMux);
}

static void motorStop() {
  analogWrite(LEFT_MOTOR_FORWARD_PIN, 0);
  analogWrite(LEFT_MOTOR_REVERSE_PIN, 0);
  analogWrite(RIGHT_MOTOR_FORWARD_PIN, 0);
  analogWrite(RIGHT_MOTOR_REVERSE_PIN, 0);
}

static uint8_t commandToPwm(int16_t command) {
  const int16_t magnitude = abs(command);
  if (magnitude <= MOTOR_COMMAND_DEAD_ZONE) {
    return 0;
  }

  return static_cast<uint8_t>(map(
    magnitude,
    MOTOR_COMMAND_DEAD_ZONE + 1,
    255,
    MIN_MOTOR_PWM,
    255
  ));
}

static void setMotor(
  uint8_t forwardPin,
  uint8_t reversePin,
  int16_t command,
  bool invert
) {
  command = static_cast<int16_t>(
    constrain(static_cast<int>(command), -255, 255)
  );
  if (invert) command = -command;

  const uint8_t pwm = commandToPwm(command);
  if (pwm == 0) {
    analogWrite(forwardPin, 0);
    analogWrite(reversePin, 0);
  } else if (command > 0) {
    analogWrite(reversePin, 0);
    analogWrite(forwardPin, pwm);
  } else {
    analogWrite(forwardPin, 0);
    analogWrite(reversePin, pwm);
  }
}

static void setLeftMotor(int16_t command) {
  setMotor(
    LEFT_MOTOR_FORWARD_PIN,
    LEFT_MOTOR_REVERSE_PIN,
    command,
    INVERT_LEFT_MOTOR
  );
}

static void setRightMotor(int16_t command) {
  setMotor(
    RIGHT_MOTOR_FORWARD_PIN,
    RIGHT_MOTOR_REVERSE_PIN,
    command,
    INVERT_RIGHT_MOTOR
  );
}

// Right-stick mixer.
// While moving, steering slows only the inner wheel, so the robot follows an
// arc and neither wheel reverses. With RY centred, RX turns the robot in place.
static void mixRightStick(
  const ControllerState &pad,
  int16_t &leftMotor,
  int16_t &rightMotor
) {
  const int16_t throttle = pad.ry;
  const int16_t steering = pad.rx;
  const float sensitivity = constrain(TURN_SENSITIVITY, 0.0f, 1.0f);

  if (abs(throttle) <= MOTOR_COMMAND_DEAD_ZONE) {
    const int16_t spin = static_cast<int16_t>(steering * sensitivity);
    leftMotor = spin;
    rightMotor = -spin;
    return;
  }

  leftMotor = throttle;
  rightMotor = throttle;

  if (abs(steering) <= MOTOR_COMMAND_DEAD_ZONE) {
    return;
  }

  const int16_t reduction = static_cast<int16_t>(
    abs(throttle) * (abs(steering) / 255.0f) * sensitivity + 0.5f
  );

  if (steering > 0) {
    // Right turn: right wheel is inner when moving forward.
    if (throttle > 0) rightMotor = throttle - reduction;
    else              leftMotor = throttle + reduction;
  } else {
    // Left turn: left wheel is inner when moving forward.
    if (throttle > 0) leftMotor = throttle - reduction;
    else              rightMotor = throttle + reduction;
  }
}

static void printRawPacket(const uint8_t payload[8]) {
  Serial.print("RAW: FF 55 ");
  for (size_t i = 0; i < 8; ++i) {
    if (payload[i] < 0x10) Serial.print('0');
    Serial.print(payload[i], HEX);
    Serial.print(i == 7 ? '\n' : ' ');
  }
}

static void decodePacket(const uint8_t payload[8]) {
  uint8_t checksum = 0;
  for (size_t i = 0; i < 7; ++i) {
    checksum = static_cast<uint8_t>(checksum + payload[i]);
  }
  if (checksum != payload[7]) {
    return;
  }

  if (PRINT_RAW_PACKETS) {
    printRawPacket(payload);
  }

  const uint8_t shoulders = payload[1];
  const uint8_t face = payload[3];
  const uint8_t dpad = payload[5];

  ControllerState next;
  next.lx = decodeAxis(payload[0], false);
  next.ly = decodeAxis(payload[2], true);
  next.rx = decodeAxis(payload[4], false);
  next.ry = decodeAxis(payload[6], true);
  next.online = true;

  if (shoulders & 0x01) next.buttons |= BTN_R1;
  if (shoulders & 0x02) next.buttons |= BTN_R2;
  if (shoulders & 0x04) next.buttons |= BTN_L1;
  if (shoulders & 0x08) next.buttons |= BTN_L2;
  if (shoulders & 0x10) next.buttons |= BTN_BT_MODE;
  if (shoulders & 0x20) next.buttons |= BTN_LEFT_STICK;

  // Numbered buttons: 1=left, 2=top, 3=bottom, 4=right.
  if (face & 0x01) next.buttons |= BTN_1;
  if (face & 0x02) next.buttons |= BTN_3;
  if (face & 0x04) next.buttons |= BTN_4;
  if (face & 0x08) next.buttons |= BTN_2;
  if (face & 0x10) next.buttons |= BTN_PLUS;

  if (dpad & 0x01) next.buttons |= BTN_UP;
  if (dpad & 0x02) next.buttons |= BTN_DOWN;
  if (dpad & 0x04) next.buttons |= BTN_LEFT;
  if (dpad & 0x08) next.buttons |= BTN_RIGHT;
  if (dpad & 0x10) next.buttons |= BTN_MENU;
  if (dpad & 0x20) next.buttons |= BTN_RIGHT_STICK;

  const uint32_t now = millis();
  portENTER_CRITICAL(&controllerMux);
  controller = next;
  lastValidPacketMs = now;
  portEXIT_CRITICAL(&controllerMux);
}

class MakeblockPacketParser {
public:
  void feed(const uint8_t *data, size_t length) {
    for (size_t i = 0; i < length; ++i) {
      feedByte(data[i]);
    }
  }

private:
  enum ParseState : uint8_t { WAIT_FF, WAIT_55, READ_PAYLOAD };
  ParseState state = WAIT_FF;
  uint8_t payload[8] = {};
  size_t payloadIndex = 0;

  void feedByte(uint8_t value) {
    switch (state) {
      case WAIT_FF:
        if (value == 0xFF) state = WAIT_55;
        break;

      case WAIT_55:
        if (value == 0x55) {
          payloadIndex = 0;
          state = READ_PAYLOAD;
        } else if (value != 0xFF) {
          state = WAIT_FF;
        }
        break;

      case READ_PAYLOAD:
        payload[payloadIndex++] = value;
        if (payloadIndex == sizeof(payload)) {
          decodePacket(payload);
          payloadIndex = 0;
          state = WAIT_FF;
        }
        break;
    }
  }
};

static MakeblockPacketParser packetParser;

class ControllerWriteCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    auto value = characteristic->getValue();
    if (value.length() == 0) return;

    packetParser.feed(
      reinterpret_cast<const uint8_t *>(value.c_str()),
      value.length()
    );
  }
};

class ControllerServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *server) override {
    (void)server;
    connectedEvent = true;
  }

  void onDisconnect(BLEServer *server) override {
    (void)server;
    disconnectedEvent = true;
    restartAdvertising = true;
  }
};

static ControllerWriteCallbacks writeCallbacks;
static ControllerServerCallbacks serverCallbacks;

static void startMakeblockBle() {
  BLEDevice::init(DEVICE_NAME);

  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(&serverCallbacks);

  BLEService *newService = server->createService(SERVICE_NEW);
  BLECharacteristic *newTx = newService->createCharacteristic(
    CHAR_NEW_TX,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  newTx->addDescriptor(new BLE2902());

  BLECharacteristic *newRx = newService->createCharacteristic(
    CHAR_NEW_RX,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  newRx->setCallbacks(&writeCallbacks);
  newService->start();

  BLEService *legacyService = server->createService(SERVICE_LEGACY);
  BLECharacteristic *legacyIo = legacyService->createCharacteristic(
    CHAR_LEGACY_IO,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_WRITE |
    BLECharacteristic::PROPERTY_WRITE_NR |
    BLECharacteristic::PROPERTY_NOTIFY
  );
  legacyIo->setCallbacks(&writeCallbacks);
  legacyIo->addDescriptor(new BLE2902());
  legacyService->start();

  BLEAdvertising *advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(SERVICE_NEW);
  advertising->addServiceUUID(SERVICE_LEGACY);
  advertising->setScanResponse(true);
  advertising->start();
}

struct ButtonLabel {
  PadButton button;
  const char *label;
};

static const ButtonLabel BUTTON_LABELS[] = {
  {BTN_UP, "UP"}, {BTN_DOWN, "DOWN"},
  {BTN_LEFT, "LEFT"}, {BTN_RIGHT, "RIGHT"},
  {BTN_1, "1"}, {BTN_2, "2"}, {BTN_3, "3"}, {BTN_4, "4"},
  {BTN_L1, "L1"}, {BTN_L2, "L2"}, {BTN_R1, "R1"}, {BTN_R2, "R2"},
  {BTN_LEFT_STICK, "L-STICK"}, {BTN_RIGHT_STICK, "R-STICK"},
  {BTN_PLUS, "+"}, {BTN_MENU, "MENU"}, {BTN_BT_MODE, "BT"}
};

static void printControllerState(const ControllerState &pad) {
  if (!pad.online) {
    Serial.println("DATA: no valid packets -> FAILSAFE STOP");
    return;
  }

  int16_t leftMotor = 0;
  int16_t rightMotor = 0;
  mixRightStick(pad, leftMotor, rightMotor);

  Serial.printf(
    "LX=%4d  LY=%4d  RX=%4d  RY=%4d | MOTOR L=%4d R=%4d | BTN: ",
    pad.lx, pad.ly, pad.rx, pad.ry, leftMotor, rightMotor
  );

  bool anyButton = false;
  for (const ButtonLabel &item : BUTTON_LABELS) {
    if (pad.pressed(item.button)) {
      if (anyButton) Serial.print(',');
      Serial.print(item.label);
      anyButton = true;
    }
  }
  if (!anyButton) Serial.print('-');
  Serial.println();
}

// This is the integration point for your robot, manipulator or other project.
// All values are already decoded here. Do not drive motors when pad.online=false.
static void useController(const ControllerState &pad) {
  if (!pad.online) {
    motorStop();
    return;
  }

  int16_t leftMotor = 0;
  int16_t rightMotor = 0;
  mixRightStick(pad, leftMotor, rightMotor);

  setLeftMotor(leftMotor);
  setRightMotor(rightMotor);
}

void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(LEFT_MOTOR_FORWARD_PIN, OUTPUT);
  pinMode(LEFT_MOTOR_REVERSE_PIN, OUTPUT);
  pinMode(RIGHT_MOTOR_FORWARD_PIN, OUTPUT);
  pinMode(RIGHT_MOTOR_REVERSE_PIN, OUTPUT);
  motorStop();

  Serial.println();
  Serial.println("STEP 4: decoded controller + motor control");
  Serial.println("ESP32 + Makeblock MBBTCTR01");
  Serial.println("Starting Makeblock-compatible BLE module...");
  startMakeblockBle();
  Serial.println("Ready. Hold the Bluetooth button on the controller to pair.");
}

void loop() {
  if (connectedEvent) {
    connectedEvent = false;
    Serial.println("BLE: controller connected");
  }

  if (disconnectedEvent) {
    disconnectedEvent = false;
    setControllerOffline();
    Serial.println("BLE: controller disconnected -> FAILSAFE STOP");
  }

  if (restartAdvertising) {
    restartAdvertising = false;
    delay(100);
    BLEDevice::startAdvertising();
    Serial.println("BLE: advertising restarted");
  }

  uint32_t lastPacketCopy;
  portENTER_CRITICAL(&controllerMux);
  lastPacketCopy = lastValidPacketMs;
  portEXIT_CRITICAL(&controllerMux);

  ControllerState pad = readController();
  if (pad.online && (millis() - lastPacketCopy > FAILSAFE_MS)) {
    setControllerOffline();
    pad = readController();
  }

  useController(pad);

  static ControllerState lastPrinted;
  static bool firstPrint = true;
  if (firstPrint || !statesEqual(pad, lastPrinted)) {
    printControllerState(pad);
    lastPrinted = pad;
    firstPrint = false;
  }

  delay(10);
}
