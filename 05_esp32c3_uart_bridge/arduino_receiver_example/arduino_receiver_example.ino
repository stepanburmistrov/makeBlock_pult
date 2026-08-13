#include <Arduino.h>
#include <ServoTimer2.h>

// Arduino Nano: приём MB1 от ESP32-C3 и управление RobotX.
// ESP32-C3 GPIO4 TX -> Arduino Nano D0/RX. Общая земля обязательна.
// На время загрузки скетча провод от ESP32-C3 к D0/RX нужно отключать.

static const uint32_t CONTROLLER_BAUD_RATE = 57600;
static const uint32_t CONTROLLER_TIMEOUT_MS = 500;
static const bool DEBUG_SERIAL = true;

// Проверенная распиновка моторов RobotX.
static const uint8_t LEFT_DIR_PIN = 5;
static const uint8_t LEFT_PWM_PIN = 6;
static const uint8_t RIGHT_DIR_PIN = 8;
static const uint8_t RIGHT_PWM_PIN = 9;

// Правый стик: RY — скорость, RX — поворот.
// Моторы этого робота начинают надёжно вращаться от ШИМ 100.
static const int16_t MOTOR_COMMAND_DEAD_ZONE = 12;
static const uint8_t MIN_MOTOR_PWM = 100;

// 0.0 — поворот отключён; 1.0 — внутреннее колесо может полностью остановиться.
// При движении поворот выполняется по дуге, без реверса внутреннего колеса.
static const float TURN_SENSITIVITY = 0.75f;

// Сервоприводы из исходной рабочей прошивки RobotX.
static const uint8_t LEFT_SERVO_PIN = A4;
static const uint8_t RIGHT_SERVO_PIN = 7;
static const int16_t SERVO_MIN_ANGLE = 0;
static const int16_t SERVO_MAX_ANGLE = 180;
static const int16_t SERVO_STEP = 1;
static const uint32_t SERVO_INTERVAL_MS = 5;
static const uint32_t SERVO_DETACH_DELAY_MS = 200;

struct ControllerState {
  uint32_t sequence = 0;
  bool online = false;
  int16_t lx = 0;
  int16_t ly = 0;
  int16_t rx = 0;
  int16_t ry = 0;
  bool up = false;
  bool down = false;
  bool left = false;
  bool right = false;
  bool b1 = false;
  bool b2 = false;
  bool b3 = false;
  bool b4 = false;
  bool l1 = false;
  bool l2 = false;
  bool r1 = false;
  bool r2 = false;
  bool leftStick = false;
  bool rightStick = false;
  bool plus = false;
  bool menu = false;
  bool bt = false;
};

static ControllerState pad;
static uint32_t lastControllerLineMs = 0;

static char lineBuffer[300];
static size_t lineLength = 0;
static bool lineOverflow = false;

static ServoTimer2 leftServo;
static ServoTimer2 rightServo;
static int16_t leftServoAngle = 90;
static int16_t rightServoAngle = 90;
static bool leftServoAttached = false;
static bool rightServoAttached = false;
static bool leftServoUp = false;
static bool leftServoDown = false;
static bool rightServoUp = false;
static bool rightServoDown = false;
static uint32_t leftServoLastActiveMs = 0;
static uint32_t rightServoLastActiveMs = 0;
static uint32_t lastServoStepMs = 0;

static int16_t leftMotorCommand = 0;
static int16_t rightMotorCommand = 0;

enum FieldBit : uint8_t {
  F_SEQ, F_ONLINE, F_LX, F_LY, F_RX, F_RY,
  F_UP, F_DOWN, F_LEFT, F_RIGHT,
  F_B1, F_B2, F_B3, F_B4,
  F_L1, F_L2, F_R1, F_R2,
  F_LEFT_STICK, F_RIGHT_STICK, F_PLUS, F_MENU, F_BT,
  FIELD_COUNT
};

static const uint32_t REQUIRED_FIELDS = (1UL << FIELD_COUNT) - 1UL;

static int8_t hexDigit(char value) {
  if (value >= '0' && value <= '9') return value - '0';
  if (value >= 'A' && value <= 'F') return value - 'A' + 10;
  if (value >= 'a' && value <= 'f') return value - 'a' + 10;
  return -1;
}

static bool checkAndRemoveChecksum(char *line) {
  char *separator = strrchr(line, '*');
  if (separator == nullptr || separator[1] == '\0' || separator[2] == '\0' ||
      separator[3] != '\0') {
    return false;
  }

  const int8_t high = hexDigit(separator[1]);
  const int8_t low = hexDigit(separator[2]);
  if (high < 0 || low < 0) return false;
  const uint8_t received = static_cast<uint8_t>((high << 4) | low);

  *separator = '\0';
  uint8_t calculated = 0;
  for (const char *cursor = line; *cursor != '\0'; ++cursor) {
    calculated ^= static_cast<uint8_t>(*cursor);
    for (uint8_t bit = 0; bit < 8; ++bit) {
      calculated = (calculated & 0x80)
        ? static_cast<uint8_t>((calculated << 1) ^ 0x07)
        : static_cast<uint8_t>(calculated << 1);
    }
  }
  return calculated == received;
}

static bool parseLongValue(const char *text, long &result) {
  char *end = nullptr;
  result = strtol(text, &end, 10);
  return end != text && *end == '\0';
}

static bool parseBoolValue(const char *text, bool &result) {
  if (strcmp(text, "0") == 0) {
    result = false;
    return true;
  }
  if (strcmp(text, "1") == 0) {
    result = true;
    return true;
  }
  return false;
}

static bool parseAxisValue(const char *text, int16_t &result) {
  long value;
  if (!parseLongValue(text, value) || value < -255 || value > 255) return false;
  result = static_cast<int16_t>(value);
  return true;
}

static bool parseControllerLine(char *line, ControllerState &result) {
  if (!checkAndRemoveChecksum(line)) return false;

  ControllerState next;
  uint32_t seen = 0;

  char *token = strtok(line, "|");
  if (token == nullptr || strcmp(token, "MB1") != 0) return false;

  while ((token = strtok(nullptr, "|")) != nullptr) {
    char *equals = strchr(token, '=');
    if (equals == nullptr) continue;
    *equals = '\0';
    const char *key = token;
    const char *value = equals + 1;
    if (strcmp(key, "SEQ") == 0) {
      char *end = nullptr;
      const unsigned long sequence = strtoul(value, &end, 10);
      if (end == value || *end != '\0') return false;
      next.sequence = sequence;
      seen |= 1UL << F_SEQ;
    } else if (strcmp(key, "ONLINE") == 0) {
      if (!parseBoolValue(value, next.online)) return false;
      seen |= 1UL << F_ONLINE;
    } else if (strcmp(key, "LX") == 0) {
      if (!parseAxisValue(value, next.lx)) return false;
      seen |= 1UL << F_LX;
    } else if (strcmp(key, "LY") == 0) {
      if (!parseAxisValue(value, next.ly)) return false;
      seen |= 1UL << F_LY;
    } else if (strcmp(key, "RX") == 0) {
      if (!parseAxisValue(value, next.rx)) return false;
      seen |= 1UL << F_RX;
    } else if (strcmp(key, "RY") == 0) {
      if (!parseAxisValue(value, next.ry)) return false;
      seen |= 1UL << F_RY;
    } else if (strcmp(key, "UP") == 0) {
      if (!parseBoolValue(value, next.up)) return false;
      seen |= 1UL << F_UP;
    } else if (strcmp(key, "DOWN") == 0) {
      if (!parseBoolValue(value, next.down)) return false;
      seen |= 1UL << F_DOWN;
    } else if (strcmp(key, "LEFT") == 0) {
      if (!parseBoolValue(value, next.left)) return false;
      seen |= 1UL << F_LEFT;
    } else if (strcmp(key, "RIGHT") == 0) {
      if (!parseBoolValue(value, next.right)) return false;
      seen |= 1UL << F_RIGHT;
    } else if (strcmp(key, "B1") == 0) {
      if (!parseBoolValue(value, next.b1)) return false;
      seen |= 1UL << F_B1;
    } else if (strcmp(key, "B2") == 0) {
      if (!parseBoolValue(value, next.b2)) return false;
      seen |= 1UL << F_B2;
    } else if (strcmp(key, "B3") == 0) {
      if (!parseBoolValue(value, next.b3)) return false;
      seen |= 1UL << F_B3;
    } else if (strcmp(key, "B4") == 0) {
      if (!parseBoolValue(value, next.b4)) return false;
      seen |= 1UL << F_B4;
    } else if (strcmp(key, "L1") == 0) {
      if (!parseBoolValue(value, next.l1)) return false;
      seen |= 1UL << F_L1;
    } else if (strcmp(key, "L2") == 0) {
      if (!parseBoolValue(value, next.l2)) return false;
      seen |= 1UL << F_L2;
    } else if (strcmp(key, "R1") == 0) {
      if (!parseBoolValue(value, next.r1)) return false;
      seen |= 1UL << F_R1;
    } else if (strcmp(key, "R2") == 0) {
      if (!parseBoolValue(value, next.r2)) return false;
      seen |= 1UL << F_R2;
    } else if (strcmp(key, "LEFT_STICK") == 0) {
      if (!parseBoolValue(value, next.leftStick)) return false;
      seen |= 1UL << F_LEFT_STICK;
    } else if (strcmp(key, "RIGHT_STICK") == 0) {
      if (!parseBoolValue(value, next.rightStick)) return false;
      seen |= 1UL << F_RIGHT_STICK;
    } else if (strcmp(key, "PLUS") == 0) {
      if (!parseBoolValue(value, next.plus)) return false;
      seen |= 1UL << F_PLUS;
    } else if (strcmp(key, "MENU") == 0) {
      if (!parseBoolValue(value, next.menu)) return false;
      seen |= 1UL << F_MENU;
    } else if (strcmp(key, "BT") == 0) {
      if (!parseBoolValue(value, next.bt)) return false;
      seen |= 1UL << F_BT;
    } else {
      // Неизвестные поля разрешены для будущих версий протокола.
    }
  }

  if (seen != REQUIRED_FIELDS) return false;

  // При потере BLE-связи любое управление принудительно сбрасывается.
  if (!next.online) {
    const uint32_t sequence = next.sequence;
    next = ControllerState{};
    next.sequence = sequence;
  }

  result = next;
  return true;
}

// Эта реализация DIR/PWM перенесена из проверенной прошивки RobotX без
// изменения полярности. Для отрицательной скорости ШИМ этого драйвера инверсный.
static void setLeftMotor(int speed) {
  speed = constrain(speed, -255, 255);

  if (speed > 0) {
    digitalWrite(LEFT_DIR_PIN, LOW);
    analogWrite(LEFT_PWM_PIN, speed);
  } else if (speed < 0) {
    digitalWrite(LEFT_DIR_PIN, HIGH);
    analogWrite(LEFT_PWM_PIN, 255 + speed);
  } else {
    digitalWrite(LEFT_DIR_PIN, LOW);
    analogWrite(LEFT_PWM_PIN, 0);
  }
}

static void setRightMotor(int speed) {
  speed = constrain(speed, -255, 255);

  if (speed > 0) {
    digitalWrite(RIGHT_DIR_PIN, LOW);
    analogWrite(RIGHT_PWM_PIN, speed);
  } else if (speed < 0) {
    digitalWrite(RIGHT_DIR_PIN, HIGH);
    analogWrite(RIGHT_PWM_PIN, 255 + speed);
  } else {
    digitalWrite(RIGHT_DIR_PIN, LOW);
    analogWrite(RIGHT_PWM_PIN, 0);
  }
}

static int16_t applyMotorStartThreshold(int16_t command) {
  command = static_cast<int16_t>(constrain(static_cast<int>(command), -255, 255));
  const int16_t magnitude = abs(command);
  if (magnitude <= MOTOR_COMMAND_DEAD_ZONE) return 0;

  const int16_t pwm = static_cast<int16_t>(map(
    magnitude,
    MOTOR_COMMAND_DEAD_ZONE + 1,
    255,
    MIN_MOTOR_PWM,
    255
  ));
  return command > 0 ? pwm : -pwm;
}

// Правый стик управляет дифференциальным приводом.
// Во время движения уменьшается скорость только внутреннего колеса — робот
// идёт по дуге. При RY=0 стик RX разворачивает робот на месте.
static void mixRightStick(
  const ControllerState &state,
  int16_t &left,
  int16_t &right
) {
  const int16_t throttle = state.ry;
  const int16_t steering = state.rx;
  const float sensitivity = constrain(TURN_SENSITIVITY, 0.0f, 1.0f);

  if (abs(throttle) <= MOTOR_COMMAND_DEAD_ZONE) {
    const int16_t spin = static_cast<int16_t>(steering * sensitivity);
    left = spin;
    right = -spin;
    return;
  }

  left = throttle;
  right = throttle;

  if (abs(steering) <= MOTOR_COMMAND_DEAD_ZONE) return;

  const int16_t reduction = static_cast<int16_t>(
    abs(throttle) * (abs(steering) / 255.0f) * sensitivity + 0.5f
  );

  if (steering > 0) {
    if (throttle > 0) right = throttle - reduction;
    else              left = throttle + reduction;
  } else {
    if (throttle > 0) left = throttle - reduction;
    else              right = throttle + reduction;
  }
}

static void stopMotors() {
  leftMotorCommand = 0;
  rightMotorCommand = 0;
  setLeftMotor(0);
  setRightMotor(0);
}

static int angleToPulse(int angle) {
  angle = constrain(angle, 0, 180);
  return map(angle, 0, 180, 750, 2250);
}

static void writeServoAngle(ServoTimer2 &servo, int angle) {
  servo.write(angleToPulse(angle));
}

static void attachLeftServoIfNeeded() {
  if (!leftServoAttached) {
    leftServo.attach(LEFT_SERVO_PIN);
    leftServoAttached = true;
    writeServoAngle(leftServo, leftServoAngle);
  }
  leftServoLastActiveMs = millis();
}

static void attachRightServoIfNeeded() {
  if (!rightServoAttached) {
    rightServo.attach(RIGHT_SERVO_PIN);
    rightServoAttached = true;
    writeServoAngle(rightServo, rightServoAngle);
  }
  rightServoLastActiveMs = millis();
}

static void stopServoButtons() {
  const bool leftWasMoving = leftServoUp || leftServoDown;
  const bool rightWasMoving = rightServoUp || rightServoDown;
  leftServoUp = false;
  leftServoDown = false;
  rightServoUp = false;
  rightServoDown = false;
  const uint32_t now = millis();
  if (leftWasMoving) leftServoLastActiveMs = now;
  if (rightWasMoving) rightServoLastActiveMs = now;
}

static void setServoButtonsFromPad(const ControllerState &state) {
  // Одновременное нажатие двух противоположных кнопок означает остановку.
  leftServoUp = state.l1 && !state.l2;
  leftServoDown = state.l2 && !state.l1;

  // Правая серва установлена зеркально, поэтому внутренние направления
  // намеренно переставлены: R1 поднимает, R2 опускает механизм.
  rightServoDown = state.r1 && !state.r2;
  rightServoUp = state.r2 && !state.r1;
}

static void detachServosIfNeeded(uint32_t now) {
  const bool leftMoving = leftServoUp || leftServoDown;
  const bool rightMoving = rightServoUp || rightServoDown;

  if (leftServoAttached && !leftMoving &&
      now - leftServoLastActiveMs >= SERVO_DETACH_DELAY_MS) {
    leftServo.detach();
    leftServoAttached = false;
  }

  if (rightServoAttached && !rightMoving &&
      now - rightServoLastActiveMs >= SERVO_DETACH_DELAY_MS) {
    rightServo.detach();
    rightServoAttached = false;
  }
}

static void updateServos() {
  const uint32_t now = millis();
  if (now - lastServoStepMs < SERVO_INTERVAL_MS) {
    detachServosIfNeeded(now);
    return;
  }
  lastServoStepMs = now;

  if (leftServoUp || leftServoDown) {
    attachLeftServoIfNeeded();
    leftServoAngle += leftServoUp ? -SERVO_STEP : SERVO_STEP;
    leftServoAngle = constrain(
      leftServoAngle,
      SERVO_MIN_ANGLE,
      SERVO_MAX_ANGLE
    );
    writeServoAngle(leftServo, leftServoAngle);
    leftServoLastActiveMs = now;
  }

  if (rightServoUp || rightServoDown) {
    attachRightServoIfNeeded();
    rightServoAngle += rightServoUp ? -SERVO_STEP : SERVO_STEP;
    rightServoAngle = constrain(
      rightServoAngle,
      SERVO_MIN_ANGLE,
      SERVO_MAX_ANGLE
    );
    writeServoAngle(rightServo, rightServoAngle);
    rightServoLastActiveMs = now;
  }

  detachServosIfNeeded(now);
}

static void stopRobot() {
  stopMotors();
  stopServoButtons();
}

static void useController() {
  if (!pad.online) {
    stopRobot();
    return;
  }

  int16_t left = 0;
  int16_t right = 0;
  mixRightStick(pad, left, right);
  leftMotorCommand = applyMotorStartThreshold(left);
  rightMotorCommand = applyMotorStartThreshold(right);
  setLeftMotor(leftMotorCommand);
  setRightMotor(rightMotorCommand);
  setServoButtonsFromPad(pad);
}

static void acceptLine() {
  if (lineOverflow || lineLength == 0) {
    lineLength = 0;
    lineOverflow = false;
    return;
  }

  lineBuffer[lineLength] = '\0';
  ControllerState next;
  if (parseControllerLine(lineBuffer, next)) {
    pad = next;
    lastControllerLineMs = millis();
  } else if (DEBUG_SERIAL) {
    Serial.println(F("MB1 ERROR: damaged or incomplete line"));
  }

  lineLength = 0;
  lineOverflow = false;
}

static void readControllerUart() {
  while (Serial.available() > 0) {
    const char value = static_cast<char>(Serial.read());

    if (value == '\n') {
      acceptLine();
    } else if (value != '\r') {
      if (lineLength < sizeof(lineBuffer) - 1) {
        lineBuffer[lineLength++] = value;
      } else {
        lineOverflow = true;
      }
    }
  }
}

static void printControllerState() {
  Serial.print(F("SEQ=")); Serial.print(pad.sequence);
  Serial.print(F(" ONLINE=")); Serial.print(pad.online ? 1 : 0);
  Serial.print(F(" RX=")); Serial.print(pad.rx);
  Serial.print(F(" RY=")); Serial.print(pad.ry);
  Serial.print(F(" MOTOR_L=")); Serial.print(leftMotorCommand);
  Serial.print(F(" MOTOR_R=")); Serial.print(rightMotorCommand);
  Serial.print(F(" L1=")); Serial.print(pad.l1 ? 1 : 0);
  Serial.print(F(" L2=")); Serial.print(pad.l2 ? 1 : 0);
  Serial.print(F(" R1=")); Serial.print(pad.r1 ? 1 : 0);
  Serial.print(F(" R2=")); Serial.print(pad.r2 ? 1 : 0);
  Serial.print(F(" SERVO_L=")); Serial.print(leftServoAngle);
  Serial.print(F(" SERVO_R=")); Serial.println(rightServoAngle);
}

void setup() {
  Serial.begin(CONTROLLER_BAUD_RATE);

  pinMode(LEFT_DIR_PIN, OUTPUT);
  pinMode(LEFT_PWM_PIN, OUTPUT);
  pinMode(RIGHT_DIR_PIN, OUTPUT);
  pinMode(RIGHT_PWM_PIN, OUTPUT);

  stopRobot();
  if (DEBUG_SERIAL) {
    Serial.println(F("RobotX Nano: MB1 receiver ready, UART 57600"));
  }
}

void loop() {
  readControllerUart();

  // Независимая защита Arduino: если UART пропал, всё управление сбрасывается.
  if (pad.online && millis() - lastControllerLineMs > CONTROLLER_TIMEOUT_MS) {
    pad = ControllerState{};
    stopRobot();
    if (DEBUG_SERIAL) {
      Serial.println(F("MB1 TIMEOUT: robot stopped"));
    }
  }

  useController();
  updateServos();

  static uint32_t lastPrintMs = 0;
  if (DEBUG_SERIAL && millis() - lastPrintMs >= 250) {
    lastPrintMs = millis();
    printControllerState();
  }
}
