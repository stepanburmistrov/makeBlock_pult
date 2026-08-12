#include <Arduino.h>

// Пример приёмника текстового протокола MB1 для Arduino Uno/Nano/Mega.
// После успешного разбора актуальное состояние находится в переменной pad.

#define USE_SOFTWARE_SERIAL 1

static const uint32_t CONTROLLER_BAUD_RATE = 57600;
static const uint32_t CONTROLLER_TIMEOUT_MS = 500;

#if USE_SOFTWARE_SERIAL
  #include <SoftwareSerial.h>
  static const uint8_t CONTROLLER_RX_PIN = 2;
  static const uint8_t CONTROLLER_TX_PIN = 3;  // Не подключается к ESP32-C3.
  SoftwareSerial ControllerUart(CONTROLLER_RX_PIN, CONTROLLER_TX_PIN);
#else
  // Для Mega, Leonardo и других плат с дополнительным аппаратным UART.
  #define ControllerUart Serial1
#endif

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
  } else {
    Serial.println("MB1 ERROR: damaged or incomplete line");
  }

  lineLength = 0;
  lineOverflow = false;
}

static void readControllerUart() {
  while (ControllerUart.available() > 0) {
    const char value = static_cast<char>(ControllerUart.read());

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
  Serial.print("ONLINE="); Serial.print(pad.online ? 1 : 0);
  Serial.print(" LX="); Serial.print(pad.lx);
  Serial.print(" LY="); Serial.print(pad.ly);
  Serial.print(" RX="); Serial.print(pad.rx);
  Serial.print(" RY="); Serial.print(pad.ry);
  Serial.print(" B1="); Serial.print(pad.b1 ? 1 : 0);
  Serial.print(" B2="); Serial.print(pad.b2 ? 1 : 0);
  Serial.print(" B3="); Serial.print(pad.b3 ? 1 : 0);
  Serial.print(" B4="); Serial.println(pad.b4 ? 1 : 0);
}

void setup() {
  Serial.begin(115200);
  ControllerUart.begin(CONTROLLER_BAUD_RATE);
  Serial.println("Arduino MB1 UART receiver ready");
}

void loop() {
  readControllerUart();

  // Независимая защита Arduino: если UART пропал, всё управление сбрасывается.
  if (pad.online && millis() - lastControllerLineMs > CONTROLLER_TIMEOUT_MS) {
    pad = ControllerState{};
    Serial.println("MB1 TIMEOUT: controller state cleared");
  }

  // Примеры использования. Здесь можно вызывать функции своего робота.
  if (!pad.online) {
    // stopAllMotors();
  } else {
    // driveByJoystick(pad.ry, pad.rx);
    if (pad.b1) {
      // Действие при удержании кнопки 1.
    }
  }

  static uint32_t lastPrintMs = 0;
  if (millis() - lastPrintMs >= 250) {
    lastPrintMs = millis();
    printControllerState();
  }
}
