#include <Arduino.h>
#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>

// Этап 5. ESP32-C3 принимает BLE-пульт MBBTCTR01 и работает как UART-мост.
// Arduino получает готовую текстовую строку: четыре оси, состояние связи и
// отдельный флаг 0/1 для каждой кнопки. Управления моторами в этом скетче нет.

static const char *DEVICE_NAME = "Makeblock_LE";
static const char *SERVICE_NEW = "0000ffe1-0000-1000-8000-00805f9b34fb";
static const char *CHAR_NEW_TX = "0000ffe2-0000-1000-8000-00805f9b34fb";
static const char *CHAR_NEW_RX = "0000ffe3-0000-1000-8000-00805f9b34fb";
static const char *SERVICE_LEGACY = "0000ffe0-0000-1000-8000-00805f9b34fb";
static const char *CHAR_LEGACY_IO = "0000ffe1-0000-1000-8000-00805f9b34fb";

// GPIO4 (TX) подключается к RX Arduino. Мост передаёт данные в одну сторону.
// Если выбранная ESP32-C3 заняла GPIO4 другой функцией, вывод можно изменить.
static const int8_t UART_RX_PIN = -1;
static const int8_t UART_TX_PIN = 4;
static const uint32_t UART_BAUD_RATE = 57600;

// Не чаще 20 строк/с, но не реже одной строки в 200 мс.
static const uint32_t UART_MIN_PERIOD_MS = 50;
static const uint32_t UART_HEARTBEAT_MS = 200;
static const uint32_t DATA_TIMEOUT_MS = 350;
static const int16_t AXIS_DEAD_ZONE = 8;

// true выводит UART-строки также в USB Serial Monitor.
// Для обычной работы моста лучше оставить false.
static const bool MIRROR_UART_TO_USB = false;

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
  BTN_MENU        = 1UL << 14,
  BTN_RIGHT_STICK = 1UL << 15,
  BTN_BT_MODE     = 1UL << 16
};

struct ControllerState {
  int16_t lx = 0;
  int16_t ly = 0;
  int16_t rx = 0;
  int16_t ry = 0;
  uint32_t buttons = 0;
  bool online = false;

  bool pressed(PadButton button) const {
    return (buttons & static_cast<uint32_t>(button)) != 0;
  }
};

static ControllerState controller;
static uint32_t controllerVersion = 0;
static uint32_t lastValidPacketMs = 0;
static uint32_t invalidPacketCount = 0;
static bool newInvalidPacket = false;
static portMUX_TYPE controllerMux = portMUX_INITIALIZER_UNLOCKED;

static volatile bool connectedEvent = false;
static volatile bool disconnectedEvent = false;
static volatile bool restartAdvertising = false;
static volatile bool forceUartSend = false;

static uint32_t lastSentControllerVersion = UINT32_MAX;
static uint32_t lastUartSendMs = 0;
static uint32_t uartSequence = 0;

static int16_t decodeAxis(uint8_t raw, bool invert) {
  int16_t value = 2 * (static_cast<int16_t>(raw) - 128);
  if (invert) value = -value;

  if (value <= -254) value = -255;
  if (value >= 254) value = 255;
  if (abs(value) <= AXIS_DEAD_ZONE) value = 0;
  return value;
}

static void setControllerOffline() {
  portENTER_CRITICAL(&controllerMux);
  controller = ControllerState{};
  ++controllerVersion;
  portEXIT_CRITICAL(&controllerMux);
}

static void decodePacket(const uint8_t payload[8]) {
  uint8_t calculatedChecksum = 0;
  for (size_t i = 0; i < 7; ++i) {
    calculatedChecksum = static_cast<uint8_t>(calculatedChecksum + payload[i]);
  }

  if (calculatedChecksum != payload[7]) {
    portENTER_CRITICAL(&controllerMux);
    ++invalidPacketCount;
    newInvalidPacket = true;
    portEXIT_CRITICAL(&controllerMux);
    return;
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

  portENTER_CRITICAL(&controllerMux);
  controller = next;
  ++controllerVersion;
  lastValidPacketMs = millis();
  portEXIT_CRITICAL(&controllerMux);
}

class MakeblockPacketParser {
public:
  void feed(const uint8_t *data, size_t length) {
    for (size_t i = 0; i < length; ++i) feedByte(data[i]);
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
    forceUartSend = true;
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

static uint8_t buttonDigit(const ControllerState &pad, PadButton button) {
  return pad.pressed(button) ? 1 : 0;
}

static uint8_t crc8(const char *text) {
  uint8_t checksum = 0;
  while (*text != '\0') {
    checksum ^= static_cast<uint8_t>(*text++);
    for (uint8_t bit = 0; bit < 8; ++bit) {
      checksum = (checksum & 0x80)
        ? static_cast<uint8_t>((checksum << 1) ^ 0x07)
        : static_cast<uint8_t>(checksum << 1);
    }
  }
  return checksum;
}

static void printChecksummedLine(Stream &output, const char *payload, uint8_t checksum) {
  output.print(payload);
  output.print('*');
  if (checksum < 0x10) output.print('0');
  output.print(checksum, HEX);
  output.println();
}

static bool sendControllerState(const ControllerState &pad) {
  char payload[300];
  const uint32_t sequence = ++uartSequence;

  const int length = snprintf(
    payload,
    sizeof(payload),
    "MB1|SEQ=%lu|ONLINE=%u|LX=%d|LY=%d|RX=%d|RY=%d"
    "|UP=%u|DOWN=%u|LEFT=%u|RIGHT=%u"
    "|B1=%u|B2=%u|B3=%u|B4=%u"
    "|L1=%u|L2=%u|R1=%u|R2=%u"
    "|LEFT_STICK=%u|RIGHT_STICK=%u|PLUS=%u|MENU=%u|BT=%u",
    static_cast<unsigned long>(sequence),
    pad.online ? 1U : 0U,
    pad.lx, pad.ly, pad.rx, pad.ry,
    buttonDigit(pad, BTN_UP),
    buttonDigit(pad, BTN_DOWN),
    buttonDigit(pad, BTN_LEFT),
    buttonDigit(pad, BTN_RIGHT),
    buttonDigit(pad, BTN_1),
    buttonDigit(pad, BTN_2),
    buttonDigit(pad, BTN_3),
    buttonDigit(pad, BTN_4),
    buttonDigit(pad, BTN_L1),
    buttonDigit(pad, BTN_L2),
    buttonDigit(pad, BTN_R1),
    buttonDigit(pad, BTN_R2),
    buttonDigit(pad, BTN_LEFT_STICK),
    buttonDigit(pad, BTN_RIGHT_STICK),
    buttonDigit(pad, BTN_PLUS),
    buttonDigit(pad, BTN_MENU),
    buttonDigit(pad, BTN_BT_MODE)
  );

  if (length < 0 || static_cast<size_t>(length) >= sizeof(payload)) {
    Serial.println("UART ERROR: output line does not fit in buffer");
    return false;
  }

  const uint8_t checksum = crc8(payload);
  printChecksummedLine(Serial1, payload, checksum);
  if (MIRROR_UART_TO_USB) printChecksummedLine(Serial, payload, checksum);
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(300);

  // RX отключён: для передачи состояния пульта нужен только канал C3 -> Arduino.
  Serial1.begin(UART_BAUD_RATE, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);

  Serial.println();
  Serial.println("STEP 5: ESP32-C3 Makeblock BLE -> UART bridge");
  Serial.printf("UART: TX=GPIO%d, %lu baud, 8N1\n", UART_TX_PIN,
                static_cast<unsigned long>(UART_BAUD_RATE));
  startMakeblockBle();
  Serial.println("Ready. Pair the MBBTCTR01 controller.");
}

void loop() {
  if (connectedEvent) {
    connectedEvent = false;
    Serial.println("BLE: controller connected");
  }

  if (disconnectedEvent) {
    disconnectedEvent = false;
    setControllerOffline();
    Serial.println("BLE: controller disconnected -> UART ONLINE=0");
  }

  if (restartAdvertising) {
    restartAdvertising = false;
    delay(100);
    BLEDevice::startAdvertising();
    Serial.println("BLE: advertising restarted");
  }

  ControllerState pad;
  uint32_t stateVersion;
  uint32_t lastPacketTime;
  uint32_t badPacketNumber;
  bool printInvalid;

  portENTER_CRITICAL(&controllerMux);
  pad = controller;
  stateVersion = controllerVersion;
  lastPacketTime = lastValidPacketMs;
  badPacketNumber = invalidPacketCount;
  printInvalid = newInvalidPacket;
  newInvalidPacket = false;
  portEXIT_CRITICAL(&controllerMux);

  if (printInvalid) {
    Serial.printf("BLE PACKET ERROR: checksum, total=%lu\n",
                  static_cast<unsigned long>(badPacketNumber));
  }

  if (pad.online && (millis() - lastPacketTime > DATA_TIMEOUT_MS)) {
    setControllerOffline();
    forceUartSend = true;
    Serial.println("BLE DATA TIMEOUT -> UART ONLINE=0");

    portENTER_CRITICAL(&controllerMux);
    pad = controller;
    stateVersion = controllerVersion;
    portEXIT_CRITICAL(&controllerMux);
  }

  const uint32_t now = millis();
  const bool stateChanged = stateVersion != lastSentControllerVersion;
  const bool minPeriodPassed = now - lastUartSendMs >= UART_MIN_PERIOD_MS;
  const bool heartbeatDue = now - lastUartSendMs >= UART_HEARTBEAT_MS;
  const bool mustSendNow = forceUartSend;

  if (mustSendNow || (stateChanged && minPeriodPassed) || heartbeatDue) {
    forceUartSend = false;
    if (sendControllerState(pad)) {
      lastSentControllerVersion = stateVersion;
      lastUartSendMs = now;
    }
  }

  delay(2);
}
