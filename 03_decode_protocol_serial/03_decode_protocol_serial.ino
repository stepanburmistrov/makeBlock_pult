#include <Arduino.h>
#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>

// Этап 3. Потоковый парсер протокола MBBTCTR01.
// Программа собирает 10-байтовые пакеты, проверяет контрольную сумму,
// декодирует оси и кнопки, затем выводит результат в Serial.

static const char *DEVICE_NAME = "Makeblock_LE";
static const char *SERVICE_NEW = "0000ffe1-0000-1000-8000-00805f9b34fb";
static const char *CHAR_NEW_TX = "0000ffe2-0000-1000-8000-00805f9b34fb";
static const char *CHAR_NEW_RX = "0000ffe3-0000-1000-8000-00805f9b34fb";
static const char *SERVICE_LEGACY = "0000ffe0-0000-1000-8000-00805f9b34fb";
static const char *CHAR_LEGACY_IO = "0000ffe1-0000-1000-8000-00805f9b34fb";

static const uint32_t DATA_TIMEOUT_MS = 350;
static const int16_t AXIS_DEAD_ZONE = 8;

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

static ControllerState controller;
static uint8_t lastFrame[10] = {};
static uint32_t validPacketCount = 0;
static uint32_t invalidPacketCount = 0;
static uint32_t lastValidPacketMs = 0;
static bool newValidPacket = false;
static bool newInvalidPacket = false;
static portMUX_TYPE controllerMux = portMUX_INITIALIZER_UNLOCKED;

static volatile bool connectedEvent = false;
static volatile bool disconnectedEvent = false;
static volatile bool restartAdvertising = false;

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
  controller.lx = 0;
  controller.ly = 0;
  controller.rx = 0;
  controller.ry = 0;
  controller.buttons = 0;
  controller.online = false;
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

  const uint32_t now = millis();

  portENTER_CRITICAL(&controllerMux);
  controller = next;
  lastFrame[0] = 0xFF;
  lastFrame[1] = 0x55;
  for (size_t i = 0; i < 8; ++i) lastFrame[i + 2] = payload[i];
  ++validPacketCount;
  lastValidPacketMs = now;
  newValidPacket = true;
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

static void printFrameInline(const uint8_t frame[10]) {
  for (size_t i = 0; i < 10; ++i) {
    if (frame[i] < 0x10) Serial.print('0');
    Serial.print(frame[i], HEX);
    if (i < 9) Serial.print(' ');
  }
}

static void printDecodedState(
  const ControllerState &pad,
  const uint8_t frame[10],
  uint32_t packetNumber
) {
  // Один пакет — одна строка. Такой формат удобно читать в Serial Monitor,
  // копировать в таблицу и разбирать внешней программой.
  Serial.printf("#%lu | RAW=", static_cast<unsigned long>(packetNumber));
  printFrameInline(frame);
  Serial.printf(" | LX=%d LY=%d RX=%d RY=%d | BTN=", pad.lx, pad.ly, pad.rx, pad.ry);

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

void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println();
  Serial.println("STEP 3: parse and decode MBBTCTR01 protocol");
  startMakeblockBle();
  Serial.println("Ready. Pair the controller and move its sticks.");
}

void loop() {
  if (connectedEvent) {
    connectedEvent = false;
    Serial.println("BLE: controller connected");
  }

  if (disconnectedEvent) {
    disconnectedEvent = false;
    setControllerOffline();
    Serial.println("BLE: controller disconnected -> state cleared");
  }

  if (restartAdvertising) {
    restartAdvertising = false;
    delay(100);
    BLEDevice::startAdvertising();
    Serial.println("BLE: advertising restarted");
  }

  ControllerState pad;
  uint8_t frame[10];
  uint32_t packetNumber;
  uint32_t badPacketNumber;
  uint32_t lastPacketTime;
  bool printValid;
  bool printInvalid;

  portENTER_CRITICAL(&controllerMux);
  pad = controller;
  for (size_t i = 0; i < 10; ++i) frame[i] = lastFrame[i];
  packetNumber = validPacketCount;
  badPacketNumber = invalidPacketCount;
  lastPacketTime = lastValidPacketMs;
  printValid = newValidPacket;
  printInvalid = newInvalidPacket;
  newValidPacket = false;
  newInvalidPacket = false;
  portEXIT_CRITICAL(&controllerMux);

  if (printValid) {
    printDecodedState(pad, frame, packetNumber);
  }

  if (printInvalid) {
    Serial.printf(
      "FRAME ERROR: checksum mismatch, invalid packets=%lu\n",
      static_cast<unsigned long>(badPacketNumber)
    );
  }

  if (pad.online && (millis() - lastPacketTime > DATA_TIMEOUT_MS)) {
    setControllerOffline();
    Serial.println("DATA TIMEOUT: controller state cleared");
  }

  delay(10);
}
