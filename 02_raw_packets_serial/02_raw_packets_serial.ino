#include <Arduino.h>
#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>

// Этап 2. ESP32 принимает BLE-записи пульта и печатает все байты в HEX.
// Заголовок, длина, контрольная сумма, оси и кнопки пока не анализируются.

static const char *DEVICE_NAME = "Makeblock_LE";
static const char *SERVICE_NEW = "0000ffe1-0000-1000-8000-00805f9b34fb";
static const char *CHAR_NEW_TX = "0000ffe2-0000-1000-8000-00805f9b34fb";
static const char *CHAR_NEW_RX = "0000ffe3-0000-1000-8000-00805f9b34fb";
static const char *SERVICE_LEGACY = "0000ffe0-0000-1000-8000-00805f9b34fb";
static const char *CHAR_LEGACY_IO = "0000ffe1-0000-1000-8000-00805f9b34fb";

static volatile bool connectedEvent = false;
static volatile bool disconnectedEvent = false;
static volatile bool restartAdvertising = false;
static volatile uint32_t writeCounter = 0;

static void printHex(const uint8_t *data, size_t length) {
  for (size_t i = 0; i < length; ++i) {
    if (data[i] < 0x10) Serial.print('0');
    Serial.print(data[i], HEX);
    Serial.print(i + 1 == length ? '\n' : ' ');
  }
}

class ControllerWriteCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    auto value = characteristic->getValue();
    if (value.length() == 0) return;

    const uint8_t *data = reinterpret_cast<const uint8_t *>(value.c_str());
    const uint32_t number = ++writeCounter;

    Serial.printf(
      "BLE WRITE #%lu, %u byte(s): ",
      static_cast<unsigned long>(number),
      static_cast<unsigned>(value.length())
    );
    printHex(data, value.length());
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

void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println();
  Serial.println("STEP 2: raw BLE writes -> Serial HEX");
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
    Serial.println("BLE: controller disconnected");
  }

  if (restartAdvertising) {
    restartAdvertising = false;
    delay(100);
    BLEDevice::startAdvertising();
    Serial.println("BLE: advertising restarted");
  }

  delay(10);
}
