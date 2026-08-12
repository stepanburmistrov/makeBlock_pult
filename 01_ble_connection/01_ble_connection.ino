#include <Arduino.h>
#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>

// Этап 1. ESP32 только изображает совместимый BLE-модуль Makeblock.
// Данные пульта на этом этапе ещё не считываются.

static const char *DEVICE_NAME = "Makeblock_LE";

// Профиль, используемый более новыми модулями Makeblock.
static const char *SERVICE_NEW = "0000ffe1-0000-1000-8000-00805f9b34fb";
static const char *CHAR_NEW_TX = "0000ffe2-0000-1000-8000-00805f9b34fb";
static const char *CHAR_NEW_RX = "0000ffe3-0000-1000-8000-00805f9b34fb";

// Совместимый старый профиль FFE0/FFE1.
static const char *SERVICE_LEGACY = "0000ffe0-0000-1000-8000-00805f9b34fb";
static const char *CHAR_LEGACY_IO = "0000ffe1-0000-1000-8000-00805f9b34fb";

static volatile bool connectedEvent = false;
static volatile bool disconnectedEvent = false;
static volatile bool restartAdvertising = false;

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

  // Характеристика пока существует только для совместимости с пультом.
  // Обработчик входящих данных появится на следующем этапе.
  newService->createCharacteristic(
    CHAR_NEW_RX,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  newService->start();

  BLEService *legacyService = server->createService(SERVICE_LEGACY);
  BLECharacteristic *legacyIo = legacyService->createCharacteristic(
    CHAR_LEGACY_IO,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_WRITE |
    BLECharacteristic::PROPERTY_WRITE_NR |
    BLECharacteristic::PROPERTY_NOTIFY
  );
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
  Serial.println("STEP 1: BLE connection only");
  Serial.println("Starting Makeblock-compatible BLE services...");

  startMakeblockBle();

  Serial.println("Ready. Start pairing on the MBBTCTR01 controller.");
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
