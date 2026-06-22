// ble_server.cpp - Nordic UART Service bridge to the ELM327 parser.
#include "ble_server.h"

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

#include "elm327_parser.h"

static BLECharacteristic *s_txChar = nullptr;
static volatile bool s_connected = false;

// One ELM327 state machine for the (single) BLE client.
static Elm327 s_elm;
static String s_buf;

// ResponseSink that fragments the output stream into <=20-byte notifications.
class BleSink : public ResponseSink {
 public:
  void writeBytes(const uint8_t *data, size_t len) override {
    if (!s_connected || !s_txChar) return;
    size_t off = 0;
    while (off < len) {
      size_t chunk = len - off;
      if (chunk > 20) chunk = 20;
      s_txChar->setValue(const_cast<uint8_t *>(data + off), chunk);
      s_txChar->notify();
      off += chunk;
      // Small yield so the BLE stack can flush notifications back-to-back.
      delay(3);
    }
  }
  bool connected() override { return s_connected; }
};

static BleSink s_sink;

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *server) override {
    s_connected = true;
    s_elm.reset();
    s_buf = "";
    g_clientCount++;
  }
  void onDisconnect(BLEServer *server) override {
    s_connected = false;
    s_elm.monitorActive = false;
    g_clientCount--;
    BLEDevice::startAdvertising();  // allow the next client to reconnect
  }
};

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *chr) override {
    std::string v = chr->getValue();
    if (v.empty()) return;
    feedData(s_elm, s_buf, s_sink,
             reinterpret_cast<const uint8_t *>(v.data()), v.size());
  }
};

// Continuously stream raw CAN frames while ATMA monitor mode is active.
static void bleMonitorTask(void *arg) {
  for (;;) {
    if (s_connected && s_elm.monitorActive) {
      pumpMonitorLocked(s_elm, s_sink);
      vTaskDelay(pdMS_TO_TICKS(1));
    } else {
      vTaskDelay(pdMS_TO_TICKS(10));
    }
  }
}

void bleServerBegin() {
  BLEDevice::init(BLE_DEVICE_NAME);

  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());

  BLEService *service = server->createService(NUS_SERVICE_UUID);

  // TX characteristic: notify (ESP -> app).
  s_txChar = service->createCharacteristic(
      NUS_TX_CHAR_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  s_txChar->addDescriptor(new BLE2902());

  // RX characteristic: write (app -> ESP).
  BLECharacteristic *rxChar = service->createCharacteristic(
      NUS_RX_CHAR_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rxChar->setCallbacks(new RxCallbacks());

  service->start();

  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(NUS_SERVICE_UUID);
  adv->setScanResponse(true);
  adv->setMinPreferred(0x06);
  adv->setMinPreferred(0x12);
  BLEDevice::startAdvertising();

  xTaskCreatePinnedToCore(bleMonitorTask, "ble_mon", 6144, nullptr, 5, nullptr, 1);
}
