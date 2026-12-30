#include "ble_mouse.h"

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <Preferences.h>

// Everything in this namespace is private to this file.
namespace {

constexpr int      PAIR_BUTTON_PIN = 0;
constexpr int      PAIR_RSSI_MIN   = -50;
constexpr uint32_t PAIR_HOLD_MS    = 3000;

const NimBLEUUID HID_SERVICE((uint16_t)0x1812);
const NimBLEUUID HID_REPORT((uint16_t)0x2A4D);
const NimBLEUUID HID_BOOT_MOUSE_IN((uint16_t)0x2A33);
const NimBLEUUID HID_PROTOCOL_MODE((uint16_t)0x2A4E);

Preferences     prefs;
NimBLEClient*   bleClient = nullptr;
NimBLEAddress   targetAddr;
volatile bool   foundTarget = false;
volatile bool   pairingMode = false;
volatile bool   bleUp = false;
std::string     savedAddr;
QueueHandle_t   evQueue = nullptr;

void post(BleKind k, uint8_t b = 0) {
  BleEvt e{k, b, millis()};
  xQueueSend(evQueue, &e, 0);
}

// ---------------- Callbacks ----------------
class ScanCB : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* dev) override {
    if (foundTarget) return;
    if (pairingMode) {
      if (!dev->isAdvertisingService(HID_SERVICE)) return;
      if (dev->getRSSI() < PAIR_RSSI_MIN) return;
      Serial.printf("[BLE] pairing candidate %s rssi=%d name=%s\n",
                    dev->getAddress().toString().c_str(), dev->getRSSI(), dev->getName().c_str());
    } else {
      if (savedAddr.empty()) return;
      bool match = (dev->getAddress().toString() == savedAddr);
      // Bonded mice may reconnect with a private address or without the HID UUID
      if (!match && dev->isConnectable() && NimBLEDevice::isBonded(dev->getAddress())) match = true;
      if (!match) return;
    }
    targetAddr = dev->getAddress();
    foundTarget = true;
    NimBLEDevice::getScan()->stop();
  }
} scanCB;

class ClientCB : public NimBLEClientCallbacks {
  void onDisconnect(NimBLEClient*, int reason) override {
    Serial.printf("[BLE] disconnected (%d)\n", reason);
    bleUp = false;
    post(EV_DISCONNECTED);
  }
} clientCB;

// Runs in the NimBLE host task: keep it short. Queue only.
void onReport(NimBLERemoteCharacteristic*, uint8_t* d, size_t len, bool) {
  static uint8_t last = 0;
  if (len < 3) return;
  if (d[0] != last) { last = d[0]; post(EV_BUTTONS, d[0]); }
}

// ---------------- Connect, bond, subscribe ----------------
bool connectAndSubscribe() {
  if (!bleClient) {
    bleClient = NimBLEDevice::createClient();
    bleClient->setClientCallbacks(&clientCB, false);
    bleClient->setConnectionParams(12, 24, 0, 400);   // 15-30 ms
    bleClient->setConnectTimeout(10000);
  }
  if (!bleClient->connect(targetAddr)) { Serial.println("[BLE] connect failed"); return false; }
  if (!bleClient->secureConnection()) {
    Serial.println("[BLE] security/bonding failed");
    bleClient->disconnect();
    return false;
  }
  NimBLERemoteService* hid = bleClient->getService(HID_SERVICE);
  if (!hid) { Serial.println("[BLE] no HID service"); bleClient->disconnect(); return false; }

  if (auto* pm = hid->getCharacteristic(HID_PROTOCOL_MODE)) {
    uint8_t boot = 0;                                  // boot protocol: fixed report format
    pm->writeValue(&boot, 1, false);
  }
  int subscribed = 0;
  if (auto* boot = hid->getCharacteristic(HID_BOOT_MOUSE_IN))
    if (boot->canNotify() && boot->subscribe(true, onReport)) subscribed++;
  if (!subscribed)
    for (auto* c : hid->getCharacteristics(true))
      if (c->getUUID() == HID_REPORT && c->canNotify() && c->subscribe(true, onReport)) subscribed++;
  if (!subscribed) { bleClient->disconnect(); return false; }

  if (pairingMode) {
    savedAddr = targetAddr.toString();
    prefs.putString("addr", savedAddr.c_str());
    pairingMode = false;
    Serial.printf("[BLE] paired and saved %s\n", savedAddr.c_str());
  } else {
    Serial.println("[BLE] connected");
  }
  bleUp = true;
  post(EV_CONNECTED);
  return true;
}

// All BLE work lives in its own task: connect() blocks for up to 10 s, which must not stall the
// caller's loop().
void bleTask(void*) {
  pinMode(PAIR_BUTTON_PIN, INPUT_PULLUP);
  prefs.begin("mouse", false);
  if (prefs.isKey("addr")) savedAddr = prefs.getString("addr", "").c_str();
  if (savedAddr.empty()) pairingMode = true;

  NimBLEDevice::init("ESP32S3-Host");
  NimBLEDevice::setSecurityAuth(true, false, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
  NimBLEDevice::setPower(9);
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setScanCallbacks(&scanCB, false);
  scan->setActiveScan(false);
  scan->setInterval(160);      // 100 ms
  scan->setWindow(60);         // ~37% duty: the knob to turn if WiFi timing suffers

  Serial.printf("[BLE] host %s -> mouse %s\n", NimBLEDevice::getAddress().toString().c_str(),
                savedAddr.empty() ? "(unpaired - pairing)" : savedAddr.c_str());

  uint32_t heldSince = 0;
  while (true) {
    if (digitalRead(PAIR_BUTTON_PIN) == LOW) {
      if (!heldSince) heldSince = millis();
      if (!pairingMode && millis() - heldSince >= PAIR_HOLD_MS) {
        Serial.println("[BLE] PAIRING MODE - put the mouse in pairing mode, hold it close");
        if (bleClient && bleClient->isConnected()) bleClient->disconnect();
        NimBLEDevice::getScan()->stop();
        NimBLEDevice::deleteAllBonds();
        savedAddr.clear();
        foundTarget = false;
        pairingMode = true;
      }
    } else {
      heldSince = 0;
    }

    bool connected = bleClient && bleClient->isConnected();
    if (!connected) {
      if (foundTarget) {
        foundTarget = false;
        connectAndSubscribe();
      } else if (pairingMode || !savedAddr.empty()) {
        NimBLEScan* s = NimBLEDevice::getScan();
        if (!s->isScanning()) {
          Serial.println(pairingMode ? "[BLE] scanning (pairing)..." : "[BLE] scanning for saved mouse...");
          s->start(30000, false);
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

}  // namespace

// ---------------- Public interface ----------------
void bleMouseBegin() {
  evQueue = xQueueCreate(32, sizeof(BleEvt));
  xTaskCreatePinnedToCore(bleTask, "ble", 8192, NULL, 1, NULL, 1);
}

bool bleMouseReceive(BleEvt& e) {
  return evQueue && xQueueReceive(evQueue, &e, 0) == pdTRUE;
}

bool bleMouseConnected() { return bleUp; }
