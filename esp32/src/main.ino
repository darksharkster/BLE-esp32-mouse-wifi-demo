// ESP32-S3: WiFi + BLE mouse host coexistence test.
//
//  - joins WiFi "kbella", resolves "home.local" via mDNS, connects to TCP port 4321
//  - sends a timer event every second (with how late it was and WiFi/BLE status)
//  - sends every BLE mouse button change (with how long it waited before sending)
//  - sends BLE connected/disconnected events
//
// Wire format: one JSON object per line. See server.py.
// Requires NimBLE-Arduino 2.x (h2zero).
//
// BLE pairing: hold BOOT (GPIO0) for 3 s while running (not during reset: that enters download
// mode), with the mouse in pairing mode within a few cm. The address is saved in NVS.

#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <esp_mac.h>

// ---------------- Config ----------------
static const char*    WIFI_SSID   = "Kbella";
static const char*    WIFI_PASS   = "clean120";
static const char*    SERVER_HOST = "home";      // resolved as home.local (queryHost adds .local)
static const uint16_t SERVER_PORT = 4321;
// Match the stand firmware, which runs with WiFi power save off. This is the setting that
// makes WiFi/BLE contention worst, so it is the one worth testing.
static constexpr bool WIFI_NO_SLEEP = true;

static constexpr int  PAIR_BUTTON_PIN = 0;
static constexpr int  PAIR_RSSI_MIN   = -50;
static constexpr uint32_t PAIR_HOLD_MS = 3000;

// ---------------- BLE state ----------------
static const NimBLEUUID HID_SERVICE((uint16_t)0x1812);
static const NimBLEUUID HID_REPORT((uint16_t)0x2A4D);
static const NimBLEUUID HID_BOOT_MOUSE_IN((uint16_t)0x2A33);
static const NimBLEUUID HID_PROTOCOL_MODE((uint16_t)0x2A4E);

static Preferences     prefs;
static NimBLEClient*   bleClient = nullptr;
static NimBLEAddress   targetAddr;
static volatile bool   foundTarget = false;
static volatile bool   pairingMode = false;
static volatile bool   bleUp = false;
static std::string     savedAddr;

// Events from the BLE side to loop(). Posted by value; ts is millis() at the moment of the event
// so loop() can report how long it sat in the queue.
enum BleKind : uint8_t { EV_BUTTONS, EV_CONNECTED, EV_DISCONNECTED };
struct BleEvt { BleKind kind; uint8_t buttons; uint32_t ts; };
static QueueHandle_t evQueue;

static void post(BleKind k, uint8_t b = 0) {
  BleEvt e{k, b, millis()};
  xQueueSend(evQueue, &e, 0);
}

// ---------------- BLE callbacks ----------------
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
static void onReport(NimBLERemoteCharacteristic*, uint8_t* d, size_t len, bool) {
  static uint8_t last = 0;
  if (len < 3) return;
  if (d[0] != last) { last = d[0]; post(EV_BUTTONS, d[0]); }
}

static bool connectAndSubscribe() {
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
// timer events in loop().
static void bleTask(void*) {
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
                savedAddr.empty() ? "(unpaired - hold BOOT 3 s to pair)" : savedAddr.c_str());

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

// ---------------- WiFi + server connection ----------------
static WiFiClient client;
static uint32_t   lastServerTry = 0;
static uint32_t   lastWifiTry = 0;
static uint32_t   seq = 0;
static char       standId[16];

static void startWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  if (WIFI_NO_SLEEP) WiFi.setSleep(false);
}

// One line, one write. A partial write is treated as a dead connection rather than retried.
static bool sendLine(const char* line, size_t n) {
  if (!client.connected()) return false;
  size_t w = client.write((const uint8_t*)line, n);
  if (w != n) {
    Serial.println("[NET] short write, dropping connection");
    client.stop();
    return false;
  }
  return true;
}

static bool ensureServer(uint32_t now) {
  if (client.connected()) return true;
  if (WiFi.status() != WL_CONNECTED) return false;
  if (now - lastServerTry < 2000) return false;
  lastServerTry = now;

  IPAddress ip = MDNS.queryHost(SERVER_HOST);
  if (ip == IPAddress(0, 0, 0, 0)) {
    Serial.printf("[NET] %s.local did not resolve\n", SERVER_HOST);
    return false;
  }
  client.stop();
  if (!client.connect(ip, SERVER_PORT, 2000)) {
    Serial.printf("[NET] connect %s:%u failed\n", ip.toString().c_str(), (unsigned)SERVER_PORT);
    return false;
  }
  client.setNoDelay(true);
  Serial.printf("[NET] connected to %s:%u\n", ip.toString().c_str(), (unsigned)SERVER_PORT);

  seq = 0;                                  // sequence is per connection
  char buf[192];
  int n = snprintf(buf, sizeof(buf),
      "{\"type\":\"hello\",\"id\":\"%s\",\"ssid\":\"%s\",\"rssi\":%d,\"sleep\":%d,\"up_ms\":%lu}\n",
      standId, WIFI_SSID, (int)WiFi.RSSI(), WiFi.getSleep() ? 1 : 0, (unsigned long)millis());
  sendLine(buf, n);
  return true;
}

static void sendMouse(const BleEvt& e, uint32_t now) {
  static uint8_t prev = 0;
  uint8_t pressed = e.buttons & ~prev, released = prev & ~e.buttons;
  prev = e.buttons;
  Serial.printf("[MOUSE] buttons=0x%02X pressed=0x%02X released=0x%02X\n", e.buttons, pressed, released);
  char buf[160];
  int n = snprintf(buf, sizeof(buf),
      "{\"type\":\"mouse\",\"buttons\":%u,\"pressed\":%u,\"released\":%u,\"lag_ms\":%lu,\"up_ms\":%lu}\n",
      e.buttons, pressed, released, (unsigned long)(now - e.ts), (unsigned long)e.ts);
  sendLine(buf, n);   // if the server is away the event is dropped, and logged above
}

// ---------------- Arduino ----------------
void setup() {
  Serial.begin(115200);
  #if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);     // never let an unread USB CDC port stall the loop
  #endif
  delay(1000);

  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  snprintf(standId, sizeof(standId), "esp-%02X%02X", mac[4], mac[5]);
  Serial.printf("\n=== %s ===\n", standId);

  evQueue = xQueueCreate(32, sizeof(BleEvt));

  // WiFi first, BLE second: both bring up the shared radio, and doing it from two cores at once
  // is an avoidable risk. Mouse use does not depend on WiFi, so BLE starts after at most 15 s.
  startWifi();
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) delay(100);
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[NET] WiFi up: %s rssi %d sleep=%d\n", WiFi.localIP().toString().c_str(),
                  (int)WiFi.RSSI(), WiFi.getSleep() ? 1 : 0);
  } else {
    Serial.println("[NET] WiFi not up yet, carrying on (auto-reconnect)");
  }
  // mDNS is needed for queryHost() to work. The name is for this device and is arbitrary.
  if (!MDNS.begin(standId)) Serial.println("[NET] mDNS start failed");

  xTaskCreatePinnedToCore(bleTask, "ble", 8192, NULL, 1, NULL, 1);
}

void loop() {
  static uint32_t nextTick = millis() + 1000;
  uint32_t now = millis();

  if (WiFi.status() != WL_CONNECTED && now - lastWifiTry > 10000) {
    lastWifiTry = now;
    Serial.println("[NET] WiFi down, reconnecting");
    WiFi.reconnect();
  }

  ensureServer(now);

  // Mouse and BLE events first, so a click is never held up behind the timer send.
  BleEvt e;
  while (xQueueReceive(evQueue, &e, 0) == pdTRUE) {
    now = millis();
    if (e.kind == EV_BUTTONS) {
      sendMouse(e, now);
    } else {
      char buf[96];
      int n = snprintf(buf, sizeof(buf), "{\"type\":\"ble\",\"state\":\"%s\",\"up_ms\":%lu}\n",
                       e.kind == EV_CONNECTED ? "connected" : "disconnected", (unsigned long)e.ts);
      sendLine(buf, n);
    }
  }

  now = millis();
  if ((int32_t)(now - nextTick) >= 0) {
    // late_ms is how far past its scheduled instant this tick actually ran: the loop being held up
    // (a blocking connect, a slow write) shows up here, and the server's arrival interval shows
    // what the network added on top.
    uint32_t late = now - nextTick;
    nextTick += 1000;
    if ((int32_t)(now - nextTick) >= 0) nextTick = now + 1000;   // fell more than a tick behind: resync

    char buf[192];
    int n = snprintf(buf, sizeof(buf),
        "{\"type\":\"timer\",\"seq\":%lu,\"up_ms\":%lu,\"late_ms\":%lu,\"rssi\":%d,\"ble\":%d,\"heap\":%lu}\n",
        (unsigned long)seq, (unsigned long)now, (unsigned long)late, (int)WiFi.RSSI(),
        bleUp ? 1 : 0, (unsigned long)ESP.getFreeHeap());
    seq++;
    uint32_t t0 = millis();
    bool ok = sendLine(buf, n);
    uint32_t took = millis() - t0;
    if (took > 50) Serial.printf("[NET] timer send took %lums%s\n", (unsigned long)took, ok ? "" : " (failed)");
    if (late > 100) Serial.printf("[NET] timer tick %lums late\n", (unsigned long)late);
  }

  delay(2);   // yield; mouse events wait at most a couple of ms in the queue
}
