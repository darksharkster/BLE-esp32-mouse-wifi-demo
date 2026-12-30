// ESP32-S3: WiFi + BLE mouse host coexistence test.
//
//  - joins WiFi "kbella", resolves "home.local" via mDNS, connects to TCP port 4321
//  - sends a timer event every second (with how late it was and WiFi/BLE status)
//  - sends every BLE mouse button change (with how long it waited before sending)
//  - sends BLE connected/disconnected events
//
// Wire format: one JSON object per line. See server.py.
// BLE handling and pairing instructions are in ble_mouse.h / ble_mouse.cpp.

#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <esp_mac.h>

#include "ble_mouse.h"

// ---------------- Config ----------------
static const char*    WIFI_SSID   = "Kbella";
static const char*    WIFI_PASS   = "clean120";
static const char*    SERVER_HOST = "home";      // resolved as home.local (queryHost adds .local)
static const uint16_t SERVER_PORT = 4321;
// Match the stand firmware, which runs with WiFi power save off. This is the setting that
// makes WiFi/BLE contention worst, so it is the one worth testing.
static constexpr bool WIFI_NO_SLEEP = true;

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

  bleMouseBegin();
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
  while (bleMouseReceive(e)) {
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
        bleMouseConnected() ? 1 : 0, (unsigned long)ESP.getFreeHeap());
    seq++;
    uint32_t t0 = millis();
    bool ok = sendLine(buf, n);
    uint32_t took = millis() - t0;
    if (took > 50) Serial.printf("[NET] timer send took %lums%s\n", (unsigned long)took, ok ? "" : " (failed)");
    if (late > 100) Serial.printf("[NET] timer tick %lums late\n", (unsigned long)late);
  }

  delay(2);   // yield; mouse events wait at most a couple of ms in the queue
}
