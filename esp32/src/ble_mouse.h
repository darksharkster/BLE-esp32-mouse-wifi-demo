// BLE mouse host: one ESP32 <-> one BLE mouse. Requires NimBLE-Arduino 2.x (h2zero).
//
// Pairing: hold BOOT (GPIO0) for 3 s while running (not during reset: that enters download
// mode), with the mouse in pairing mode within a few cm. The address is saved in NVS.
// With no saved mouse, pairing mode starts automatically.
#pragma once

#include <stdint.h>

// ts is millis() at the moment of the event, so the consumer can report how long it sat queued.
enum BleKind : uint8_t { EV_BUTTONS, EV_CONNECTED, EV_DISCONNECTED };
struct BleEvt { BleKind kind; uint8_t buttons; uint32_t ts; };

// Creates the event queue and starts the BLE task. Call once from setup(), after WiFi is started.
void bleMouseBegin();

// Non-blocking: copies the next event into e. Returns false if there is none.
bool bleMouseReceive(BleEvt& e);

// True while a mouse is connected and subscribed.
bool bleMouseConnected();
