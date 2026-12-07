#pragma once
// WiFi access point + web page (port 80) + WebSocket (port 81) + OTA updates.
namespace web {
void begin();
void startTask();   // also runs the USB serial console
}
