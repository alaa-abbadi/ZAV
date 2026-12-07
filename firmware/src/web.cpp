#include "web.h"
#include <Arduino.h>
#include <ArduinoOTA.h>
#include <ESPmDNS.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <WiFi.h>
#include "arm.h"
#include "commands.h"
#include "config.h"
#include "motors.h"
#include "params.h"
#include "shared.h"
#include "web_page.h"
#include "zav_math.h"

using namespace zav;


namespace {
WebServer s_http(80);
WebSocketsServer s_ws(81);

void onWs(uint8_t client, WStype_t type, uint8_t* payload, size_t len) {
  if (type == WStype_DISCONNECTED) {
    // Phone gone: stop driving right away (don't wait for the timeout).
    DriveCommand d; d.stampMs = millis(); g_drive.write(d);
    return;
  }
  if (type != WStype_TEXT) return;
  String line;
  line.reserve(len);
  for (size_t i = 0; i < len; i++) line += (char)payload[i];
  String reply = commands::execute(line);
  if (reply.length()) s_ws.sendTXT(client, reply);
}

void sendParams() {
  String s = "[";
  s.reserve(6000);
  for (int i = 0; i < params::count(); i++) {
    const ParamInfo& p = params::info(i);
    char buf[220];
    snprintf(buf, sizeof(buf), "%s{\"k\":\"%s\",\"v\":%.5g,\"lo\":%.5g,\"hi\":%.5g,\"g\":\"%s\",\"h\":\"%s\"}",
             i ? "," : "", p.key, *p.ptr, p.lo, p.hi, p.group, p.help);
    s += buf;
  }
  s += "]";
  s_http.send(200, "application/json", s);
}

String telemetryJson() {
  Telemetry t = g_telemetry.read();
  PowerStatus p = g_power.read();
  ArmStatus a = arm::status();
  char buf[512];
  snprintf(buf, sizeof(buf),
           "{\"s\":\"%s\",\"f\":\"%s\",\"p\":%.2f,\"t\":%.2f,\"ff\":%.2f,\"r\":%.1f,\"v\":%.3f,"
           "\"x\":%.3f,\"b\":%.2f,\"hz\":%.0f,\"tip\":[%.0f,%.0f,%.0f],\"on\":%u,\"g\":%u,\"ik\":\"%s\",\"ct\":%u}",
           stateName(t.state), faultString(t.faults | p.faults).c_str(), t.pitch * kRad,
           t.leanTarget * kRad, t.ffPitch * kRad, t.pitchRate * kRad, t.groundSpeed, t.position,
           p.vbat, t.loopHz, a.tip[0] * 1000, a.tip[1] * 1000, a.tip[2] * 1000, a.online,
           (unsigned)a.grip, a.lastIk, a.maxTemp);
  return String(buf);
}

void serialLog() {
  Telemetry t = g_telemetry.read();
  PowerStatus p = g_power.read();
  Serial.printf("%lu,%.3f,%.3f,%.3f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%d\n",
                (unsigned long)t.ms, t.pitch * kRad, t.leanTarget * kRad, t.ffPitch * kRad,
                t.pitchRate * kRad, t.groundSpeed, t.speedRef, t.position, t.wheelL, t.wheelR,
                t.accel, p.vbat, (int)t.state);
}

void commsTask(void*) {
  String serialLine;
  uint32_t lastTel = 0, lastLog = 0;
  for (;;) {
    s_http.handleClient();
    s_ws.loop();
    ArduinoOTA.handle();

    // USB serial console
    while (Serial.available()) {
      char ch = (char)Serial.read();
      if (ch == '\n' || ch == '\r') {
        if (serialLine.length()) {
          String r = commands::execute(serialLine);
          if (r.length()) Serial.println(r);
          serialLine = "";
        }
      } else if (serialLine.length() < 120) {
        serialLine += ch;
      }
    }

    uint32_t now = millis();
    if (now - lastTel >= 1000 / TELEMETRY_HZ) {
      lastTel = now;
      if (s_ws.connectedClients() > 0) {
        String j = telemetryJson();
        s_ws.broadcastTXT(j);
      }
    }
    if (commands::serialLogEnabled() && now - lastLog >= 1000 / SERIAL_LOG_HZ) {
      lastLog = now;
      serialLog();
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}
}  // namespace

namespace web {

void begin() {
  WiFi.persistent(false);
  bool sta = strlen(ZAV_STA_SSID) > 0;
  WiFi.mode(sta ? WIFI_AP_STA : WIFI_AP);
  WiFi.softAP(ZAV_AP_SSID, ZAV_AP_PASS);
  WiFi.setSleep(false);   // lower latency for the joystick
  if (sta) WiFi.begin(ZAV_STA_SSID, ZAV_STA_PASS);

  s_http.on("/", HTTP_GET, [] { s_http.send_P(200, "text/html", ZAV_PAGE); });
  s_http.on("/api/params", HTTP_GET, sendParams);
  s_http.on("/api/status", HTTP_GET, [] { s_http.send(200, "application/json", telemetryJson()); });
  s_http.onNotFound([] { s_http.send(404, "text/plain", "not found"); });
  s_http.begin();
  s_ws.begin();
  s_ws.onEvent(onWs);

  // Wireless firmware upload: `pio run -t upload --upload-port zav.local`.
  // Motors are forced off for the whole update.
  ArduinoOTA.setHostname(ZAV_HOSTNAME);
  ArduinoOTA.setPassword(ZAV_AP_PASS);
  ArduinoOTA.onStart([] {
    g_otaActive = true;
    postRequest(REQ_BALANCE_OFF);
    digitalWrite(PIN_MOTOR_EN, LOW);
  });
  ArduinoOTA.onError([](ota_error_t) { g_otaActive = false; });
  ArduinoOTA.begin();                  // also starts mDNS as zav.local
  MDNS.addService("http", "tcp", 80);
  Serial.printf("[wifi] join \"%s\" and open http://%s (or http://%s.local)\n", ZAV_AP_SSID,
                WiFi.softAPIP().toString().c_str(), ZAV_HOSTNAME);
}

void startTask() {
  xTaskCreatePinnedToCore(commsTask, "comms", 8192, nullptr, 3, nullptr, CORE_IO);
}

}  // namespace web
