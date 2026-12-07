#include "commands.h"
#include <WiFi.h>
#include <initializer_list>
#include "arm.h"
#include "config.h"
#include "imu.h"
#include "motors.h"
#include "params.h"
#include "servo_bus.h"
#include "shared.h"
#include "zav_math.h"

using namespace zav;

namespace {
bool s_log = false;

const char* kHelp =
  "ZAV console. Commands:\n"
  "  status                 state, faults, battery, loop rate\n"
  "  bal on | bal off       start (hold it upright) / stop balancing\n"
  "  clear                  clear a FALLEN state\n"
  "  j <speed> <turn>       drive, both -1..1 (needs refresh < 0.4 s)\n"
  "  params [group]         list settings\n"
  "  get <name> / set <name> <value>\n"
  "  save | load | defaults settings to/from flash\n"
  "  cal gyro               re-measure gyro drift (keep still)\n"
  "  cal level              hold chassis exactly vertical, store IMU offset\n"
  "  imu                    raw IMU axes + pitch (check mounting)\n"
  "  arm home|ready|reach   move to a pose\n"
  "  arm joints a1..a6      joint angles in degrees\n"
  "  arm to x y z pitch     gripper target in mm (arm base frame) + deg\n"
  "  arm limp | hold | stop | zero | cycle <n>\n"
  "  jog vx vy vz vp        gripper jog, each -1..1\n"
  "  grip open|close|grab\n"
  "  servo scan | servo read <id> | servo id <old> <new> | servo center <id>\n"
  "  tmc                    stepper driver status\n"
  "  log on | log off       CSV stream for the laptop plotter\n"
  "  wifi | version | reboot";

// Split into at most 8 tokens.
int split(const String& line, String tok[8]) {
  int n = 0, i = 0, len = line.length();
  while (i < len && n < 8) {
    while (i < len && isspace((unsigned char)line[i])) i++;
    int st = i;
    while (i < len && !isspace((unsigned char)line[i])) i++;
    if (i > st) tok[n++] = line.substring(st, i);
  }
  return n;
}

String fmt(const char* f, ...) {
  char buf[256];
  va_list ap; va_start(ap, f); vsnprintf(buf, sizeof(buf), f, ap); va_end(ap);
  return String(buf);
}

String statusText() {
  Telemetry t = g_telemetry.read();
  PowerStatus p = g_power.read();
  ArmStatus a = arm::status();
  String s;
  s += fmt("state %s | faults: %s\n", stateName(t.state), faultString(t.faults | p.faults).c_str());
  s += fmt("pitch %.2f deg (accel %.2f) target %.2f ff %.2f | rate %.1f deg/s\n",
           t.pitch * kRad, t.accelPitch * kRad, t.leanTarget * kRad, t.ffPitch * kRad, t.pitchRate * kRad);
  s += fmt("speed %.2f m/s (ref %.2f) pos %.2f m | wheels L %.2f R %.2f\n",
           t.groundSpeed, t.speedRef, t.position, t.wheelL, t.wheelR);
  s += fmt("battery %.2f V %s | kill %s\n", p.vbat, p.present ? "" : "(USB only)", p.kill ? "OPEN" : "closed");
  s += fmt("loop %.0f Hz, worst %.0f us, overruns %u, imu misses %u errors %u\n",
           t.loopHz, t.loopUsMax, t.overruns, t.imuMisses, t.imuErrors);
  s += fmt("arm: servos 0x%02X%s, tip %.0f %.0f %.0f mm, grip %d, max temp %u C, ik %s",
           a.online, a.ready ? " (all)" : "", a.tip[0] * 1000, a.tip[1] * 1000, a.tip[2] * 1000,
           (int)a.grip, a.maxTemp, a.lastIk);
  return s;
}

String paramsText(const String& group) {
  String s;
  for (int i = 0; i < params::count(); i++) {
    const ParamInfo& p = params::info(i);
    if (group.length() && !group.equalsIgnoreCase(p.group)) continue;
    s += fmt("%-12s %10.4f  [%s] %s\n", p.key, *p.ptr, p.group, p.help);
  }
  return s;
}

String imuText() {
  int16_t a[3], g[3];
  g_imu.lastRaw(a, g);   // copy of the balance task's last read (no I2C from this core)
  Telemetry t = g_telemetry.read();
  return fmt("sensor accel x %+.2f y %+.2f z %+.2f g | gyro x %+.1f y %+.1f z %+.1f dps\n"
             "robot pitch %+.2f deg roll %+.2f deg (tilt forward -> pitch must go up)",
             a[0] / 8192.0f, a[1] / 8192.0f, a[2] / 8192.0f, g[0] / 65.5f, g[1] / 65.5f, g[2] / 65.5f,
             t.pitch * kRad, t.roll * kRad);
}

String tmcText() {
  String s;
  for (int i = 0; i < 2; i++) {
    const DriverHealth& h = g_motors.health(i);
    s += fmt("%s: link %s, configured %s, version 0x%02X, status 0x%08X%s%s%s\n",
             i ? "right" : "left", h.commOk ? "ok" : "NO", h.configured ? "yes" : "NO", h.version,
             h.rawStatus, h.overTemp ? " OVERTEMP" : "", h.preWarn ? " warm" : "", h.shorted ? " SHORT" : "");
  }
  s += fmt("enable pin %s", g_motors.enabled() ? "ON" : "off");
  return s;
}

bool postArm(ArmCmdType type, std::initializer_list<float> vals) {
  ArmCmd c{type, {0, 0, 0, 0, 0, 0}};
  int i = 0;
  for (float v : vals) if (i < 6) c.a[i++] = v;
  return arm::post(c);
}

bool armMayMoveServoBus() {
  RobotState st = g_telemetry.read().state;
  return st != RobotState::Balancing && st != RobotState::Arming;
}

}  // namespace

namespace commands {

bool serialLogEnabled() { return s_log; }

String execute(const String& raw) {
  String line = raw;
  line.trim();
  if (!line.length()) return "";
  String t[8];
  int n = split(line, t);
  String c = t[0];
  c.toLowerCase();

  if (c == "help" || c == "?") return kHelp;
  if (c == "status") return statusText();
  if (c == "version") return "ZAV firmware " ZAV_FW_VERSION " built " __DATE__;
  if (c == "j" && n >= 3) {
    DriveCommand d; d.speed = clamp(t[1].toFloat(), -1.0f, 1.0f);
    d.turn = clamp(t[2].toFloat(), -1.0f, 1.0f); d.stampMs = millis();
    g_drive.write(d);
    return "";
  }
  if (c == "bal" && n >= 2) {
    if (t[1] == "on") { postRequest(REQ_BALANCE_ON); return "arming: hold ZAV upright, it starts when level"; }
    if (t[1] == "off") { postRequest(REQ_BALANCE_OFF); return "motors off (catch it!)"; }
  }
  if (c == "clear") { postRequest(REQ_CLEAR); return "cleared"; }
  if (c == "params") return paramsText(n >= 2 ? t[1] : String());
  if (c == "get" && n >= 2) {
    const ParamInfo* p = params::find(t[1].c_str());
    return p ? fmt("%s = %.4f", p->key, *p->ptr) : String("unknown setting");
  }
  if (c == "set" && n >= 3) {
    if (!params::set(t[1].c_str(), t[2].toFloat())) return "unknown setting or bad value";
    const ParamInfo* p = params::find(t[1].c_str());
    return fmt("%s = %.4f (not saved yet)", p->key, *p->ptr);
  }
  if (c == "save") return params::save() ? "saved to flash" : "save FAILED";
  if (c == "load") return params::load() ? "loaded from flash" : "nothing saved, defaults kept";
  if (c == "defaults") { params::setDefaults(); return "defaults restored (not saved yet)"; }
  if (c == "cal" && n >= 2) {
    if (t[1] == "gyro") { postRequest(REQ_CAL_GYRO); return "calibrating gyro, keep still ~2 s"; }
    if (t[1] == "level") { postRequest(REQ_CAL_LEVEL); return "level offset stored"; }
  }
  if (c == "imu") return imuText();
  if (c == "tmc") return tmcText();
  if (c == "log" && n >= 2) {
    s_log = (t[1] == "on");
    return s_log ? "ms,pitch,target,ff,rate,speed,ref,pos,wheelL,wheelR,accel,vbat,state" : "log off";
  }
  if (c == "wifi") {
    return fmt("AP %s at %s, clients %d | STA %s", ZAV_AP_SSID, WiFi.softAPIP().toString().c_str(),
               WiFi.softAPgetStationNum(),
               WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "not connected");
  }
  if (c == "reboot") {
    postRequest(REQ_BALANCE_OFF);
    delay(200);
    ESP.restart();
    return "";
  }

  // ---- Arm ----
  if (c == "jog" && n >= 5) {
    postArm(ArmCmdType::Jog, {t[1].toFloat(), t[2].toFloat(), t[3].toFloat(), t[4].toFloat()});
    return "";
  }
  if (c == "grip" && n >= 2) {
    float m = t[1] == "open" ? 0 : t[1] == "close" ? 1 : t[1] == "grab" ? 2 : -1;
    if (m < 0) return "grip open|close|grab";
    postArm(ArmCmdType::Gripper, {m});
    return "ok";
  }
  if (c == "arm" && n >= 2) {
    String s = t[1]; s.toLowerCase();
    int idx;
    if (arm::poseByName(s.c_str(), idx)) { postArm(ArmCmdType::Pose, {(float)idx}); return "moving to " + s; }
    if (s == "limp") { postArm(ArmCmdType::Limp, {}); return "arm limp (torque off)"; }
    if (s == "hold") { postArm(ArmCmdType::Hold, {}); return "arm holding"; }
    if (s == "stop") { postArm(ArmCmdType::Stop, {}); return "arm stopped"; }
    if (s == "zero") { postArm(ArmCmdType::Zero, {}); return "zero offsets set from current pose"; }
    if (s == "cycle") { postArm(ArmCmdType::Cycle, {n >= 3 ? t[2].toFloat() : 3.0f}); return "home <-> reach cycle"; }
    if (s == "joints" && n >= 8) {
      postArm(ArmCmdType::Joints, {t[2].toFloat(), t[3].toFloat(), t[4].toFloat(),
                                   t[5].toFloat(), t[6].toFloat(), t[7].toFloat()});
      return "ok";
    }
    if (s == "to" && n >= 6) {
      postArm(ArmCmdType::MoveTo, {t[2].toFloat() / 1000.0f, t[3].toFloat() / 1000.0f,
                                   t[4].toFloat() / 1000.0f, t[5].toFloat()});
      return "ok (check `status` for ik result)";
    }
    return "arm home|ready|reach|limp|hold|stop|zero|cycle n|joints a1..a6|to x y z pitch";
  }

  // ---- Servo setup (not while balancing: it holds the bus for a while) ----
  if (c == "servo" && n >= 2) {
    if (!armMayMoveServoBus()) return "stop balancing first";
    String s = t[1];
    if (s == "scan") {
      String out = "servos found:";
      int found = 0;
      for (int id = 1; id <= 20; id++) if (g_servos.ping(id)) { out += fmt(" %d", id); found++; }
      return found ? out : String("no servos answered (check 7.4 V and the J9/J10 cable)");
    }
    if (s == "read" && n >= 3) {
      ServoState st;
      if (!g_servos.readFeedback(t[2].toInt(), st)) return "no reply";
      return fmt("pos %d speed %d load %.1f%% %.1f V %u C err 0x%02X", st.position, st.speed,
                 st.load * 0.1f, st.voltage, st.temperature, st.error);
    }
    if (s == "id" && n >= 4) {
      return g_servos.changeId(t[2].toInt(), t[3].toInt()) ? "ID changed" : "failed (is only ONE servo plugged in? is the new ID free?)";
    }
    if (s == "center" && n >= 3) return g_servos.setMiddle(t[2].toInt()) ? "centre stored" : "no reply";
  }
  return "unknown command, type help";
}

}  // namespace commands
