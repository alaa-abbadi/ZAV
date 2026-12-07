#pragma once
// One text command language for both the USB serial console and the web
// page, so every feature can be reached from either. Type `help`.
#include <Arduino.h>

namespace commands {
String execute(const String& line);
bool serialLogEnabled();
}
