#pragma once
// The last few notable events (link, wake, record), so a field test can be
// read back over USB ("log") even when nobody was watching the serial port.
// Also echoed to Serial as they happen. Safe to call from any task.
#include <Arduino.h>

void logEvent(const char* format, ...);
void printEventLog();
