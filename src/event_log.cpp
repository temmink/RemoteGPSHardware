#include "event_log.h"
#include <stdarg.h>

// 200 lines (14 KB): link and GAP events crowded a field test out of 40.
static const int CAPACITY = 200;
static char entries[CAPACITY][72];
static int next = 0, count = 0;
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;

void logEvent(const char* format, ...) {
    char text[64];
    va_list args;
    va_start(args, format);
    vsnprintf(text, sizeof text, format, args);
    va_end(args);
    uint32_t s = millis() / 1000;
    char line[72];
    snprintf(line, sizeof line, "%02lu:%02lu:%02lu %s", s / 3600, s / 60 % 60, s % 60, text);
    portENTER_CRITICAL(&lock);  // fixed buffers only: no allocation inside
    memcpy(entries[next], line, sizeof line);
    next = (next + 1) % CAPACITY;
    if (count < CAPACITY) count++;
    portEXIT_CRITICAL(&lock);
    Serial.println(line);
}

void printEventLog() {
    Serial.printf("--- last %d events (uptime) ---\n", count);
    for (int i = 0; i < count; i++) {
        char line[72];
        portENTER_CRITICAL(&lock);
        memcpy(line, entries[(next - count + i + CAPACITY) % CAPACITY], sizeof line);
        portEXIT_CRITICAL(&lock);
        Serial.println(line);
    }
    Serial.println("---");
}
