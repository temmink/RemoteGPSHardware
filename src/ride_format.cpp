#include "ride_format.h"
#include <stdio.h>
#include <string.h>

namespace ride {

static void put16(uint8_t* p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
static void put32(uint8_t* p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = v >> (8 * i); }
static uint16_t get16(const uint8_t* p) { return p[0] | p[1] << 8; }
static uint32_t get32(const uint8_t* p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static const uint8_t MAGIC[4] = {'X', '5', 'R', 0x01};

void encodeHeader(const Header& h, uint8_t out[HEADER_SIZE]) {
    memset(out, 0, HEADER_SIZE);
    memcpy(out, MAGIC, 4);
    put16(out + 4, h.ride);
    out[6] = h.part;
    put32(out + 8, h.startUnix);
    put16(out + 12, h.startMs);
}

bool decodeHeader(const uint8_t* data, size_t length, Header& h) {
    if (length < HEADER_SIZE || memcmp(data, MAGIC, 4) != 0) return false;
    h.ride = get16(data + 4);
    h.part = data[6];
    h.startUnix = get32(data + 8);
    h.startMs = get16(data + 12);
    return true;
}

void encodePoint(const Point& p, uint8_t out[POINT_SIZE]) {
    put32(out, p.ms);
    put32(out + 4, (uint32_t)p.lat);
    put32(out + 8, (uint32_t)p.lon);
    put32(out + 12, (uint32_t)p.altMm);
    put16(out + 16, p.speedCms);
    put16(out + 18, p.course);
    out[20] = p.sats;
    out[21] = p.hdop10;
}

Point decodePoint(const uint8_t* d) {
    return {get32(d), (int32_t)get32(d + 4), (int32_t)get32(d + 8), (int32_t)get32(d + 12),
            get16(d + 16), get16(d + 18), d[20], d[21]};
}

// Table-driven: a whole part is checked on the loop task.
uint32_t crc32(uint32_t crc, const uint8_t* data, size_t length) {
    static uint32_t table[256];
    static bool ready = false;
    if (!ready) {
        for (uint32_t i = 0; i < 256; i++) {
            uint32_t c = i;
            for (int b = 0; b < 8; b++) c = (c >> 1) ^ (0xEDB88320u & -(c & 1));
            table[i] = c;
        }
        ready = true;
    }
    crc = ~crc;
    for (size_t i = 0; i < length; i++) crc = table[(crc ^ data[i]) & 0xFF] ^ (crc >> 8);
    return ~crc;
}

bool keepPoint(uint16_t speedCms, uint32_t msSinceLastKept) {
    return speedCms >= 56 || msSinceLastKept >= 1000;
}

uint32_t unixTime(uint16_t year, uint8_t month, uint8_t day, uint8_t hour, uint8_t minute, uint8_t second) {
    static const uint16_t before[12] = {0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334};
    uint32_t days = (year - 1970) * 365 + (year - 1969) / 4;  // leap days before this year
    days += before[month - 1] + day - 1;
    if (month > 2 && year % 4 == 0) days++;                    // 2000-2099: every 4th year
    return days * 86400 + hour * 3600 + minute * 60 + second;
}

void partPath(PartId id, char out[20]) {
    snprintf(out, 20, "/r/%05u_%03u.bin", (unsigned)id.ride, (unsigned)id.part);
}

bool parsePartPath(const char* path, PartId& id) {
    unsigned r, p;
    char tail[8];
    if (sscanf(path, "/r/%5u_%3u%7s", &r, &p, tail) != 3 || strcmp(tail, ".bin") != 0) return false;
    if (r > 0xFFFF || p > 0xFF) return false;
    id = {(uint16_t)r, (uint8_t)p};
    return true;
}

static bool before(PartId a, PartId b) {
    return a.ride < b.ride || (a.ride == b.ride && a.part < b.part);
}

int pickEviction(const PartId* parts, size_t count, PartId open) {
    int best = -1;
    for (size_t i = 0; i < count; i++) {
        if (parts[i].ride == open.ride && parts[i].part == open.part) continue;
        if (best < 0 || before(parts[i], parts[best])) best = (int)i;
    }
    return best;
}

}  // namespace ride
