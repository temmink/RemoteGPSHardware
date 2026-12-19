#pragma once
// On-flash layout of the ride log, shared with RemoteGPS (BoardRideFormat.swift)
// — change both together. No Arduino includes, so it is tested on the host
// (pio test -e native).
//
// A ride is stored as parts, /r/RRRRR_PPP.bin, each at most PART_LIMIT bytes.
// All values little-endian.
//  Header, 16 bytes: 'X' '5' 'R' 0x01, ride u16, part u8, 0,
//                    start UTC unix seconds u32, start milliseconds u16, 0, 0
//  Point, 22 bytes:  ms since the header's start u32, latitude i32 (1e-7 deg),
//                    longitude i32 (1e-7 deg), altitude i32 (mm), speed u16
//                    (cm/s), course u16 (0.01 deg, 0xFFFF unknown),
//                    satellites u8, HDOP x 10 u8 (0xFF unknown)
#include <stddef.h>
#include <stdint.h>

namespace ride {

constexpr size_t HEADER_SIZE = 16;
constexpr size_t POINT_SIZE = 22;
constexpr size_t PART_LIMIT = 1048576;

struct Header {
    uint16_t ride;
    uint8_t part;
    uint32_t startUnix;
    uint16_t startMs;
};

struct Point {
    uint32_t ms;
    int32_t lat, lon, altMm;
    uint16_t speedCms, course;
    uint8_t sats, hdop10;
};

struct PartId {
    uint16_t ride;
    uint8_t part;
};

void encodeHeader(const Header& h, uint8_t out[HEADER_SIZE]);
bool decodeHeader(const uint8_t* data, size_t length, Header& h);
void encodePoint(const Point& p, uint8_t out[POINT_SIZE]);
Point decodePoint(const uint8_t* data);

// zlib/IEEE CRC-32; start with crc32(0, ...), chainable over blocks.
uint32_t crc32(uint32_t crc, const uint8_t* data, size_t length);

// Below 2 km/h only one point per second is kept, so a long stop does not
// fill the flash.
bool keepPoint(uint16_t speedCms, uint32_t msSinceLastKept);

// Seconds since 1970 for a UTC date from the GNSS (years 2000-2099).
uint32_t unixTime(uint16_t year, uint8_t month, uint8_t day, uint8_t hour, uint8_t minute, uint8_t second);

// "/r/00012_003.bin"; out needs 20 bytes.
void partPath(PartId id, char out[20]);
bool parsePartPath(const char* path, PartId& id);

// Index of the part to delete when the flash is full: the lowest (ride, part)
// that is not the open one, -1 when there is none.
int pickEviction(const PartId* parts, size_t count, PartId open);

}  // namespace ride
