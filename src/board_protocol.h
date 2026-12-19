#pragma once
// The board's own control service, for an optional companion app (RemoteGPS
// "X5Remote board" mode). The board works without it; the app only mirrors
// status, sends commands and receives the GNSS fixes.
//
// Every characteristic requires an encrypted, bonded link with MITM
// protection: the board shows a 6-digit passkey on its screen and the phone
// asks for it. Reading Status first is what makes iOS start that pairing.
//
// Mirrored in RemoteGPS (BoardProtocol.swift) — change both together.
// All values little-endian.
#include <stdint.h>
#include <stddef.h>

namespace board {

constexpr const char* SERVICE_UUID = "8B5D0001-35A4-4E2C-9F0E-58355245304D";
constexpr const char* STATUS_UUID  = "8B5D0002-35A4-4E2C-9F0E-58355245304D";  // read, notify
constexpr const char* COMMAND_UUID = "8B5D0003-35A4-4E2C-9F0E-58355245304D";  // write
constexpr const char* FIX_UUID     = "8B5D0004-35A4-4E2C-9F0E-58355245304D";  // read, notify
constexpr const char* RIDES_UUID   = "8B5D0005-35A4-4E2C-9F0E-58355245304D";  // read, notify

constexpr uint8_t VERSION = 1;

// Status, 24 bytes, notified twice a second.
//  0     version
//  1     flags (StatusFlag)
//  2     Osmo link state: 0 idle, 1 searching, 2 connecting, 3 confirm on
//        camera, 4 linked
//  3     Osmo battery %, 0xFF unknown
//  4     board battery %, 0xFF unknown
//  5     satellites
//  6     measured fix rate, Hz
//  7     flags 2 (StatusFlag2)
//  8-11  X5 recording seconds, 0xFFFFFFFF while idle
//  12-15 Osmo recording seconds, 0xFFFFFFFF while idle
//  16-21 X5 serial, ASCII, zeros when unknown
//  22-23 reserved
enum StatusFlag : uint8_t {
    X5_LINKED = 1 << 0,
    X5_RECORDING = 1 << 1,
    X5_PENDING = 1 << 2,      // a shutter press awaits the X5's confirmation
    OSMO_LINKED = 1 << 3,
    OSMO_RECORDING = 1 << 4,
    OSMO_ASLEEP = 1 << 5,
    GPS_FIX = 1 << 6,
    WAKING = 1 << 7,
};
enum StatusFlag2 : uint8_t {
    RIDES_READY = 1 << 0,     // at least one part of a finished ride waits
    POWERING_OFF = 1 << 1,    // switched off, awake only until the app fetched
};
constexpr size_t STATUS_SIZE = 24;

// Fix, 30 bytes, notified for every GNSS epoch (10 Hz).
//  0     version
//  1     flags: bit 0 position valid
//  2-3   year   4 month   5 day   6 hour   7 minute   8 second   (UTC)
//  9     reserved
//  10-11 milliseconds
//  12-15 latitude, 1e-7 degrees (int32)
//  16-19 longitude, 1e-7 degrees (int32)
//  20-23 altitude, mm (int32)
//  24-25 speed, cm/s
//  26-27 course, 0.01 degrees; 0xFFFF unknown
//  28    satellites
//  29    HDOP x 10, 0xFF unknown
constexpr size_t FIX_SIZE = 30;

// Commands written by the app. Targets: bit 0 X5, bit 1 Osmo.
enum Command : uint8_t {
    CMD_RECORD = 0x01,  // [action: 0 stop, 1 start, 2 toggle like the button] [targets]
    CMD_WAKE = 0x02,    // []
    CMD_FORGET = 0x03,  // [targets]
    CMD_SLEEP = 0x07,   // [targets]: cameras to sleep; Wake brings them back
    CMD_RIDE_LIST = 0x04,    // []
    CMD_RIDE_READ = 0x05,    // [ride u16][part u8][offset u32]
    CMD_RIDE_DELETE = 0x06,  // [ride u16][part u8]
};

// Rides notifications: the ride log (ride_format.h) for the app to fetch.
// First byte is the type. Only parts of finished rides are listed, oldest
// first. A read streams from the offset to the end of the part; an unknown
// part answers list end 0 / read end with 0 bytes.
enum RideMessage : uint8_t {
    RIDE_ENTRY = 0x01,     // [ride u16][part u8][start unix u32][bytes u32][crc32 u32]
    RIDE_LIST_END = 0x02,  // [count u8]
    RIDE_DATA = 0x03,      // [ride u16][part u8][offset u32][payload, <= MTU - 3 - 8]
    RIDE_READ_END = 0x04,  // [ride u16][part u8][bytes u32]
    RIDE_DELETED = 0x05,   // [ride u16][part u8]
};
constexpr size_t RIDE_ENTRY_SIZE = 16;
constexpr size_t RIDE_DATA_HEADER = 8;
enum Target : uint8_t { TARGET_X5 = 1 << 0, TARGET_OSMO = 1 << 1 };

inline void put16(uint8_t* p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
inline void put32(uint8_t* p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = v >> (8 * i); }

}  // namespace board
