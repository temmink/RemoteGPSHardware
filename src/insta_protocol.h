#pragma once
// Byte layer of the Insta360 GPS Remote link (service CE80), ported from
// RemoteGPS's Insta360RemoteProtocol.swift — verified there on an X5.
// No Bluetooth here, so it can be tested on its own.
//
// Remote -> camera on CE82 (notify): FC EF FE frames (GPS 0x83, buttons 0x86).
// Camera -> remote on CE81 (write):  FE EF FE frames (status).
// Frame layout: magic(3) type(1) b4(1) len(1) payload.
#include <Arduino.h>
#include <vector>

namespace insta {

enum class Button : uint8_t { power = 0x00, mode = 0x01, shutter = 0x02 };

// A position for the GPS frame. Speed in m/s, course in degrees (< 0 unknown).
struct Fix {
    double latitude;
    double longitude;
    double altitude;
    double speed;
    double course;
};

// UTC time for the RMC sentence; the GNSS clock, so no RTC is needed.
struct UtcTime {
    int year, month, day, hour, minute, second, millisecond;
};

// One click; `sequence` goes up by 2 per event and restarts at 0 on every
// new subscription, as the official remote does.
// action: 0 a press; with Button::power, 3 switches the camera off (it
// drops the link; the wake beacon brings it back). SchrodiL lists power + 0
// as sleep/wake, but an X5 ignored it (2026-10-19).
constexpr uint8_t POWER_OFF = 0x03;
std::vector<uint8_t> buttonFrame(Button button, uint8_t sequence, uint8_t action = 0);

// GPS frame: ",<altitude m>,<0x07>," + RMC sentence. A null fix sends a void
// (V) sentence — the remote must never fall silent.
std::vector<uint8_t> gpsFrame(const Fix* fix, const UtcTime& time);

// "$GNRMC" with the remote's quirks: longitude signed with a fixed E, unpadded
// ddmm.mmmm, extra V field after the mode.
String rmcSentence(const Fix* fix, const UtcTime& time);

// What the camera tells the remote on CE81.
struct CameraMessage {
    enum Kind { serial, format, recording, remaining, mode, other } kind;
    uint8_t type;
    String text;          // serial / format / remaining text
    int elapsedSeconds;   // recording
    uint8_t modeCode;     // mode: payload[3]
    bool modeIsPhoto;     // mode: payload[4] == 0x70
};

// Splits one CE81 write into messages; a write may carry several frames.
std::vector<CameraMessage> parseCameraWrite(const uint8_t* data, size_t length);

// The 16-byte iBeacon UUID that wakes a sleeping camera: fixed prefix
// ("\tORBIT\t...") + the 6-char serial in ASCII. False if the serial is not
// 6 characters.
bool wakeBeaconUUID(const String& serial, uint8_t out[16]);

// The complete wake advertisement as the official remote sends it (ADV_IND,
// connectable): flags + Apple iBeacon (4C 00 02 15, UUID, major 0, minor 0,
// TX E4) plus a trailing 01 that iOS cannot send. Exactly 31 bytes. Empty if
// the serial is not 6 characters.
std::vector<uint8_t> wakeAdvertisement(const String& serial);

}  // namespace insta
