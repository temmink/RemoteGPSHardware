#pragma once
// DJI R SDK protocol layer for the Osmo Action, ported from RemoteGPS's
// DJIFrame.swift / CRC.swift / DJIProtocolHandler.swift (verified on an
// Osmo Action 6). No Bluetooth here, so it can be tested on its own.
//
// Frame, little-endian: SOF 0xAA | Ver/Len u16 | CmdType | ENC | RES[3] |
// SEQ u16 | CRC16 (bytes 0..9) | CmdSet | CmdID | payload | CRC32.
// Both CRCs use reflected polynomials with init 0x3AA3 and no final XOR.
#include <stdint.h>
#include <stddef.h>
#include <vector>

namespace dji {

namespace CmdType {
constexpr uint8_t noResponse = 0x00;
constexpr uint8_t responseOptional = 0x01;
constexpr uint8_t waitResult = 0x02;
constexpr uint8_t response = 0x20;
}  // namespace CmdType

uint16_t crc16(const uint8_t* data, size_t length);
uint32_t crc32(const uint8_t* data, size_t length);

struct Frame {
    uint8_t cmdType = 0;
    uint16_t seq = 0;
    uint8_t cmdSet = 0;
    uint8_t cmdID = 0;
    std::vector<uint8_t> payload;

    bool isResponse() const { return cmdType & 0x20; }
    std::vector<uint8_t> encoded() const;
};

// Reassembles frames from the notification stream, tolerating fragments and
// the camera's constant 0x55 (DUML) frames, which are skipped.
class FrameParser {
public:
    std::vector<Frame> feed(const uint8_t* data, size_t length);
    void reset() { buffer.clear(); }

private:
    std::vector<uint8_t> buffer;
};

// --- Frames the remote sends ----------------------------------------------

// 0x00/0x19 connection request. verifyMode 1 on first pairing (the camera
// shows a confirmation pop-up), 0 afterwards.
Frame connectionRequest(uint16_t seq, uint8_t verifyMode, uint16_t verifyCode);

// 0x00/0x19 response approving the camera's own connection command (step 4).
Frame connectionAck(uint16_t cameraSeq);

// 0x1D/0x05: push status (1D02) periodically at 2 Hz and on every change.
Frame statusSubscription(uint16_t seq);

// 0x1D/0x03 record control; device_id 0x33FF0000 as in DJI's demo.
Frame recordControl(uint16_t seq, bool start);

// 0x00/0x1A power mode: 3 puts the camera to sleep (the link stays up).
Frame powerMode(uint16_t seq, uint8_t mode);

// 0x00/0x17 GPS push. Time goes out as (utcHour + 8) per the spec; altitude
// is clamped at 0 because clip decoders read the field as unsigned.
struct GpsSample {
    int year, month, day, hour, minute, second;  // UTC
    double latitude, longitude, altitudeM;
    double speedMps, courseDeg;                  // course < 0: unknown
    uint32_t satellites;
};
Frame gpsPush(uint16_t seq, const GpsSample& s);

// --- Frames the camera sends ----------------------------------------------

// The camera's own 0x00/0x19 command (step 3): verify_mode 2 with
// verify_data 0 means approved.
struct ConnectionVerdict {
    bool valid = false;
    uint8_t verifyMode = 0;
    uint16_t verifyData = 0;
};
ConnectionVerdict parseConnectionCommand(const Frame& f);

// 0x1D/0x02 status push: byte 0 mode, 1 status (0x03 recording,
// 0x05 pre-recording), 28 power_mode (3 = asleep), 37 battery.
struct CameraStatus {
    bool valid = false;
    uint8_t mode = 0;
    bool recording = false;
    bool asleep = false;
    int battery = -1;
};
CameraStatus parseStatus(const Frame& f);

// Wake broadcast for a sleeping camera this remote connected to recently
// (DJI's demo, ble_start_advertising): manufacturer data "WKP" + the
// camera's address, least significant byte first. `address` is in that
// order already (NimBLE's native order).
std::vector<uint8_t> wakeAdvertisement(const uint8_t address[6]);

}  // namespace dji
