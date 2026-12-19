#include "dji_protocol.h"
#include <math.h>
#include <string.h>

namespace dji {

uint16_t crc16(const uint8_t* data, size_t length) {
    uint16_t crc = 0x3AA3;
    for (size_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
    }
    return crc;
}

uint32_t crc32(const uint8_t* data, size_t length) {
    uint32_t crc = 0x3AA3;
    for (size_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) crc = (crc & 1) ? (crc >> 1) ^ 0xEDB88320u : crc >> 1;
    }
    return crc;
}

static void put16(std::vector<uint8_t>& v, uint16_t x) {
    v.push_back(x & 0xFF);
    v.push_back(x >> 8);
}

static void put32(std::vector<uint8_t>& v, uint32_t x) {
    for (int i = 0; i < 4; i++) v.push_back((x >> (8 * i)) & 0xFF);
}

static void putFloat(std::vector<uint8_t>& v, float f) {
    uint32_t bits;
    memcpy(&bits, &f, 4);
    put32(v, bits);
}

static uint16_t get16(const uint8_t* p) { return p[0] | (p[1] << 8); }
static uint32_t get32(const uint8_t* p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }

std::vector<uint8_t> Frame::encoded() const {
    const uint16_t total = 12 + 2 + payload.size() + 4;
    std::vector<uint8_t> f;
    f.reserve(total);
    f.push_back(0xAA);
    put16(f, total & 0x03FF);          // version 0 in bits 15:10
    f.push_back(cmdType);
    f.push_back(0x00);                 // ENC: none
    f.insert(f.end(), {0, 0, 0});      // RES
    put16(f, seq);
    put16(f, crc16(f.data(), f.size()));
    f.push_back(cmdSet);
    f.push_back(cmdID);
    f.insert(f.end(), payload.begin(), payload.end());
    put32(f, crc32(f.data(), f.size()));
    return f;
}

std::vector<Frame> FrameParser::feed(const uint8_t* data, size_t length) {
    buffer.insert(buffer.end(), data, data + length);
    std::vector<Frame> frames;
    while (true) {
        // Drop bytes until a start-of-frame marker.
        size_t sof = 0;
        while (sof < buffer.size() && buffer[sof] != 0xAA) sof++;
        buffer.erase(buffer.begin(), buffer.begin() + sof);
        if (buffer.size() < 3) break;
        size_t len = get16(&buffer[1]) & 0x03FF;
        if (len < 18 || len > 512) {   // not a real frame start; resync
            buffer.erase(buffer.begin());
            continue;
        }
        if (buffer.size() < len) break;  // wait for more
        const uint8_t* b = buffer.data();
        bool ok = get16(b + 10) == crc16(b, 10) && get32(b + len - 4) == crc32(b, len - 4);
        if (!ok) {
            buffer.erase(buffer.begin());
            continue;
        }
        Frame fr;
        fr.cmdType = b[3];
        fr.seq = get16(b + 8);
        fr.cmdSet = b[12];
        fr.cmdID = b[13];
        fr.payload.assign(b + 14, b + len - 4);
        frames.push_back(fr);
        buffer.erase(buffer.begin(), buffer.begin() + len);
    }
    return frames;
}

// Our identity in the connection request, mirroring DJI's demo firmware.
static const uint32_t LOCAL_DEVICE_ID = 0x12345678;
static const uint8_t LOCAL_MAC[6] = {0x38, 0x34, 0x56, 0x78, 0x9A, 0xBC};

Frame connectionRequest(uint16_t seq, uint8_t verifyMode, uint16_t verifyCode) {
    Frame f{CmdType::waitResult, seq, 0x00, 0x19, {}};
    put32(f.payload, LOCAL_DEVICE_ID);
    f.payload.push_back(6);
    f.payload.insert(f.payload.end(), LOCAL_MAC, LOCAL_MAC + 6);
    f.payload.insert(f.payload.end(), 10, 0);   // MAC field is 16 bytes
    put32(f.payload, 0);                         // fw_version
    f.payload.push_back(0);                      // conidx
    f.payload.push_back(verifyMode);
    put16(f.payload, verifyCode);
    put32(f.payload, 0);                         // reserved
    return f;
}

Frame connectionAck(uint16_t cameraSeq) {
    Frame f{CmdType::response, cameraSeq, 0x00, 0x19, {}};
    put32(f.payload, LOCAL_DEVICE_ID);
    f.payload.push_back(0);                      // ret_code OK
    put32(f.payload, 0);                         // reserved[0] = camera number 0
    return f;
}

Frame statusSubscription(uint16_t seq) {
    // push_mode 3 (periodic + on change), push_freq 20 (2 Hz), reserved.
    return Frame{CmdType::noResponse, seq, 0x1D, 0x05, {3, 20, 0, 0, 0, 0}};
}

Frame recordControl(uint16_t seq, bool start) {
    Frame f{CmdType::responseOptional, seq, 0x1D, 0x03, {}};
    put32(f.payload, 0x33FF0000);
    f.payload.push_back(start ? 0 : 1);
    put32(f.payload, 0);
    return f;
}

Frame powerMode(uint16_t seq, uint8_t mode) {
    return Frame{CmdType::responseOptional, seq, 0x00, 0x1A, {mode}};
}

Frame gpsPush(uint16_t seq, const GpsSample& s) {
    Frame f{CmdType::noResponse, seq, 0x00, 0x17, {}};
    double courseRad = s.courseDeg >= 0 ? s.courseDeg * M_PI / 180 : 0;
    double speed = s.speedMps > 0 ? s.speedMps : 0;
    double altMm = s.altitudeM * 1000;
    put32(f.payload, (uint32_t)(s.year * 10000 + s.month * 100 + s.day));
    put32(f.payload, (uint32_t)((s.hour + 8) * 10000 + s.minute * 100 + s.second));
    put32(f.payload, (uint32_t)(int32_t)lround(s.longitude * 1e7));
    put32(f.payload, (uint32_t)(int32_t)lround(s.latitude * 1e7));
    put32(f.payload, (uint32_t)(int32_t)lround(altMm > 0 ? altMm : 0));
    putFloat(f.payload, (float)(speed * cos(courseRad) * 100));   // north cm/s
    putFloat(f.payload, (float)(speed * sin(courseRad) * 100));   // east cm/s
    putFloat(f.payload, 0.0f);                                    // descending
    put32(f.payload, 1000);   // vertical accuracy mm (demo's fixed values)
    put32(f.payload, 1000);   // horizontal accuracy mm
    put32(f.payload, 10);     // speed accuracy cm/s
    put32(f.payload, s.satellites);
    return f;
}

ConnectionVerdict parseConnectionCommand(const Frame& f) {
    ConnectionVerdict v;
    if (f.isResponse() || f.payload.size() < 29) return v;
    v.valid = true;
    v.verifyMode = f.payload[26];
    v.verifyData = get16(&f.payload[27]);
    return v;
}

std::vector<uint8_t> wakeAdvertisement(const uint8_t address[6]) {
    std::vector<uint8_t> adv = {0x0A, 0xFF, 'W', 'K', 'P'};
    adv.insert(adv.end(), address, address + 6);
    return adv;
}

CameraStatus parseStatus(const Frame& f) {
    CameraStatus s;
    if (f.isResponse() || f.payload.size() < 2) return s;
    s.valid = true;
    s.mode = f.payload[0];
    s.recording = f.payload[1] == 0x03 || f.payload[1] == 0x05;
    if (f.payload.size() >= 29) s.asleep = f.payload[28] == 3;
    if (f.payload.size() >= 38) s.battery = f.payload[37];
    return s;
}

}  // namespace dji
