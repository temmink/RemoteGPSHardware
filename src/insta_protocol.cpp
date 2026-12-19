#include "insta_protocol.h"
#include <math.h>

namespace insta {

static const uint8_t REMOTE_MAGIC[3] = {0xFC, 0xEF, 0xFE};
static const uint8_t CAMERA_MAGIC[3] = {0xFE, 0xEF, 0xFE};

std::vector<uint8_t> buttonFrame(Button button, uint8_t sequence, uint8_t action) {
    return {REMOTE_MAGIC[0], REMOTE_MAGIC[1], REMOTE_MAGIC[2], 0x86, sequence,
            0x03, 0x01, static_cast<uint8_t>(button), action};
}

// Decimal degrees -> NMEA ddmm.mmmm.
static double degreesMinutes(double degrees) {
    double whole = trunc(degrees);
    return whole * 100 + (degrees - whole) * 60;
}

// XOR of every character between '$' and '*'.
static uint8_t checksum(const String& body) {
    uint8_t sum = 0;
    for (size_t i = 0; i < body.length(); i++) sum ^= static_cast<uint8_t>(body[i]);
    return sum;
}

String rmcSentence(const Fix* fix, const UtcTime& t) {
    char time[16], date[8];
    snprintf(time, sizeof time, "%02d%02d%02d.%03d", t.hour, t.minute, t.second, t.millisecond);
    snprintf(date, sizeof date, "%02d%02d%02d", t.day, t.month, t.year % 100);

    String body;
    if (fix) {
        char lat[16], lon[16], motion[32];
        snprintf(lat, sizeof lat, "%.4f", degreesMinutes(fabs(fix->latitude)));
        snprintf(lon, sizeof lon, "%.4f", degreesMinutes(fabs(fix->longitude)));
        double knots = (fix->speed > 0 ? fix->speed : 0) * 1.943844;
        double course = fix->course >= 0 ? fix->course : 0;
        snprintf(motion, sizeof motion, "%.2f,%.2f", knots, course);
        body = String("GNRMC,") + time + ",A," + lat + "," + (fix->latitude < 0 ? "S" : "N") + "," +
               (fix->longitude < 0 ? "-" : "") + lon + ",E," + motion + "," + date + ",0.0,W,A,V";
    } else {
        body = String("GNRMC,") + time + ",V,,,,,,," + date + ",,,N,V";
    }
    char tail[8];
    snprintf(tail, sizeof tail, "*%02X", checksum(body));
    return "$" + body + tail;
}

std::vector<uint8_t> gpsFrame(const Fix* fix, const UtcTime& time) {
    char prefix[24];
    snprintf(prefix, sizeof prefix, ",%.1f,", fix ? fix->altitude : 0.0);
    std::vector<uint8_t> payload(prefix, prefix + strlen(prefix));
    payload.push_back(0x07);
    payload.push_back(',');
    String rmc = rmcSentence(fix, time);
    payload.insert(payload.end(), rmc.c_str(), rmc.c_str() + rmc.length());

    std::vector<uint8_t> frame = {REMOTE_MAGIC[0], REMOTE_MAGIC[1], REMOTE_MAGIC[2], 0x83, 0x00,
                                  static_cast<uint8_t>(payload.size())};
    frame.insert(frame.end(), payload.begin(), payload.end());
    return frame;
}

static String ascii(const uint8_t* data, size_t length) {
    String s;
    for (size_t i = 0; i < length; i++) {
        if (data[i] >= 0x20 && data[i] < 0x7F) s += static_cast<char>(data[i]);
    }
    s.trim();
    return s;
}

// ".HH:MM:SS" -> seconds; -1 for any other text.
static int elapsedSeconds(const String& text) {
    int h, m, s;
    if (text.length() != 9 || text[0] != '.') return -1;
    if (sscanf(text.c_str(), ".%d:%d:%d", &h, &m, &s) != 3) return -1;
    return h * 3600 + m * 60 + s;
}

static CameraMessage message(uint8_t type, const uint8_t* p, size_t n) {
    CameraMessage msg{CameraMessage::other, type, "", 0, 0, false};
    if (type == 0x07) {
        msg.kind = CameraMessage::serial;
        msg.text = ascii(p, n);
    } else if (type == 0x02 && n >= 5 && (p[4] == 0x60 || p[4] == 0x70)) {
        // payload[4]: 0x60 video family, 0x70 photo family (0x50 = battery).
        msg.kind = CameraMessage::mode;
        msg.modeCode = p[3];
        msg.modeIsPhoto = p[4] == 0x70;
    } else if (type == 0x10 && n > 4) {
        // Four control bytes, then the text the remote shows on its screen.
        msg.text = ascii(p + 4, n - 4);
        int elapsed = elapsedSeconds(msg.text);
        if (elapsed >= 0) {
            msg.kind = CameraMessage::recording;
            msg.elapsedSeconds = elapsed;
        } else {
            msg.kind = msg.text.indexOf('|') >= 0 ? CameraMessage::format : CameraMessage::remaining;
        }
    }
    return msg;
}

std::vector<CameraMessage> parseCameraWrite(const uint8_t* data, size_t length) {
    std::vector<CameraMessage> out;
    size_t i = 0;
    while (i + 6 <= length && memcmp(data + i, CAMERA_MAGIC, 3) == 0) {
        uint8_t type = data[i + 3];
        size_t end = i + 6 + data[i + 5];
        if (end > length) end = length;
        out.push_back(message(type, data + i + 6, end - (i + 6)));
        i = end;
    }
    return out;
}

std::vector<uint8_t> wakeAdvertisement(const String& serial) {
    uint8_t uuid[16];
    if (!wakeBeaconUUID(serial, uuid)) return {};
    std::vector<uint8_t> adv = {0x02, 0x01, 0x06,                 // flags
                                0x1B, 0xFF, 0x4C, 0x00, 0x02, 0x15};  // mfg, Apple, iBeacon
    adv.insert(adv.end(), uuid, uuid + 16);
    adv.insert(adv.end(), {0x00, 0x00, 0x00, 0x00, 0xE4, 0x01});  // major, minor, TX, extra
    return adv;
}

bool wakeBeaconUUID(const String& serial, uint8_t out[16]) {
    if (serial.length() != 6) return false;
    static const uint8_t prefix[10] = {0x09, 0x4F, 0x52, 0x42, 0x49, 0x54, 0x09, 0xFF, 0x0F, 0x00};
    memcpy(out, prefix, 10);
    memcpy(out + 10, serial.c_str(), 6);
    return true;
}

}  // namespace insta
