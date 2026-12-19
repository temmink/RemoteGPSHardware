#include "ride_transfer.h"
#include "board_protocol.h"
#include "event_log.h"
#include "ride_log.h"

RideTransfer rideTransfer;

static void putId(std::vector<uint8_t>& f, ride::PartId id) {
    f.push_back(id.ride);
    f.push_back(id.ride >> 8);
    f.push_back(id.part);
}

static void put32(std::vector<uint8_t>& f, uint32_t v) {
    for (int i = 0; i < 4; i++) f.push_back(v >> (8 * i));
}

// The entries follow as work() has their CRC-32s (a part not seen since
// boot needs a pass over its file).
void RideTransfer::list() {
    activityAt = millis();
    if (!listing.empty()) return;  // already answering a listing
    ride::PartId parts[64];
    size_t n = rideLog.finished(parts, 64);
    listing.assign(parts, parts + n);
    listed = 0;
    logEvent("rides: app lists, %u part(s)", (unsigned)n);
    if (n == 0) outbox.push_back({board::RIDE_LIST_END, 0});
}

void RideTransfer::work() {
    if (listing.empty()) return;
    ride::PartId id = listing.front();
    RideLog::CrcWork w = rideLog.crcWork(id, 8192);
    activityAt = millis();
    if (w == RideLog::CrcWork::working) return;
    uint32_t start, bytes, crc;
    if (w == RideLog::CrcWork::done && rideLog.cachedInfo(id, start, bytes, crc)) {
        std::vector<uint8_t> f{board::RIDE_ENTRY};
        putId(f, id);
        put32(f, start);
        put32(f, bytes);
        put32(f, crc);
        outbox.push_back(f);
        listed++;
    }
    listing.pop_front();
    if (listing.empty()) outbox.push_back({board::RIDE_LIST_END, listed});
}

void RideTransfer::readEndFrame(ride::PartId id, uint32_t bytes) {
    std::vector<uint8_t> f{board::RIDE_READ_END};
    putId(f, id);
    put32(f, bytes);
    outbox.push_back(f);
}

void RideTransfer::read(ride::PartId id, uint32_t offset) {
    activityAt = millis();
    uint32_t bytes = rideLog.size(id);
    if (bytes == 0 || offset > bytes) {
        reading = false;
        readEndFrame(id, 0);
        return;
    }
    reading = true;
    readId = id;
    readOffset = offset;
    readEnd = bytes;
    logEvent("rides: app reads ride %u part %u from %lu", id.ride, id.part, (unsigned long)offset);
}

void RideTransfer::remove(ride::PartId id) {
    activityAt = millis();
    if (reading && readId.ride == id.ride && readId.part == id.part) reading = false;
    bool ok = rideLog.removeFinished(id);
    logEvent("rides: app deleted ride %u part %u%s", id.ride, id.part, ok ? "" : " (not found)");
    std::vector<uint8_t> f{board::RIDE_DELETED};
    putId(f, id);
    outbox.push_back(f);
}

void RideTransfer::poll(Sender send, size_t chunkPayload, int maxFrames) {
    for (int sent = 0; sent < maxFrames; sent++) {
        if (!outbox.empty()) {
            if (!send(outbox.front().data(), outbox.front().size())) return;
            outbox.pop_front();
            activityAt = millis();
            continue;
        }
        if (!reading) return;
        if (readOffset >= readEnd) {
            reading = false;
            readEndFrame(readId, readEnd);
            continue;
        }
        uint8_t frame[board::RIDE_DATA_HEADER + 256];
        size_t want = min((size_t)(readEnd - readOffset), min(chunkPayload, (size_t)256));
        size_t got = rideLog.read(readId, readOffset, frame + board::RIDE_DATA_HEADER, want);
        if (got == 0) {  // the part vanished (evicted) under the read
            reading = false;
            readEndFrame(readId, 0);
            continue;
        }
        frame[0] = board::RIDE_DATA;
        frame[1] = readId.ride;
        frame[2] = readId.ride >> 8;
        frame[3] = readId.part;
        for (int i = 0; i < 4; i++) frame[4 + i] = readOffset >> (8 * i);
        if (!send(frame, board::RIDE_DATA_HEADER + got)) return;
        if ((readOffset + got) / 65536 != readOffset / 65536)
            logEvent("rides: ride %u part %u at %lu KB", readId.ride, readId.part, (unsigned long)(readOffset + got) / 1024);
        readOffset += got;
        activityAt = millis();  // a long part keeps the grace period alive
    }
}

void RideTransfer::reset() {
    outbox.clear();
    listing.clear();
    reading = false;
}
