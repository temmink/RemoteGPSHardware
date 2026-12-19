#include "ride_log.h"
#include <LittleFS.h>
#include <algorithm>
#include "event_log.h"

RideLog rideLog;

static const uint32_t FLUSH_MS = 5000;
static const size_t FREE_MARGIN = 65536;
static const size_t BLOCK = 4096;  // LittleFS block; a file takes whole blocks

static bool before(ride::PartId a, ride::PartId b) {
    return a.ride < b.ride || (a.ride == b.ride && a.part < b.part);
}

static bool same(ride::PartId a, ride::PartId b) { return a.ride == b.ride && a.part == b.part; }

// From the index instead of LittleFS.usedBytes(), which walks the whole
// file system: every part rounded up to whole blocks, plus a block each for
// metadata.
size_t RideLog::freeBytes() const {
    size_t used = 4 * BLOCK;  // root, /r, superblocks
    for (const auto& p : index) used += ((p.bytes + BLOCK - 1) / BLOCK + 1) * BLOCK;
    used += buffer.size();
    size_t total = LittleFS.totalBytes();
    return used < total ? total - used : 0;
}

bool RideLog::begin() {
    if (!LittleFS.begin(true)) {
        logEvent("rides: LittleFS failed");
        return false;
    }
    LittleFS.mkdir("/r");
    File dir = LittleFS.open("/r");
    for (File f = dir.openNextFile(); f; f = dir.openNextFile()) {
        char path[40];
        snprintf(path, sizeof path, "/r/%s", f.name());
        ride::PartId id;
        if (ride::parsePartPath(path, id)) index.push_back({id, (uint32_t)f.size()});
    }
    std::sort(index.begin(), index.end(), [](const Part& a, const Part& b) { return before(a.id, b.id); });
    for (const auto& p : index) rideNo = max<uint16_t>(rideNo, p.id.ride + 1);
    logEvent("rides: %u part(s) on flash, this is ride %u, %u KB free",
             (unsigned)index.size(), rideNo, (unsigned)(freeBytes() / 1024));
    return true;
}

size_t RideLog::allParts(std::vector<ride::PartId>& out) {
    out.clear();
    for (const auto& p : index) out.push_back(p.id);
    return out.size();
}

RideLog::Part* RideLog::find(ride::PartId id) {
    for (auto& p : index) {
        if (same(p.id, id)) return &p;
    }
    return nullptr;
}

void RideLog::startPart(uint64_t atMs) {
    partStartMs = atMs;
    ride::Header h{rideNo, partNo, (uint32_t)(atMs / 1000), (uint16_t)(atMs % 1000)};
    uint8_t header[ride::HEADER_SIZE];
    ride::encodeHeader(h, header);
    buffer.insert(buffer.end(), header, header + ride::HEADER_SIZE);
    partBytes = ride::HEADER_SIZE;
    partStarted = true;
}

void RideLog::add(ride::Point p, uint32_t unixSeconds, uint16_t ms) {
    if (closed) return;
    uint64_t at = (uint64_t)unixSeconds * 1000 + ms;
    if (partStarted) {
        if (at <= lastKeptMs) return;  // repeated or backwards GNSS time
        if (!ride::keepPoint(p.speedCms, at - lastKeptMs > 0xFFFFFFFF ? 0xFFFFFFFF : at - lastKeptMs)) return;
        if (partBytes + ride::POINT_SIZE > ride::PART_LIMIT) {
            flush();
            writeFile.close();
            partNo++;
            startPart(at);
        }
    } else {
        startPart(at);
    }
    p.ms = (uint32_t)(at - partStartMs);
    uint8_t point[ride::POINT_SIZE];
    ride::encodePoint(p, point);
    buffer.insert(buffer.end(), point, point + ride::POINT_SIZE);
    partBytes += ride::POINT_SIZE;
    lastKeptMs = at;
}

void RideLog::poll() {
    if (millis() - lastFlush >= FLUSH_MS) flush();
}

// The part's file holds everything up to the last flush; the buffer the rest,
// starting with the header for a part that has no file yet. The file stays
// open (flushed to flash each time) until the part or the ride closes.
void RideLog::flush() {
    lastFlush = millis();
    if (buffer.empty()) return;
    makeRoom(buffer.size());
    ride::PartId id{rideNo, partNo};
    char path[20];
    ride::partPath(id, path);
    if (!writeFile) writeFile = LittleFS.open(path, FILE_APPEND);
    if (!writeFile) {
        logEvent("rides: cannot write %s", path);
        return;
    }
    size_t written = writeFile.write(buffer.data(), buffer.size());
    writeFile.flush();
    if (written != buffer.size()) logEvent("rides: short write %s", path);
    Part* p = find(id);
    if (!p) {
        index.push_back({id, 0});
        p = &index.back();
    }
    p->bytes += written;
    buffer.clear();
}

// Oldest parts go first, the part being written never.
void RideLog::makeRoom(size_t needed) {
    std::vector<ride::PartId> parts;
    while (freeBytes() < needed + FREE_MARGIN) {
        allParts(parts);
        ride::PartId open = partStarted ? ride::PartId{rideNo, partNo} : ride::PartId{0xFFFF, 0xFF};
        int i = ride::pickEviction(parts.data(), parts.size(), open);
        if (i < 0) break;
        logEvent("rides: flash full, dropping ride %u part %u", parts[i].ride, parts[i].part);
        remove(parts[i]);
    }
}

void RideLog::finish() {
    flush();
    writeFile.close();
    if (partStarted) logEvent("rides: ride %u closed", rideNo);
    closed = true;
}

size_t RideLog::finished(ride::PartId* out, size_t max) {
    size_t n = 0;
    for (const auto& p : index) {
        if (isCurrentRide(p.id)) continue;
        if (n == max) break;
        out[n++] = p.id;
    }
    return n;
}

bool RideLog::cachedInfo(ride::PartId id, uint32_t& startUnix, uint32_t& bytes, uint32_t& crc) {
    uint32_t now = size(id);
    for (const auto& e : crcCache) {
        if (same(e.id, id) && e.bytes == now) {
            startUnix = e.startUnix;
            bytes = e.bytes;
            crc = e.crc;
            return true;
        }
    }
    return false;
}

RideLog::CrcWork RideLog::crcWork(ride::PartId id, size_t budget) {
    uint32_t start, bytes, crc;
    if (cachedInfo(id, start, bytes, crc)) return CrcWork::done;
    if (!job.active || !same(job.id, id)) job = {true, id, 0, 0, 0};
    if (!crcFile || !same(crcId, id)) {
        char path[20];
        ride::partPath(id, path);
        crcFile = LittleFS.open(path, FILE_READ);
        crcId = id;
        if (!crcFile || !crcFile.seek(job.offset)) {
            job.active = false;
            return CrcWork::missing;
        }
    }
    uint8_t block[512];
    size_t got;
    while (budget > 0 && (got = crcFile.read(block, min(sizeof block, budget))) > 0) {
        if (job.offset == 0) {
            ride::Header h;
            if (!ride::decodeHeader(block, got, h)) {
                job.active = false;
                return CrcWork::missing;
            }
            job.startUnix = h.startUnix;
        }
        job.crc = ride::crc32(job.crc, block, got);
        job.offset += got;
        budget -= got;
    }
    if (job.offset < crcFile.size()) return CrcWork::working;
    crcCache.push_back({id, job.startUnix, job.offset, job.crc});
    job.active = false;
    crcFile.close();
    return CrcWork::done;
}

bool RideLog::info(ride::PartId id, uint32_t& startUnix, uint32_t& bytes, uint32_t& crc) {
    for (;;) {
        CrcWork w = crcWork(id, 65536);
        if (w == CrcWork::missing) return false;
        if (w == CrcWork::done) return cachedInfo(id, startUnix, bytes, crc);
    }
}

uint32_t RideLog::size(ride::PartId id) {
    Part* p = find(id);
    return p ? p->bytes : 0;
}

size_t RideLog::read(ride::PartId id, uint32_t offset, uint8_t* buf, size_t length) {
    if (!readFile || !same(readId, id)) {
        char path[20];
        ride::partPath(id, path);
        readFile = LittleFS.open(path, FILE_READ);
        readId = id;
        if (!readFile) return 0;
    }
    if (readFile.position() != offset && !readFile.seek(offset)) return 0;
    return readFile.read(buf, length);
}

void RideLog::closeHandles(ride::PartId id) {
    if (same(readId, id)) {
        readFile.close();
        readId = {0xFFFF, 0xFF};
    }
    if (same(crcId, id)) {
        crcFile.close();
        crcId = {0xFFFF, 0xFF};
    }
    if (job.active && same(job.id, id)) job.active = false;
}

bool RideLog::remove(ride::PartId id) {
    char path[20];
    ride::partPath(id, path);
    closeHandles(id);
    crcCache.erase(std::remove_if(crcCache.begin(), crcCache.end(), [&](const CrcEntry& e) { return same(e.id, id); }),
                   crcCache.end());
    index.erase(std::remove_if(index.begin(), index.end(), [&](const Part& p) { return same(p.id, id); }),
                index.end());
    return LittleFS.remove(path);
}

bool RideLog::removeFinished(ride::PartId id) {
    if (isCurrentRide(id)) return false;
    return remove(id);
}

void RideLog::newRide() {
    finish();
    closed = false;
    rideNo++;
    partNo = 0;
    partStarted = false;
    lastKeptMs = 0;
}

void RideLog::printList() {
    for (const auto& p : index) {
        uint32_t start = 0, bytes = 0, crc = 0;
        info(p.id, start, bytes, crc);
        Serial.printf("ride %u part %u start %lu bytes %lu crc %08lx %s\n", p.id.ride, p.id.part,
                      (unsigned long)start, (unsigned long)bytes, (unsigned long)crc,
                      isCurrentRide(p.id) ? "open" : "done");
    }
    Serial.printf("rides: %u part(s), ride now %u, buffered %u, %u KB free\n", (unsigned)index.size(),
                  rideNo, (unsigned)buffer.size(), (unsigned)(freeBytes() / 1024));
}
