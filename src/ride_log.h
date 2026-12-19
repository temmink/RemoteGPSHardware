#pragma once
// The ride log: every fresh fix from power on to power off, kept on LittleFS
// in parts (ride_format.h) until RemoteGPS has fetched them. Loop task only.
//
// LittleFS is slow here: opening a file took 25 ms, listing the directory
// 140 ms (2026-10-19). So the parts and their sizes live in a RAM index, and
// the files being written, read and checksummed stay open between calls.
#include <Arduino.h>
#include <FS.h>
#include <vector>
#include "ride_format.h"

class RideLog {
public:
    // Mounts LittleFS (formats it on first use) and picks the new ride number.
    bool begin();

    // One fresh fix; p.ms is filled in here. Buffered, written by poll().
    void add(ride::Point p, uint32_t unixSeconds, uint16_t ms);

    // Writes the buffer every few seconds and makes room when the flash fills.
    void poll();

    // Writes the buffer now (poll() does it every few seconds).
    void flush();

    // Power off: write everything and close this ride; it is then finished.
    void finish();

    // Parts of finished rides, oldest first. Parts of the ride still being
    // recorded are left out, also the ones it already closed: the app turns
    // a ride into one GPX, so it may only take a ride once it is complete.
    size_t finished(ride::PartId* out, size_t max);

    // Start, size and CRC-32 of a part. info() computes a missing CRC in one
    // go (USB only); the transfer uses cachedInfo() + crcWork() instead, so
    // the loop never stalls on a whole megabyte.
    bool info(ride::PartId id, uint32_t& startUnix, uint32_t& bytes, uint32_t& crc);
    bool cachedInfo(ride::PartId id, uint32_t& startUnix, uint32_t& bytes, uint32_t& crc);
    enum class CrcWork { working, done, missing };
    CrcWork crcWork(ride::PartId id, size_t budget);
    uint32_t size(ride::PartId id);
    size_t read(ride::PartId id, uint32_t offset, uint8_t* buf, size_t length);
    bool remove(ride::PartId id);
    // For the app: refuses parts of the ride still being recorded.
    bool removeFinished(ride::PartId id);

    void printList();  // USB "rides"
    void newRide();    // USB "ridenew" (test aid): close this ride, start the next

private:
    struct CrcEntry {
        ride::PartId id;
        uint32_t startUnix;
        uint32_t bytes;
        uint32_t crc;
    };
    struct CrcJob {
        bool active = false;
        ride::PartId id{};
        uint32_t offset = 0;
        uint32_t crc = 0;
        uint32_t startUnix = 0;
    } job;
    struct Part {
        ride::PartId id;
        uint32_t bytes;
    };
    std::vector<Part> index;   // every part on flash, oldest first
    File writeFile, readFile, crcFile;
    ride::PartId readId{0xFFFF, 0xFF}, crcId{0xFFFF, 0xFF};

    uint16_t rideNo = 1;
    uint8_t partNo = 0;
    bool partStarted = false;
    bool closed = false;            // finish() ran
    uint64_t partStartMs = 0;       // absolute UTC ms of the part header
    uint64_t lastKeptMs = 0;
    uint32_t partBytes = 0;         // written + buffered
    std::vector<uint8_t> buffer;
    uint32_t lastFlush = 0;
    std::vector<CrcEntry> crcCache;

    void startPart(uint64_t atMs);
    void makeRoom(size_t needed);
    size_t allParts(std::vector<ride::PartId>& out);
    Part* find(ride::PartId id);
    size_t freeBytes() const;
    void closeHandles(ride::PartId id);
    bool isCurrentRide(ride::PartId id) const { return !closed && id.ride == rideNo; }
};

extern RideLog rideLog;
