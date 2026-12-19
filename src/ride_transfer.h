#pragma once
// Serves the ride log to the app (board_protocol.h, Rides): answers list,
// read and delete, and streams a part in chunks. Loop task only; the caller
// decides how many frames go out per pass, so camera GPS keeps priority.
#include <Arduino.h>
#include <deque>
#include <vector>
#include "ride_format.h"

class RideTransfer {
public:
    // send() returns false when the BLE stack has no buffer free; the same
    // frame is offered again on the next poll.
    using Sender = bool (*)(const uint8_t* data, size_t length);

    void list();
    void read(ride::PartId id, uint32_t offset);
    void remove(ride::PartId id);

    // Sends at most maxFrames queued answers and data chunks. chunkPayload =
    // what fits in one notification after the 8-byte data header.
    void poll(Sender send, size_t chunkPayload, int maxFrames);

    // The CRC-32s for a listing, a few KB per call; call every loop pass.
    void work();

    bool busy() const { return !outbox.empty() || reading || !listing.empty(); }
    uint32_t lastActivity() const { return activityAt; }  // last command or frame sent
    void reset();                                         // the phone is gone

private:
    std::deque<std::vector<uint8_t>> outbox;
    std::deque<ride::PartId> listing;  // parts still to checksum for a listing
    uint8_t listed = 0;
    bool reading = false;
    ride::PartId readId{};
    uint32_t readOffset = 0;
    uint32_t readEnd = 0;
    uint32_t activityAt = 0;

    void readEndFrame(ride::PartId id, uint32_t bytes);
};

extern RideTransfer rideTransfer;
