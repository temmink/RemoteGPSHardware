#pragma once
// The board's control service (see board_protocol.h) on the shared NimBLE
// server. Commands arrive on the NimBLE task and are queued for the loop.
#include <Arduino.h>
#include <vector>
#include "board_protocol.h"

class BoardService {
public:
    // Call after InstaRemote::begin() (which owns the server callbacks).
    void begin();

    // From the loop task.
    void notifyStatus(const uint8_t (&status)[board::STATUS_SIZE]);
    void notifyFix(const uint8_t (&fix)[board::FIX_SIZE]);

    // One Rides notification to the phone on connection `conn`. False when
    // the phone has not subscribed or the stack has no buffer free (NimBLE's
    // notify() drops those silently, which would leave holes in a ride).
    bool sendRides(uint16_t conn, const uint8_t* data, size_t length);
    uint16_t mtu(uint16_t conn) const;

    // Delivers queued commands; call from loop().
    void poll();
    void (*onCommand)(const std::vector<uint8_t>& command) = nullptr;

    // Pairing: the passkey to show while a phone pairs, 0 when none.
    uint32_t pairingPasskey() const { return passkey; }

    // New phones may only pair inside a window opened on the board itself
    // (USER held 6 s, or "pair" over USB), with a fresh random passkey per
    // window and after every failed attempt. A bonded phone reconnects
    // without one. (A fixed passkey leaks to anyone watching one pairing.)
    void openPairingWindow(uint32_t ms);
    bool pairingWindowOpen() const { return windowUntil && (int32_t)(millis() - windowUntil) < 0; }

    // Used by the NimBLE callbacks.
    void handleCommand(const uint8_t* data, size_t length);
    uint32_t makePasskey();
    void pairingDone(bool bonded);

private:
    volatile uint32_t passkey = 0;    // shown while a phone pairs
    uint32_t windowPasskey = 0;       // valid while the window is open
    volatile uint32_t windowUntil = 0;
    void newWindowPasskey();
    SemaphoreHandle_t lock = nullptr;
    std::vector<std::vector<uint8_t>> inbox;  // guarded by lock
};

extern BoardService* boardService;  // for the shared server callbacks
