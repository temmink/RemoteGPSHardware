#pragma once
// The board as the Osmo Action's GPS remote: BLE central to the camera's
// service FFF0 (notify FFF4, write FFF5 without response), speaking the DJI
// R SDK. Runs in its own FreeRTOS task because connecting and scanning block
// for seconds; the loop only hands over fixes and record requests.
#include <Arduino.h>
#include "dji_protocol.h"

class OsmoLink {
public:
    enum class State { idle, scanning, connecting, handshaking, connected };

    void begin();

    // From the loop task. The latest fix is pushed at 10 Hz while connected.
    void setFix(const dji::GpsSample& sample, bool valid);
    void setRecording(bool start);
    // Puts the camera to sleep (power mode 3); the link stays and the wake
    // broadcast brings it back.
    void requestSleep() { sleepRequest = true; }

    // Clears the remembered camera; the next connection pairs afresh (with
    // the camera's confirmation pop-up).
    void forget();

    // Drops the Osmo link and keeps it down for `ms` (or until resume()):
    // a fresh X5 pairing fails while the board also holds the Osmo link
    // (field test 2026-10-18), reconnecting does not.
    void pause(uint32_t ms) { pausedUntil = millis() + ms; }
    void resume() { pausedUntil = 0; }
    bool paused() const { return pausedUntil && (int32_t)(millis() - pausedUntil) < 0; }

    // The paired camera's address, least significant byte first (for the
    // wake broadcast). False when no camera is paired.
    bool pairedAddressNative(uint8_t out[6]);

    // Read-only status for the display.
    State state() const { return currentState; }
    bool recording() const { return isRecording; }
    // Asleep but still linked (power_mode 3). Waking it takes the WKP
    // broadcast; it then drops the link and the task reconnects.
    bool asleep() const { return isAsleep; }
    int battery() const { return batteryLevel; }
    const char* stateName() const;
    // Signal of the Osmo link as the board receives it; 0 when not linked.
    int rssi() const;

    // Used by the task and the NimBLE callbacks.
    void run();
    void handleNotify(const uint8_t* data, size_t length);
    void handleDisconnect();

private:
    void connectAndServe();
    bool connectTo(const String& address, uint8_t type);
    bool findCamera(String& address, uint8_t& type);
    bool handshake();
    void serve();
    void send(const dji::Frame& frame);
    std::vector<dji::Frame> takeFrames();
    void applyForget();

    volatile State currentState = State::idle;
    volatile bool isRecording = false;
    volatile bool isAsleep = false;
    volatile int batteryLevel = -1;
    volatile bool linkUp = false;
    volatile int recordRequest = -1;  // -1 none, 0 stop, 1 start
    volatile bool sleepRequest = false;
    volatile bool forgetRequest = false;
    volatile uint32_t pausedUntil = 0;

    SemaphoreHandle_t lock = nullptr;  // guards the two fields below
    dji::GpsSample fix{};
    bool fixValid = false;
    std::vector<uint8_t> rx;           // notification bytes, also guarded

    dji::FrameParser parser;
    uint16_t seq = 0;
    String pairedAddress;
    uint8_t pairedType = 0;
    bool hasPairedBefore = false;
};
