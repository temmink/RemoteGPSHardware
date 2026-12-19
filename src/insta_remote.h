#pragma once
// The board as an Insta360 GPS Remote: BLE peripheral offering service CE80.
// The camera is the central — it finds the remote by its advertised name,
// connects, subscribes to CE82 and writes its status to CE81. This board has
// a fixed address, so unlike an iPhone the camera always finds it again.
#include <Arduino.h>
#include <vector>
#include "insta_protocol.h"

class InstaRemote {
public:
    // Call after NimBLEDevice::init(). Publishes CE80.
    void begin();
    // Call once every service on the server exists.
    void startAdvertising();

    // Call from loop(): delivers queued camera messages and link changes.
    void poll();

    bool linked() const { return subscribed; }

    // The board serves one camera: the first that subscribes is remembered
    // (NVS) and any other central is disconnected on sight. forget() clears
    // it so a different camera can pair.
    void forget();

    // Power off with the phone still fetching rides: drop the X5 and stop
    // advertising until the board restarts; the phone's link stays.
    void suspend();
    // A new camera is only taken on while pairing is allowed: in an explicit
    // pairing window, or in the first 90 s after boot when none is paired.
    void setPairingAllowed(bool allowed) { pairingAllowed = allowed; }
    bool hasPairedCamera() const { return pairedAddress.length() > 0; }
    void sendGps(const insta::Fix* fix, const insta::UtcTime& time);

    // Replaces the advertisement for `durationMs` (a wake broadcast), then
    // poll() restores the normal "Insta360 GPS Remote" advert.
    void advertiseTemporarily(const std::vector<uint8_t>& data, uint32_t durationMs);
    bool advertisingTemporarily() const { return restoreAt != 0; }
    void press(insta::Button button, uint8_t action = 0);

    // Set before begin(). Called from poll(), i.e. on the Arduino loop task.
    void (*onMessage)(const insta::CameraMessage&) = nullptr;
    void (*onLink)(bool linked) = nullptr;

    // Used by the NimBLE callbacks (NimBLE host task).
    // Return false to refuse the central.
    bool handleConnect(uint16_t connHandle, const String& address);
    void handleWrite(uint16_t connHandle, const uint8_t* data, size_t length);
    void handleSubscribe(uint16_t connHandle, const String& address, bool on);
    void handleDisconnect(uint16_t connHandle);

private:
    volatile bool subscribed = false;
    volatile uint16_t cameraHandle = 0xFFFF;  // BLE_HS_CONN_HANDLE_NONE
    String pairedAddress;
    String pendingSave;                       // guarded by lock
    bool reportedLink = false;
    uint8_t sequence = 0;
    uint32_t restoreAt = 0;
    bool advertising = false;
    volatile bool suspended = false;
    volatile bool pairingAllowed = false;
    // Connections that are neither the camera nor an authenticated phone are
    // dropped after 60 s, so they cannot hold the few connection slots.
    struct Guest { uint16_t handle; uint32_t since; };
    std::vector<Guest> guests;  // guarded by lock
    volatile uint16_t phoneHandle = 0xFFFF;  // authenticated phone, if linked
    bool shouldAdvertise() const;
public:
    void markTrusted(uint16_t connHandle);
    void setPhone(uint16_t connHandle) { phoneHandle = connHandle; }
    uint16_t phoneHandleValue() const { return phoneHandle; }
    uint16_t cameraHandleValue() const { return cameraHandle; }
private:
    void advertiseNormally();
    SemaphoreHandle_t lock = nullptr;         // NimBLE task vs loop task
    std::vector<insta::CameraMessage> inbox;  // guarded by lock
};
