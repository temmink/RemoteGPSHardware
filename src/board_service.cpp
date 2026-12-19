#include "board_service.h"
#include <NimBLEDevice.h>
#include "event_log.h"
#include <Preferences.h>
#include <esp_random.h>
extern "C" void ble_svc_gatt_changed(uint16_t start_handle, uint16_t end_handle);  // NimBLE GATT service

BoardService* boardService = nullptr;
static NimBLECharacteristic* statusChar = nullptr;
static NimBLECharacteristic* fixChar = nullptr;
static NimBLECharacteristic* ridesChar = nullptr;

// Bumped whenever this service's characteristics change. A bonded iPhone
// caches the old table (handles included) and keeps writing commands to the
// old handle, so the board tells it once that the table changed.
static const uint8_t GATT_LAYOUT = 2;  // 2: Rides added after Command

class BoardCommandCallbacks : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* c) override {
        std::string v = c->getValue();
        boardService->handleCommand(reinterpret_cast<const uint8_t*>(v.data()), v.size());
    }
};

void BoardService::begin() {
    boardService = this;
    lock = xSemaphoreCreateMutex();

    // Bonding + secure connections, with the board as display. MITM is not
    // demanded globally: the Osmo stopped answering the handshake when it was
    // (it cannot do a passkey pairing). The phone asks for MITM itself, and
    // the characteristics below require an authenticated link, so a phone
    // still pairs with the passkey shown on the TFT.
    NimBLEDevice::setSecurityAuth(true, false, true);
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_DISPLAY_ONLY);

    // Drop the fixed passkey an earlier build kept.
    Preferences prefs;
    prefs.begin("x5remote", false);
    prefs.remove("passkey");
    prefs.end();

    const uint32_t secureRead = NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::READ_ENC | NIMBLE_PROPERTY::READ_AUTHEN;
    NimBLEServer* server = NimBLEDevice::getServer();
    NimBLEService* service = server->createService(board::SERVICE_UUID);
    statusChar = service->createCharacteristic(board::STATUS_UUID, secureRead | NIMBLE_PROPERTY::NOTIFY);
    fixChar = service->createCharacteristic(board::FIX_UUID, secureRead | NIMBLE_PROPERTY::NOTIFY);
    NimBLECharacteristic* command = service->createCharacteristic(
        board::COMMAND_UUID,
        NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_ENC | NIMBLE_PROPERTY::WRITE_AUTHEN);
    command->setCallbacks(new BoardCommandCallbacks());
    // New characteristics go last, so the handles above stay where a phone
    // that cached them expects them.
    ridesChar = service->createCharacteristic(board::RIDES_UUID, secureRead | NIMBLE_PROPERTY::NOTIFY);
    service->start();
    logEvent("board: control service up");
}

void BoardService::notifyStatus(const uint8_t (&status)[board::STATUS_SIZE]) {
    if (!statusChar) return;
    statusChar->setValue(status, board::STATUS_SIZE);
    statusChar->notify();  // NimBLE skips subscribers without encryption
}

void BoardService::notifyFix(const uint8_t (&fix)[board::FIX_SIZE]) {
    if (!fixChar) return;
    fixChar->setValue(fix, board::FIX_SIZE);
    fixChar->notify();
}

bool BoardService::sendRides(uint16_t conn, const uint8_t* data, size_t length) {
    static uint32_t lastComplaint = 0;
    auto complain = [](const char* why, int rc) {
        if (millis() - lastComplaint < 10000) return;
        lastComplaint = millis();
        logEvent("rides: send failed: %s (%d)", why, rc);
    };
    if (!ridesChar || conn == 0xFFFF || ridesChar->getSubscribedCount() == 0) {
        complain("phone not subscribed", 0);
        return false;
    }
    os_mbuf* om = ble_hs_mbuf_from_flat(data, length);
    if (!om) return false;
    int rc = ble_gattc_notify_custom(conn, ridesChar->getHandle(), om);  // consumes om
    if (rc != 0) complain("notify", rc);
    return rc == 0;
}

uint16_t BoardService::mtu(uint16_t conn) const {
    return conn == 0xFFFF ? 23 : NimBLEDevice::getServer()->getPeerMTU(conn);
}

void BoardService::handleCommand(const uint8_t* data, size_t length) {
    if (length == 0 || length > 16) return;
    std::vector<uint8_t> command(data, data + length);
    xSemaphoreTake(lock, portMAX_DELAY);
    inbox.push_back(command);
    xSemaphoreGive(lock);
}

void BoardService::poll() {
    std::vector<std::vector<uint8_t>> commands;
    xSemaphoreTake(lock, portMAX_DELAY);
    commands.swap(inbox);
    xSemaphoreGive(lock);
    for (const auto& c : commands) {
        if (onCommand) onCommand(c);
    }
}

void BoardService::openPairingWindow(uint32_t ms) {
    windowUntil = millis() + ms;
    if (windowUntil == 0) windowUntil = 1;
    newWindowPasskey();
    logEvent("board: phone pairing window open");
}

// Shown on the screen while a phone pairs, and printed over USB (not kept
// in the event log): only a cable-attached host sees it there.
void BoardService::newWindowPasskey() {
    windowPasskey = esp_random() % 900000 + 100000;  // always 6 digits
    Serial.printf("PASSKEY %06lu\n", (unsigned long)windowPasskey);
}

uint32_t BoardService::makePasskey() {
    if (!pairingWindowOpen()) {
        // No window: answer with a number nobody knows, so pairing fails.
        logEvent("board: pairing refused, no pairing window");
        passkey = 0;
        return esp_random() % 900000 + 100000;
    }
    passkey = windowPasskey;
    logEvent("board: pairing, passkey on screen");
    return passkey;
}

void BoardService::pairingDone(bool bonded) {
    bool wasPairing = passkey != 0;
    passkey = 0;
    if (bonded) {
        logEvent("board: phone authenticated");
        Preferences prefs;
        prefs.begin("x5remote", false);
        if (prefs.getUChar("gattLayout", 1) != GATT_LAYOUT) {
            ble_svc_gatt_changed(0x0001, 0xFFFF);  // the phone rediscovers
            prefs.putUChar("gattLayout", GATT_LAYOUT);
            logEvent("board: told the phone the services changed");
        }
        prefs.end();
        if (wasPairing) windowUntil = 0;  // done: close the window
    } else {
        logEvent("board: pairing failed");
        if (pairingWindowOpen()) newWindowPasskey();  // never retry the same one
    }
}
