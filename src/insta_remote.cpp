#include "insta_remote.h"
#include <NimBLEDevice.h>
#include <Preferences.h>
#include "event_log.h"
#include "board_service.h"

static const char* REMOTE_NAME = "Insta360 GPS Remote";
static NimBLECharacteristic* eventChar = nullptr;  // CE82, notify
static InstaRemote* self = nullptr;

class CommandCallbacks : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* c, ble_gap_conn_desc* desc) override {
        std::string v = c->getValue();
        self->handleWrite(desc->conn_handle, reinterpret_cast<const uint8_t*>(v.data()), v.size());
    }
};

class EventCallbacks : public NimBLECharacteristicCallbacks {
    void onSubscribe(NimBLECharacteristic*, ble_gap_conn_desc* desc, uint16_t subValue) override {
        String address = NimBLEAddress(desc->peer_id_addr).toString().c_str();
        self->handleSubscribe(desc->conn_handle, address, subValue != 0);
    }
};

class ServerCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* server, ble_gap_conn_desc* desc) override {
        String address = NimBLEAddress(desc->peer_id_addr).toString().c_str();
        logEvent("ble: %s connected", address.c_str());
        if (!self->handleConnect(desc->conn_handle, address)) server->disconnect(desc->conn_handle);
        // NimBLE stops advertising on every connection; poll() restarts it
        // within a second if something still needs to find the board.
    }
    void onDisconnect(NimBLEServer*, ble_gap_conn_desc* desc) override {
        logEvent("ble: %s disconnected", NimBLEAddress(desc->peer_id_addr).toString().c_str());
        if (desc->conn_handle == self->phoneHandleValue()) self->setPhone(0xFFFF);
        self->handleDisconnect(desc->conn_handle);
    }
    // Pairing is only ever the phone's, for the board's control service.
    uint32_t onPassKeyRequest() override {
        return boardService ? boardService->makePasskey() : 123456;
    }
    // NimBLE's default accepts a numeric comparison without anyone looking at
    // the number, which still yields an "authenticated" bond: the iPhone did
    // exactly that (2026-10-18). Refuse it, leaving the passkey on the screen
    // as the only way in.
    bool onConfirmPIN(uint32_t pin) override {
        logEvent("ble: numeric comparison refused (%06lu)", (unsigned long)pin);
        return false;
    }
    // Only a passkey (MITM) pairing counts: a "Just Works" bond is encrypted
    // but unauthenticated, and NimBLE would still send it notifications.
    void onAuthenticationComplete(ble_gap_conn_desc* desc) override {
        bool ok = desc->sec_state.encrypted && desc->sec_state.authenticated;
        logEvent("ble: security %s enc=%d auth=%d bond=%d key=%u",
                 NimBLEAddress(desc->peer_id_addr).toString().c_str(), desc->sec_state.encrypted,
                 desc->sec_state.authenticated, desc->sec_state.bonded, desc->sec_state.key_size);
        if (boardService) boardService->pairingDone(ok);
        if (ok) {
            self->markTrusted(desc->conn_handle);
            self->setPhone(desc->conn_handle);
            // A calmer rhythm with a 5 s supervision timeout: with the Osmo and
            // the X5 linked too, the phone's link timed out every 12-17 s.
            NimBLEDevice::getServer()->updateConnParams(desc->conn_handle, 24, 48, 0, 500);
            // Full-size link-layer packets: without them a 253-byte ride
            // chunk went out as ten 27-byte pieces (~3.5 KB/s).
            NimBLEDevice::getServer()->setDataLen(desc->conn_handle, 251);
            return;
        }
        // Delete the bond only for an encrypted but unauthenticated pairing
        // ("Just Works"). A plain failure must keep it: deleting it after one
        // failed re-encryption left the phone with a key the board no longer
        // had, and it looped connect/disconnect (2026-10-18).
        if (desc->sec_state.encrypted) NimBLEDevice::deleteBond(NimBLEAddress(desc->peer_id_addr));
        NimBLEDevice::getServer()->disconnect(desc->conn_handle);
    }
};

void InstaRemote::begin() {
    self = this;
    lock = xSemaphoreCreateMutex();
    Preferences prefs;
    prefs.begin("x5remote", true);
    pairedAddress = prefs.getString("x5addr", "");
    prefs.end();
    logEvent("insta: paired camera %s", pairedAddress.length() ? pairedAddress.c_str() : "none");
    NimBLEServer* server = NimBLEDevice::createServer();
    server->setCallbacks(new ServerCallbacks());
    // Several centrals (camera now, perhaps the phone later) may connect.
    server->advertiseOnDisconnect(true);

    NimBLEService* service = server->createService("CE80");
    NimBLECharacteristic* command =
        service->createCharacteristic("CE81", NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
    command->setCallbacks(new CommandCallbacks());
    eventChar = service->createCharacteristic("CE82", NIMBLE_PROPERTY::NOTIFY);
    eventChar->setCallbacks(new EventCallbacks());
    service->createCharacteristic("CE83", NIMBLE_PROPERTY::READ);
    service->start();

}

// Separate from begin(): every service must exist before advertising starts.
// Adding the control service afterwards made NimBLE rebuild its database and
// silently stop advertising, so the X5 could no longer find the board; a
// restart then aborted in NimBLEServer::start() (2026-10-18).
void InstaRemote::startAdvertising() {
    advertising = true;
    advertiseNormally();
    logEvent("insta: advertising as Insta360 GPS Remote");
}

// Flags + full name + CE80 fit in one 31-byte advertisement.
void InstaRemote::advertiseNormally() {
    NimBLEAdvertisementData adv;
    adv.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
    adv.setName(REMOTE_NAME);
    adv.setCompleteServices(NimBLEUUID("CE80"));
    // The control service UUID (128-bit) goes in the scan response, so the
    // companion app can find the board by service.
    NimBLEAdvertisementData response;
    response.setCompleteServices(NimBLEUUID(board::SERVICE_UUID));
    NimBLEAdvertising* advertising = NimBLEDevice::getAdvertising();
    advertising->stop();
    advertising->setAdvertisementData(adv);
    advertising->setScanResponseData(response);
    advertising->setScanResponse(true);
    advertising->start();
}

// The name and CE80 go in the scan response meanwhile, so the board stays
// recognisable; the advert itself stays connectable (the X5 links back
// during its wake beacon, as with the official remote).
void InstaRemote::advertiseTemporarily(const std::vector<uint8_t>& data, uint32_t durationMs) {
    NimBLEAdvertisementData adv;
    adv.addData(reinterpret_cast<char*>(const_cast<uint8_t*>(data.data())), data.size());
    NimBLEAdvertisementData response;
    response.setName(REMOTE_NAME);
    response.setCompleteServices(NimBLEUUID("CE80"));
    NimBLEAdvertising* advertising = NimBLEDevice::getAdvertising();
    advertising->stop();
    advertising->setAdvertisementData(adv);
    advertising->setScanResponseData(response);
    advertising->setScanResponse(true);
    advertising->start();
    restoreAt = millis() + durationMs;
    if (restoreAt == 0) restoreAt = 1;
}

// Other centrals may connect — the phone uses the board's control service on
// the same server — but only the paired camera gets the remote role: CE81
// writes and CE82 subscriptions from anything else are refused below.
// Every connection starts as a guest — a matching address is no proof (the
// X5 cannot bond, so it cannot prove who it is); it stops being one only
// once it subscribes to CE82 (or authenticates as the phone).
bool InstaRemote::handleConnect(uint16_t connHandle, const String& address) {
    if (suspended) return false;
    if (address == pairedAddress) cameraHandle = connHandle;  // it may write before subscribing
    xSemaphoreTake(lock, portMAX_DELAY);
    guests.push_back({connHandle, millis()});
    xSemaphoreGive(lock);
    return true;
}

// The camera subscribed, or a phone authenticated: no longer a guest.
void InstaRemote::markTrusted(uint16_t connHandle) {
    xSemaphoreTake(lock, portMAX_DELAY);
    for (size_t i = 0; i < guests.size(); i++) {
        if (guests[i].handle == connHandle) {
            guests.erase(guests.begin() + i);
            break;
        }
    }
    xSemaphoreGive(lock);
}

void InstaRemote::handleWrite(uint16_t connHandle, const uint8_t* data, size_t length) {
    if (connHandle != cameraHandle) return;  // status only from our camera
    std::vector<insta::CameraMessage> messages = insta::parseCameraWrite(data, length);
    // Camera status frames from the paired address: it is the X5, even before
    // it subscribes (the guest timeout dropped a reconnecting X5 that wrote
    // status for a minute without subscribing, 2026-10-18).
    if (!messages.empty()) markTrusted(connHandle);
    xSemaphoreTake(lock, portMAX_DELAY);
    inbox.insert(inbox.end(), messages.begin(), messages.end());
    xSemaphoreGive(lock);
}

void InstaRemote::handleSubscribe(uint16_t connHandle, const String& address, bool on) {
    if (on) {
        // Once paired, only that camera may take the link — also a central
        // that was already connected while pairing happened.
        bool known = pairedAddress.length() && address == pairedAddress;
        bool newCamera = pairedAddress.length() == 0 && pairingAllowed;
        if (!known && !newCamera) {
            logEvent("insta: refused subscribe from %s", address.c_str());
            NimBLEDevice::getServer()->disconnect(connHandle);
            return;
        }
        markTrusted(connHandle);
        cameraHandle = connHandle;
        sequence = 0;  // the official remote restarts per subscription
        if (pairedAddress.length() == 0) {
            pairedAddress = address;
            xSemaphoreTake(lock, portMAX_DELAY);
            pendingSave = address;  // NVS write happens on the loop task
            xSemaphoreGive(lock);
        }
        subscribed = true;
    } else if (connHandle == cameraHandle) {
        subscribed = false;
    }
}

void InstaRemote::handleDisconnect(uint16_t connHandle) {
    markTrusted(connHandle);  // drop it from the guest list
    if (connHandle != cameraHandle) return;  // another central left
    cameraHandle = 0xFFFF;
    subscribed = false;
}

// The X5 must be able to (re)find its remote; a bonded phone must be able to
// reconnect; and a new phone can pair only while a window is open.
bool InstaRemote::shouldAdvertise() const {
    if (suspended) return false;
    if (!subscribed) return true;
    if (boardService && boardService->pairingWindowOpen()) return true;
    return NimBLEDevice::getNumBonds() > 0 && phoneHandle == 0xFFFF;
}

void InstaRemote::suspend() {
    suspended = true;
    NimBLEDevice::getAdvertising()->stop();
    if (cameraHandle != 0xFFFF) NimBLEDevice::getServer()->disconnect(cameraHandle);
}

void InstaRemote::forget() {
    Preferences prefs;
    prefs.begin("x5remote", false);
    prefs.remove("x5addr");
    prefs.end();
    pairedAddress = "";
    logEvent("insta: forgot the paired camera");
}

void InstaRemote::poll() {
    std::vector<insta::CameraMessage> messages;
    String save;
    xSemaphoreTake(lock, portMAX_DELAY);
    messages.swap(inbox);
    save = pendingSave;
    pendingSave = "";
    xSemaphoreGive(lock);
    if (save.length()) {
        Preferences prefs;
        prefs.begin("x5remote", false);
        prefs.putString("x5addr", save);
        prefs.end();
        logEvent("insta: paired with %s", save.c_str());
    }
    for (const auto& m : messages) {
        if (onMessage) onMessage(m);
    }
    if (restoreAt && (int32_t)(millis() - restoreAt) >= 0) {
        restoreAt = 0;
        advertiseNormally();
    }
    // Guests that did not become the camera or an authenticated phone.
    std::vector<uint16_t> expired;
    xSemaphoreTake(lock, portMAX_DELAY);
    for (size_t i = 0; i < guests.size();) {
        if (millis() - guests[i].since > 60000) {  // room to type the passkey
            expired.push_back(guests[i].handle);
            guests.erase(guests.begin() + i);
        } else {
            i++;
        }
    }
    xSemaphoreGive(lock);
    for (uint16_t h : expired) {
        logEvent("ble: dropping unidentified connection %u", h);
        NimBLEDevice::getServer()->disconnect(h);
    }

    // Advertise only while something needs to find the board, and keep it
    // that way once a second: NimBLE stops advertising on every connection
    // and when the Osmo side scans or connects, and does not resume it.
    static uint32_t lastCheck = 0;
    if (advertising && millis() - lastCheck >= 1000) {
        lastCheck = millis();
        NimBLEServer* server = NimBLEDevice::getServer();
        bool on = NimBLEDevice::getAdvertising()->isAdvertising();
        bool room = server->getConnectedCount() < CONFIG_BT_NIMBLE_MAX_CONNECTIONS - 1;  // one is the Osmo's
        bool wanted = restoreAt || shouldAdvertise();
        if (wanted && !on && room) {
            if (restoreAt) NimBLEDevice::startAdvertising();
            else advertiseNormally();
        } else if (!wanted && on) {
            NimBLEDevice::getAdvertising()->stop();
            logEvent("ble: X5 and phone linked, advertising off");
        }
    }
    bool now = subscribed;
    if (now != reportedLink) {
        reportedLink = now;
        logEvent("insta: camera %s", now ? "subscribed" : "gone");
        if (onLink) onLink(now);
    }
}

static void notify(const std::vector<uint8_t>& frame) {
    if (!eventChar) return;
    eventChar->setValue(frame.data(), frame.size());
    eventChar->notify();
}

void InstaRemote::sendGps(const insta::Fix* fix, const insta::UtcTime& time) {
    if (subscribed) notify(insta::gpsFrame(fix, time));
}

void InstaRemote::press(insta::Button button, uint8_t action) {
    if (!subscribed) return;
    notify(insta::buttonFrame(button, sequence, action));
    logEvent("insta: button %u/%u sent (seq %u)", static_cast<unsigned>(button), action, sequence);
    sequence += 2;
}
