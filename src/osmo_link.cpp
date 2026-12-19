#include "osmo_link.h"
#include <NimBLEDevice.h>
#include <Preferences.h>
#include "event_log.h"

static OsmoLink* self = nullptr;
static NimBLEClient* client = nullptr;
static NimBLERemoteCharacteristic* writeChar = nullptr;  // FFF5

class OsmoClientCallbacks : public NimBLEClientCallbacks {
    void onDisconnect(NimBLEClient*) override { self->handleDisconnect(); }
};

static void onNotify(NimBLERemoteCharacteristic*, uint8_t* data, size_t length, bool) {
    self->handleNotify(data, length);
}

static void taskEntry(void*) { self->run(); }

int OsmoLink::rssi() const {
    return (client && linkUp && client->isConnected()) ? client->getRssi() : 0;
}

const char* OsmoLink::stateName() const {
    switch (currentState) {
    case State::idle: return paused() ? "paused" : "idle";
    case State::scanning: return "searching";
    case State::connecting: return "connecting";
    case State::handshaking: return "confirm on cam";
    case State::connected: return isAsleep ? "asleep" : "linked";
    }
    return "?";
}

void OsmoLink::begin() {
    self = this;
    lock = xSemaphoreCreateMutex();
    Preferences prefs;
    prefs.begin("x5remote", true);
    pairedAddress = prefs.getString("djiaddr", "");
    pairedType = prefs.getUChar("djitype", 0);
    hasPairedBefore = prefs.getBool("djipaired", false);
    prefs.end();
    logEvent("osmo: paired camera %s", pairedAddress.length() ? pairedAddress.c_str() : "none");
    xTaskCreatePinnedToCore(taskEntry, "osmo", 8192, nullptr, 1, nullptr, 0);
}

void OsmoLink::setFix(const dji::GpsSample& sample, bool valid) {
    xSemaphoreTake(lock, portMAX_DELAY);
    fix = sample;
    fixValid = valid;
    xSemaphoreGive(lock);
}

void OsmoLink::setRecording(bool start) { recordRequest = start ? 1 : 0; }

void OsmoLink::forget() { forgetRequest = true; }

void OsmoLink::applyForget() {
    forgetRequest = false;
    Preferences prefs;
    prefs.begin("x5remote", false);
    prefs.remove("djiaddr");
    prefs.remove("djitype");
    prefs.remove("djipaired");
    prefs.end();
    xSemaphoreTake(lock, portMAX_DELAY);
    pairedAddress = "";
    xSemaphoreGive(lock);
    hasPairedBefore = false;
    logEvent("osmo: forgot the paired camera");
}

bool OsmoLink::pairedAddressNative(uint8_t out[6]) {
    xSemaphoreTake(lock, portMAX_DELAY);
    String address = pairedAddress;
    uint8_t type = pairedType;
    xSemaphoreGive(lock);
    if (address.length() == 0) return false;
    memcpy(out, NimBLEAddress(address.c_str(), type).getNative(), 6);
    return true;
}

void OsmoLink::handleNotify(const uint8_t* data, size_t length) {
    xSemaphoreTake(lock, portMAX_DELAY);
    rx.insert(rx.end(), data, data + length);
    xSemaphoreGive(lock);
}

void OsmoLink::handleDisconnect() { linkUp = false; }

std::vector<dji::Frame> OsmoLink::takeFrames() {
    std::vector<uint8_t> bytes;
    xSemaphoreTake(lock, portMAX_DELAY);
    bytes.swap(rx);
    xSemaphoreGive(lock);
    return bytes.empty() ? std::vector<dji::Frame>() : parser.feed(bytes.data(), bytes.size());
}

void OsmoLink::send(const dji::Frame& frame) {
    if (!writeChar || !linkUp) return;
    std::vector<uint8_t> bytes = frame.encoded();
    // The Action 6 only accepts write-without-response on FFF5. Such a write
    // can be refused when the link's buffers are full (three links busy).
    if (!writeChar->writeValue(bytes.data(), bytes.size(), false)) {
        logEvent("osmo: write %02X%02X failed", frame.cmdSet, frame.cmdID);
    }
}

void OsmoLink::run() {
    client = NimBLEDevice::createClient();
    client->setClientCallbacks(new OsmoClientCallbacks(), true);
    client->setConnectTimeout(5);
    // 30-60 ms interval, 5 s supervision timeout: room for the X5 and phone
    // links next to this one (units 1.25 ms / 10 ms).
    client->setConnectionParams(24, 48, 0, 500);
    while (true) {
        if (forgetRequest) applyForget();
        if (paused()) {
            vTaskDelay(pdMS_TO_TICKS(250));
            continue;
        }
        connectAndServe();
        currentState = State::idle;
        isRecording = false;
        isAsleep = false;
        vTaskDelay(pdMS_TO_TICKS(2000));  // then try again
    }
}

// One connection, from finding the camera to losing it.
void OsmoLink::connectAndServe() {
    String address = pairedAddress;
    uint8_t type = pairedType;
    if (address.length() == 0 || !connectTo(address, type)) {
        // Unknown or unreachable: scan for any Osmo, the paired one first.
        currentState = State::scanning;
        if (!findCamera(address, type) || !connectTo(address, type)) return;
    }
    if (!handshake()) {
        client->disconnect();
        return;
    }
    if (pairedAddress.length() == 0) {
        xSemaphoreTake(lock, portMAX_DELAY);
        pairedAddress = address;
        pairedType = type;
        xSemaphoreGive(lock);
        hasPairedBefore = true;
        Preferences prefs;
        prefs.begin("x5remote", false);
        prefs.putString("djiaddr", address);
        prefs.putUChar("djitype", type);
        prefs.putBool("djipaired", true);
        prefs.end();
        logEvent("osmo: paired with %s", address.c_str());
    }
    serve();
}

// DJI cameras advertise manufacturer data AA 08 .. .. FA (DJI's demo).
static bool isDjiCamera(const std::string& m) {
    return m.size() >= 5 && (uint8_t)m[0] == 0xAA && (uint8_t)m[1] == 0x08 && (uint8_t)m[4] == 0xFA;
}

bool OsmoLink::findCamera(String& address, uint8_t& type) {
    NimBLEScan* scan = NimBLEDevice::getScan();
    scan->setActiveScan(true);
    NimBLEScanResults results = scan->start(4, false);
    int best = -1000;
    bool found = false;
    for (int i = 0; i < results.getCount(); i++) {
        NimBLEAdvertisedDevice d = results.getDevice(i);
        if (!isDjiCamera(d.getManufacturerData())) continue;
        String a = d.getAddress().toString().c_str();
        // Once paired, only that camera: anything else could pose as a DJI
        // camera and be handed our position. Pair anew only after forget().
        if (pairedAddress.length() && a != pairedAddress) continue;
        int rssi = d.getRSSI();
        logEvent("osmo: found %s %s rssi %d", d.getName().c_str(), a.c_str(), d.getRSSI());
        if (rssi > best) {
            best = rssi;
            address = a;
            type = d.getAddress().getType();
            found = true;
        }
    }
    scan->clearResults();
    return found;
}

bool OsmoLink::connectTo(const String& address, uint8_t type) {
    currentState = State::connecting;
    if (!client->connect(NimBLEAddress(address.c_str(), type), true)) return false;
    linkUp = true;
    NimBLERemoteService* service = client->getService("FFF0");
    NimBLERemoteCharacteristic* notify = service ? service->getCharacteristic("FFF4") : nullptr;
    writeChar = service ? service->getCharacteristic("FFF5") : nullptr;
    if (!notify || !writeChar || !notify->subscribe(true, onNotify)) {
        logEvent("osmo: no FFF0/FFF4/FFF5, not a DJI camera?");
        client->disconnect();
        linkUp = false;
        return false;
    }
    logEvent("osmo: connected to %s, MTU %u", address.c_str(), client->getMTU());
    return true;
}

// Steps 1-4 of the 0x00/0x19 handshake; true once the camera approved.
bool OsmoLink::handshake() {
    currentState = State::handshaking;
    parser.reset();
    takeFrames();  // drop anything from before
    uint8_t verifyMode = hasPairedBefore ? 0 : 1;
    uint32_t start = millis(), lastSent = 0;
    int sent = 0;
    while (linkUp && millis() - start < 30000) {
        // The first write can get lost while the link settles; resend a few times.
        if (sent < 4 && millis() - lastSent > 4000) {
            send(dji::connectionRequest(++seq, verifyMode, random(1, 9999)));
            logEvent("osmo: connection request (verify_mode %u)", verifyMode);
            lastSent = millis();
            sent++;
        }
        for (const dji::Frame& f : takeFrames()) {
            if (f.cmdSet != 0x00 || f.cmdID != 0x19) continue;
            sent = 4;  // the camera reacted; stop resending
            dji::ConnectionVerdict v = dji::parseConnectionCommand(f);
            if (!v.valid || v.verifyMode != 2) continue;
            if (v.verifyData != 0) {
                logEvent("osmo: camera rejected the connection");
                return false;
            }
            send(dji::connectionAck(f.seq));
            send(dji::statusSubscription(++seq));
            logEvent("osmo: handshake complete");
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    logEvent("osmo: handshake timed out");
    return false;
}

// Connected: GPS at 10 Hz, status in, record requests out.
void OsmoLink::serve() {
    currentState = State::connected;
    uint32_t lastGps = 0;
    // The status subscription is one unacknowledged write; with three links
    // busy it got lost once and the Osmo never reported recording (field
    // test 2026-10-18). Ask again while no 1D02 status arrives.
    uint32_t lastStatus = millis(), lastSubscribe = millis();
    while (linkUp) {
        if (forgetRequest || paused()) {
            if (forgetRequest) applyForget();
            logEvent("osmo: %s", paused() ? "paused for X5 pairing" : "forgotten");
            client->disconnect();
            break;
        }
        for (const dji::Frame& f : takeFrames()) {
            if (f.cmdSet == 0x1D && f.cmdID == 0x02) {
                lastStatus = millis();
                dji::CameraStatus s = dji::parseStatus(f);
                if (!s.valid) continue;
                if (s.recording != isRecording) logEvent("osmo: recording=%d", s.recording);
                isRecording = s.recording;
                if (s.asleep != isAsleep) logEvent("osmo: %s", s.asleep ? "asleep" : "awake");
                isAsleep = s.asleep;
                if (s.battery >= 0) batteryLevel = s.battery;
            } else if (f.cmdSet == 0x00 && f.cmdID == 0x1A && f.isResponse()) {
                logEvent("osmo: sleep %s", !f.payload.empty() && f.payload[0] == 0 ? "acknowledged" : "refused");
            } else if (f.cmdSet == 0x1D && f.cmdID == 0x03 && f.isResponse() &&
                       !f.payload.empty() && f.payload[0] != 0) {
                logEvent("osmo: record control failed, ret %u", f.payload[0]);
            }
        }
        if (sleepRequest) {
            sleepRequest = false;
            if (!isAsleep) {
                send(dji::powerMode(++seq, 3));
                logEvent("osmo: sleep requested");
            }
        }
        // DJI: send nothing to a sleeping camera.
        int request = isAsleep ? -1 : recordRequest;
        if (request >= 0) {
            recordRequest = -1;
            send(dji::recordControl(++seq, request == 1));
            logEvent("osmo: record %s", request == 1 ? "start" : "stop");
        }
        // Asleep it sends no status, and DJI says to send it nothing.
        if (!isAsleep && millis() - lastStatus > 3000 && millis() - lastSubscribe > 3000) {
            lastSubscribe = millis();
            logEvent("osmo: no status, subscribing again");
            send(dji::statusSubscription(++seq));
        }
        if (millis() - lastGps >= 100) {
            lastGps = millis();
            xSemaphoreTake(lock, portMAX_DELAY);
            dji::GpsSample s = fix;
            bool valid = fixValid;
            xSemaphoreGive(lock);
            if (valid && !isAsleep) send(dji::gpsPush(++seq, s));
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    logEvent("osmo: link lost");
}
