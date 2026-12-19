// X5Remote — GNSS at 10 Hz, and the board as the GPS remote of an Insta360
// X5 (peripheral, CE80) and a DJI Osmo Action (central, FFF0) at once.
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <TinyGPSPlus.h>
#include "board.h"
#include "display.h"
#include "insta_remote.h"
#include "osmo_link.h"
#include "x5_recorder.h"
#include "battery.h"
#include "board_service.h"
#include <esp_bt.h>
#include <esp_sleep.h>
#include <driver/gpio.h>
#include <driver/rtc_io.h>
#include <Preferences.h>
#include "event_log.h"
#include "ride_log.h"
#include "ride_transfer.h"
extern "C" int os_msys_num_free(void);  // NimBLE's shared buffer pool

static TinyGPSPlus gps;
static Display tft;
static HardwareSerial gnss(1);
static InstaRemote x5;
static OsmoLink osmo;
static X5Recorder x5rec(x5);
static BoardService boardSvc;

// Fix-rate measurement: RMC sentences with a valid fix per second.
static uint32_t rmcThisSecond = 0;
static uint32_t rmcRate = 0;
static uint32_t lastSecond = 0;
static uint32_t lastGpsSent = 0;
static uint32_t loopsThisSecond = 0;
static bool rmcPending = false;  // a complete RMC arrived; send a GPS frame
static String line;

// Sky view from GSV (once a second), to tell a weak signal from a slow
// receiver when the first fix takes long (over five minutes outdoors on
// 2026-10-19; the datasheet says 26 s cold).
struct SkyView {
    uint8_t inView = 0;   // satellites the receiver expects, all systems
    uint8_t heard = 0;    // with any C/N0
    uint8_t strong = 0;   // C/N0 >= 30 dB-Hz
    uint8_t best = 0;     // highest C/N0, dB-Hz
};
static SkyView skyNow, sky;            // being collected / last complete second
static uint8_t inViewByTalker[26];     // NoSv per talker letter (GP, GB, GA, ...)

// What the X5 last told us.
static String x5Serial;
static String x5Text;            // format or remaining time while idle
static int x5Elapsed = -1;       // recording timer, -1 while idle

// Wake sequence (long press, or record on a sleeping camera): X5 beacon,
// then Osmo broadcast, one at a time because both replace the board's single
// advertisement. The X5 first: it needs ~10 s to boot, the Osmo ~2 s.
enum class WakeStep { none, osmo, x5, osmoAgain };
static WakeStep wakeStep = WakeStep::none;

// X5 pairing window: the X5 is forgotten and the Osmo link paused, because a
// fresh X5 pairing fails while the Osmo is linked. Ends when the X5 links.
static const uint32_t PAIRING_MS = 90000;
static uint32_t pairingUntil = 0;
static bool pairingOpen() { return pairingUntil && (int32_t)(millis() - pairingUntil) < 0; }
// DJI's demo uses 2 s; a sleeping Osmo missed that once in the field
// (2026-10-18), so 4 s, plus a second round after the X5 if still needed.
static const uint32_t OSMO_WAKE_MS = 4000;
static const uint32_t X5_WAKE_MS = 6000;    // official remote: 6-11 s

static void handleGnssChar(char c);
static void switchOff();
static bool ridesReady();
static bool sleepCameras(uint8_t targets);
static bool haveFix();
static void pollButton();

// Unicore UFirebird II commands; replies (not $G.. sentences) go to USB.
static void gnssCommand(const char* cmd, uint32_t waitMs) {
    Serial.printf("GNSS <- %s\n", cmd);
    gnss.print(cmd);
    gnss.print("\r\n");
    uint32_t start = millis();
    while (millis() - start < waitMs) {
        while (gnss.available()) handleGnssChar(gnss.read());
        delay(1);
    }
}

// Searching runs at 1 Hz, a fix at 10 Hz. At 10 Hz without a fix the UC6580
// sends no satellite lists at all (at 1 Hz it did, 2026-10-19), and a first
// fix took over five minutes outdoors at 10 Hz (Meshtastic runs this
// receiver at 1 Hz). CFGNAV wants three values; two are refused ($FAIL,0).
// GSV once a second either way (rate = epochs per message).
static bool navFast = true;  // forces the first call through

static void setNavRate(bool fast) {
    if (fast == navFast) return;
    navFast = fast;
    if (fast) {
        gnssCommand("$CFGNAV,100,100,1000", 250);
        gnssCommand("$CFGMSG,0,3,10", 250);
    } else {
        gnssCommand("$CFGNAV,1000,1000,1000", 250);
        gnssCommand("$CFGMSG,0,3,1", 250);
    }
    logEvent("gnss: %s", fast ? "fix, 10 Hz" : "searching at 1 Hz");
}

static void configureGnss() {
    gnssCommand("$PDTINFO", 500);          // model + firmware

    gnssCommand("$CFGMSG,0,2,0", 250);     // GSA off
    gnssCommand("$CFGMSG,6,0,0", 250);     // TXT notices off
    gnssCommand("$CFGMSG,6,1,0", 250);
    setNavRate(false);  // search at 1 Hz; trackFix() goes to 10 Hz on a fix
    // GGA's altitude field holds the ellipsoidal height unless told otherwise:
    // an X5 clip near NAP read 40-47 m (2026-10-19; the geoid lies ~43 m above
    // the ellipsoid here). 1 = height above the geoid, i.e. above sea level.
    gnssCommand("$CFGGEOID,1", 250);
    gnssCommand("$CFGGEOID", 250);         // echo the setting to USB
}

// $xxGSV,NoMsg,MsgNo,NoSv,{sv,elv,az,cno}x1..4,signalID*cs
static void parseGsv(const String& l) {
    int star = l.indexOf('*');
    String body = star > 0 ? l.substring(0, star) : l;
    std::vector<String> f;
    int from = 0;
    for (int comma; (comma = body.indexOf(',', from)) >= 0; from = comma + 1) f.push_back(body.substring(from, comma));
    f.push_back(body.substring(from));
    if (f.size() < 4) return;
    char talker = l.length() > 2 ? l[2] : 'N';
    if (talker >= 'A' && talker <= 'Z') inViewByTalker[talker - 'A'] = f[3].toInt();
    for (size_t i = 4; i + 3 < f.size(); i += 4) {
        int cno = f[i + 3].length() ? f[i + 3].toInt() : 0;
        if (cno <= 0) continue;
        skyNow.heard++;
        if (cno >= 30) skyNow.strong++;
        if (cno > skyNow.best) skyNow.best = cno;
    }
}

// Once a second: close the sky view, log the first fix and its loss, and
// switch between searching (1 Hz) and fix (10 Hz).
static void trackFix() {
    uint8_t inView = 0;
    for (uint8_t n : inViewByTalker) inView += n;
    skyNow.inView = inView;
    sky = skyNow;
    skyNow = SkyView();
    memset(inViewByTalker, 0, sizeof inViewByTalker);

    static bool had = false;
    static uint32_t noFixSince = 0;  // boot counts as losing the fix
    static uint32_t lastReport = 0;
    bool fix = haveFix();
    uint32_t now = millis();
    if (fix && !had) {
        logEvent("gnss: fix after %lu s (%u used; sky %u/%u/%u, best %u dB-Hz)",
                 (unsigned long)(now - noFixSince) / 1000, gps.satellites.value(), sky.inView, sky.heard,
                 sky.strong, sky.best);
        setNavRate(true);
    } else if (!fix && had) {
        noFixSince = now;
        lastReport = now;
        logEvent("gnss: fix lost");
    } else if (!fix) {
        if (navFast && now - noFixSince >= 5000) setNavRate(false);
        if (now - lastReport >= 30000) {
            lastReport = now;
            logEvent("gnss: no fix for %lu s: %u in view, %u heard, %u strong, best %u dB-Hz",
                     (unsigned long)(now - noFixSince) / 1000, sky.inView, sky.heard, sky.strong, sky.best);
        }
    }
    had = fix;
}

static void handleGnssChar(char c) {
    gps.encode(c);
    if (c == '\n') {
        if (line.length() > 10 && line.substring(3, 6) == "GSV") parseGsv(line);
        if (line.length() > 18 && line.substring(3, 6) == "RMC") {
            rmcPending = true;  // TinyGPSPlus has parsed it by now
            if (line.indexOf(",A,") > 0) rmcThisSecond++;
        }
        if (line.length() > 0 && !line.startsWith("$G")) {
            Serial.print("GNSS -> ");
            Serial.println(line);
        }
        line = "";
    } else if (c != '\r') {
        line += c;
    }
}

// --- Companion app (board_protocol.h) ------------------------------------
static void notifyBoardFix(bool valid, const insta::Fix& fix, const insta::UtcTime& t) {
    uint8_t f[board::FIX_SIZE] = {};
    f[0] = board::VERSION;
    f[1] = valid ? 1 : 0;
    board::put16(f + 2, t.year);
    f[4] = t.month; f[5] = t.day; f[6] = t.hour; f[7] = t.minute; f[8] = t.second;
    board::put16(f + 10, t.millisecond);
    board::put32(f + 12, (uint32_t)(int32_t)lround(fix.latitude * 1e7));
    board::put32(f + 16, (uint32_t)(int32_t)lround(fix.longitude * 1e7));
    board::put32(f + 20, (uint32_t)(int32_t)lround(fix.altitude * 1000));
    double cms = fix.speed * 100;
    board::put16(f + 24, (uint16_t)(cms < 0 ? 0 : cms > 65535 ? 65535 : cms));
    board::put16(f + 26, fix.course >= 0 ? (uint16_t)lround(fix.course * 100) % 36000 : 0xFFFF);
    f[28] = gps.satellites.isValid() ? gps.satellites.value() : 0;
    f[29] = gps.hdop.isValid() ? (uint8_t)min(254.0, gps.hdop.hdop() * 10) : 0xFF;
    boardSvc.notifyFix(f);
}

// The GNSS clock as UTC; zeros until the receiver knows the time.
static insta::UtcTime gnssTime() {
    insta::UtcTime t{2000, 1, 1, 0, 0, 0, 0};
    if (gps.date.isValid() && gps.date.year() > 2000) {
        t.year = gps.date.year();
        t.month = gps.date.month();
        t.day = gps.date.day();
    }
    if (gps.time.isValid()) {
        t.hour = gps.time.hour();
        t.minute = gps.time.minute();
        t.second = gps.time.second();
        t.millisecond = gps.time.centisecond() * 10;
    }
    return t;
}

// TinyGPSPlus keeps isValid() true forever after the first position, so a
// fix only counts while it is fresh.
static bool haveFix() {
    return gps.location.isValid() && gps.location.age() < 1500;
}

// One GPS frame per GNSS epoch; a void frame without a fix, so the remote
// never falls silent.
static void sendGps() {
    insta::Fix fix{0, 0, 0, 0, -1};
    bool valid = haveFix();
    if (valid) {
        fix = {gps.location.lat(), gps.location.lng(),
               gps.altitude.isValid() ? gps.altitude.meters() : 0.0,
               gps.speed.isValid() ? gps.speed.mps() : 0.0,
               gps.course.isValid() ? gps.course.deg() : -1.0};
    }
    insta::UtcTime t = gnssTime();
    x5.sendGps(valid ? &fix : nullptr, t);
    lastGpsSent = millis();

    // The Osmo gets nothing without a fix (DJI's demo does the same).
    dji::GpsSample sample{t.year, t.month, t.day, t.hour, t.minute, t.second,
                          fix.latitude, fix.longitude, fix.altitude, fix.speed, fix.course,
                          gps.satellites.isValid() ? gps.satellites.value() : 0};
    osmo.setFix(sample, valid);
    notifyBoardFix(valid, fix, t);
    if (valid && t.year > 2000) {
        ride::Point p{0, (int32_t)lround(fix.latitude * 1e7), (int32_t)lround(fix.longitude * 1e7),
                      (int32_t)lround(fix.altitude * 1000), (uint16_t)min(65535.0, fix.speed * 100),
                      fix.course < 0 ? (uint16_t)0xFFFF : (uint16_t)lround(fix.course * 100) % 36000,
                      (uint8_t)sample.satellites,
                      gps.hdop.isValid() ? (uint8_t)min(254.0, gps.hdop.hdop() * 10) : (uint8_t)0xFF};
        rideLog.add(p, ride::unixTime(t.year, t.month, t.day, t.hour, t.minute, t.second), t.millisecond);
    }
}

// One button for both cameras, like RemoteGPS's big record button: while
// either records (or is being started), stop both; otherwise start both.
// X5Recorder turns the wish into shutter presses.
// A start for a camera that sleeps or is not linked wakes it and is held
// here; pollRecordWish() starts it once it is back. 45 s, as in RemoteGPS.
static const uint32_t RECORD_WISH_MS = 45000;
static struct {
    uint32_t until = 0;            // 0 = no wish
    bool osmo = false, x5 = false; // still to start
    uint32_t osmoReadyAt = 0, x5ReadyAt = 0;
} recordWish;

static bool osmoReady() { return osmo.state() == OsmoLink::State::connected && !osmo.asleep(); }

static void startWake();
static void showNotice(const char* text, uint32_t ms);

// Start (or stop) the targeted cameras; a start wakes the ones that sleep.
static void setRecording(bool start, uint8_t targets) {
    bool wantOsmo = targets & board::TARGET_OSMO, wantX5 = targets & board::TARGET_X5;
    if (!start) {
        recordWish.until = 0;
        if (wantOsmo && osmoReady()) osmo.setRecording(false);
        if (wantX5 && x5.linked()) x5rec.request(false);
        return;
    }
    uint8_t address[6];
    bool wakeOsmo = wantOsmo && !osmoReady() && osmo.pairedAddressNative(address);
    bool wakeX5 = wantX5 && !x5.linked() && x5Serial.length() == 6;
    if (wantOsmo && osmoReady()) osmo.setRecording(true);
    if (wantX5 && x5.linked()) x5rec.request(true);
    if (wakeOsmo || wakeX5) {
        recordWish = {millis() + RECORD_WISH_MS, wakeOsmo, wakeX5, 0, 0};
        if (recordWish.until == 0) recordWish.until = 1;
        logEvent("record: waking %s%s to record", wakeOsmo ? "Osmo " : "", wakeX5 ? "X5" : "");
        showNotice("waking to record", 4000);
        startWake();
    }
}

// Starts each woken camera as soon as it is back and has settled; neither
// waits for the other.
static void pollRecordWish() {
    if (!recordWish.until) return;
    uint32_t now = millis();
    if ((int32_t)(now - recordWish.until) >= 0) {
        logEvent("record: gave up waiting for %s%s", recordWish.osmo ? "Osmo " : "", recordWish.x5 ? "X5" : "");
        recordWish.until = 0;
        return;
    }
    if (recordWish.osmo) {
        bool ready = osmoReady() && osmo.battery() >= 0;
        if (!ready) recordWish.osmoReadyAt = 0;
        else if (!recordWish.osmoReadyAt) recordWish.osmoReadyAt = now;
        else if (now - recordWish.osmoReadyAt >= 1500) {
            recordWish.osmo = false;
            osmo.setRecording(true);
            logEvent("record: Osmo back, start");
        }
    }
    // The X5's display text came ~7 s after it linked (2026-10-19); waiting
    // for it made the start 9 s late, so linked + 3 s will do, or the text.
    if (recordWish.x5) {
        bool ready = x5.linked();
        if (!ready) recordWish.x5ReadyAt = 0;
        else if (!recordWish.x5ReadyAt) recordWish.x5ReadyAt = now;
        else if (now - recordWish.x5ReadyAt >= 3000 || x5Text.length() > 0) {
            recordWish.x5 = false;
            x5rec.request(true);
            logEvent("record: X5 back, start");
        }
    }
    if (!recordWish.osmo && !recordWish.x5) recordWish.until = 0;
}

static void toggleRecording() {
    bool x5Recording = x5.linked() && x5rec.effectiveRecording();
    bool start = !(x5Recording || osmo.recording() || recordWish.until);
    setRecording(start, board::TARGET_X5 | board::TARGET_OSMO);
    logEvent("button: %s both", start ? "start" : "stop");
}

static void onX5Message(const insta::CameraMessage& m) {
    switch (m.kind) {
    case insta::CameraMessage::serial:
        if (m.text != x5Serial) {
            // Kept for the wake beacon, which needs it while the X5 sleeps.
            x5Serial = m.text;
            Preferences prefs;
            prefs.begin("x5remote", false);
            prefs.putString("x5serial", x5Serial);
            prefs.end();
            logEvent("x5: serial %s", m.text.c_str());
        }
        break;
    case insta::CameraMessage::recording:
        if (x5Elapsed < 0) logEvent("x5: recording");
        x5Elapsed = m.elapsedSeconds;
        x5rec.cameraReports(true);
        break;
    case insta::CameraMessage::format:
    case insta::CameraMessage::remaining:
        if (x5Elapsed >= 0) logEvent("x5: stopped");
        x5Elapsed = -1;
        x5Text = m.text;
        x5rec.cameraReports(false);
        break;
    default:
        break;
    }
}

static void onX5Link(bool linked) {
    if (linked && pairingUntil) {
        pairingUntil = 0;
        x5.setPairingAllowed(false);
        osmo.resume();
        logEvent("pairing: X5 paired, Osmo resumes");
    }
    if (!linked) {
        x5rec.reset();
        x5Elapsed = -1;
        x5Text = "";
    }
}

// --- Display -------------------------------------------------------------
// Drawn into an off-screen sprite and pushed in one go, so nothing flickers.
static LGFX_Sprite canvas(&tft);
static BatteryReading boardBattery{-1, -1};
static uint32_t osmoRecordingSince = 0;  // the Osmo reports no timer of its own

static const uint16_t GREY = 0x7BEF;

// A short message in the footer, e.g. why the board refused to switch off.
static const char* notice = nullptr;
static uint32_t noticeUntil = 0;

// Power off with the phone linked: dark and without cameras, awake only until
// the app has fetched the finished rides. 0 = not in the grace period.
static uint32_t graceSince = 0;
static const uint32_t GRACE_IDLE_MS = 60000;  // since the app's last ride command
static void showNotice(const char* text, uint32_t ms) {
    notice = text;
    noticeUntil = millis() + ms;
}

static void formatTimer(char* out, size_t size, uint32_t seconds) {
    snprintf(out, size, "%02lu:%02lu:%02lu", seconds / 3600, seconds / 60 % 60, seconds % 60);
}

// One camera: status dot, name, state on the first line; detail below.
static void drawCamera(int y, const char* name, uint16_t dot, const char* state,
                       bool recording, uint32_t recSeconds, const String& detail) {
    canvas.fillCircle(4, y + 3, 3, dot);
    canvas.setTextColor(TFT_WHITE);
    canvas.setCursor(12, y);
    canvas.print(name);
    canvas.setTextColor(dot);
    canvas.setCursor(48, y);
    canvas.print(state);
    canvas.setCursor(12, y + 10);
    if (recording) {
        char t[12];
        formatTimer(t, sizeof t, recSeconds);
        canvas.fillRoundRect(12, y + 9, 22, 10, 2, TFT_RED);
        canvas.setTextColor(TFT_WHITE);
        canvas.setCursor(14, y + 10);
        canvas.print("REC");
        canvas.setTextColor(TFT_RED);
        canvas.setCursor(40, y + 10);
        canvas.print(t);
    } else {
        canvas.setTextColor(GREY);
        canvas.print(detail);
    }
}

static void drawStatus() {
    canvas.fillScreen(TFT_BLACK);
    canvas.setTextSize(1);

    // Header: GPS left, board battery right.
    bool fix = haveFix();
    // Searching: the satellites heard, red below the 4 a fix needs, yellow
    // once there are enough to expect one.
    canvas.setTextColor(fix ? TFT_GREEN : sky.heard >= 4 ? TFT_YELLOW : TFT_RED);
    canvas.setCursor(0, 0);
    if (fix) canvas.printf("GPS %u sats %uHz", gps.satellites.value(), rmcRate);
    else canvas.printf("GPS %u sats, no fix", sky.heard);
    char bat[8] = "--";
    if (boardBattery.percent >= 0) snprintf(bat, sizeof bat, "%d%%", boardBattery.percent);
    else if (boardBattery.volts > 4.4f) snprintf(bat, sizeof bat, "USB");
    canvas.setTextColor(boardBattery.percent >= 0 && boardBattery.percent <= 15 ? TFT_RED : TFT_WHITE);
    canvas.setCursor(160 - 6 * strlen(bat), 0);
    canvas.print(bat);
    canvas.drawFastHLine(0, 10, 160, GREY);

    // X5
    uint16_t x5Dot = x5.linked() ? TFT_GREEN : TFT_ORANGE;
    String x5Detail = x5.linked() ? x5Text : (x5Serial.length() ? "sleeping? hold 2s" : "pair from X5 menu");
    drawCamera(14, "X5", x5Dot, x5.linked() ? (x5rec.pending() ? "busy" : "linked") : "waiting",
               x5Elapsed >= 0, x5Elapsed >= 0 ? x5Elapsed : 0, x5Detail);

    // Osmo
    bool osmoUp = osmo.state() == OsmoLink::State::connected;
    uint16_t osmoDot = osmoUp ? (osmo.asleep() ? GREY : TFT_GREEN) : TFT_ORANGE;
    String osmoDetail = osmo.battery() >= 0 ? String("battery ") + osmo.battery() + "%" : "";
    if (osmo.state() == OsmoLink::State::handshaking) osmoDetail = "confirm on camera";
    uint32_t osmoRec = osmo.recording() && osmoRecordingSince ? (millis() - osmoRecordingSince) / 1000 : 0;
    drawCamera(38, "Osmo", osmoDot, osmo.stateName(), osmo.recording(), osmoRec, osmoDetail);

    // Footer: wake progress, else position and speed.
    canvas.drawFastHLine(0, 60, 160, GREY);
    canvas.setCursor(0, 64);
    if (notice && (int32_t)(millis() - noticeUntil) < 0) {
        canvas.setTextColor(TFT_YELLOW);
        canvas.print(notice);
    } else if (pairingOpen()) {
        canvas.setTextColor(TFT_CYAN);
        canvas.printf("Pair X5 now (%lus)", (pairingUntil - millis()) / 1000);
        canvas.setCursor(0, 72);
        canvas.setTextColor(GREY);
        canvas.print("X5 menu: remote > pair");
    } else if (wakeStep != WakeStep::none) {
        canvas.setTextColor(TFT_CYAN);
        canvas.printf("waking %s...", wakeStep == WakeStep::x5 ? "X5" : "Osmo");
    } else if (fix) {
        canvas.setTextColor(TFT_WHITE);
        canvas.printf("%.5f %.5f", gps.location.lat(), gps.location.lng());
        canvas.setCursor(0, 72);
        canvas.setTextColor(GREY);
        canvas.printf("%.1f km/h  %.0f m", gps.speed.kmph(), gps.altitude.meters());
    } else {
        canvas.setTextColor(GREY);
        canvas.print("waiting for satellites");
    }
    // A phone is pairing with the control service: show its passkey big.
    uint32_t passkey = boardSvc.pairingPasskey();
    if (passkey) {
        canvas.fillRect(0, 12, 160, 68, TFT_BLACK);
        canvas.setTextColor(TFT_CYAN);
        canvas.setCursor(0, 16);
        canvas.print("Pair phone, enter:");
        canvas.setTextSize(3);
        canvas.setTextColor(TFT_WHITE);
        canvas.setCursor(26, 36);
        canvas.printf("%06lu", passkey);
        canvas.setTextSize(1);
    }
    canvas.pushSprite(0, 0);
}

static void notifyBoardStatus() {
    uint8_t st[board::STATUS_SIZE] = {};
    st[0] = board::VERSION;
    uint8_t flags = 0;
    bool osmoUp = osmo.state() == OsmoLink::State::connected;
    if (x5.linked()) flags |= board::X5_LINKED;
    if (x5Elapsed >= 0) flags |= board::X5_RECORDING;
    if (x5rec.pending()) flags |= board::X5_PENDING;
    if (osmoUp) flags |= board::OSMO_LINKED;
    if (osmo.recording()) flags |= board::OSMO_RECORDING;
    if (osmo.asleep()) flags |= board::OSMO_ASLEEP;
    if (haveFix()) flags |= board::GPS_FIX;
    if (wakeStep != WakeStep::none) flags |= board::WAKING;
    st[1] = flags;
    st[2] = static_cast<uint8_t>(osmo.state());
    st[3] = osmo.battery() >= 0 ? osmo.battery() : 0xFF;
    st[4] = boardBattery.percent >= 0 ? boardBattery.percent : 0xFF;
    st[5] = gps.satellites.isValid() ? gps.satellites.value() : 0;
    st[6] = rmcRate;
    static bool wasReady = false;
    bool ready = ridesReady();
    if (ready != wasReady) logEvent("rides: %s", ready ? "a finished ride waits for the app" : "nothing left to fetch");
    wasReady = ready;
    st[7] = (ready ? board::RIDES_READY : 0) | (graceSince ? board::POWERING_OFF : 0);
    board::put32(st + 8, x5Elapsed >= 0 ? (uint32_t)x5Elapsed : 0xFFFFFFFF);
    uint32_t osmoRec = osmo.recording() && osmoRecordingSince ? (millis() - osmoRecordingSince) / 1000 : 0xFFFFFFFF;
    board::put32(st + 12, osmoRec);
    memcpy(st + 16, x5Serial.c_str(), min((size_t)6, (size_t)x5Serial.length()));
    boardSvc.notifyStatus(st);
}

static void startWake();
static void openX5Pairing();
static void setTxPower(int dbm);

// Commands from the app do what the button does.
static void onBoardCommand(const std::vector<uint8_t>& c) {
    // Dark and without cameras: only the ride log is served.
    if (graceSince && (c[0] < board::CMD_RIDE_LIST || c[0] > board::CMD_RIDE_DELETE)) {
        logEvent("app: command 0x%02x ignored while off", c[0]);
        return;
    }
    uint8_t targets = c.size() > 2 ? c[2] : (board::TARGET_X5 | board::TARGET_OSMO);
    switch (c[0]) {
    case board::CMD_RECORD: {
        uint8_t action = c.size() > 1 ? c[1] : 2;
        logEvent("app: record %s (targets %u)", action == 2 ? "toggle" : action ? "start" : "stop", targets);
        if (action == 2) {
            toggleRecording();
            break;
        }
        bool start = action == 1;
        setRecording(start, targets);
        break;
    }
    case board::CMD_WAKE:
        logEvent("app: wake");
        startWake();
        break;
    case board::CMD_FORGET:
        logEvent("app: forget (targets %u)", c.size() > 1 ? c[1] : 0);
        if (c.size() > 1 && (c[1] & board::TARGET_OSMO)) osmo.forget();
        if (c.size() > 1 && (c[1] & board::TARGET_X5)) openX5Pairing();
        break;
    case board::CMD_SLEEP:
        logEvent("app: sleep (targets %u)", targets);
        sleepCameras(c.size() > 1 ? c[1] : (board::TARGET_X5 | board::TARGET_OSMO));
        break;
    case board::CMD_RIDE_LIST:
        rideTransfer.list();
        break;
    case board::CMD_RIDE_READ:
        if (c.size() >= 8)
            rideTransfer.read({(uint16_t)(c[1] | c[2] << 8), c[3]},
                              (uint32_t)c[4] | c[5] << 8 | c[6] << 16 | (uint32_t)c[7] << 24);
        break;
    case board::CMD_RIDE_DELETE:
        if (c.size() >= 4) rideTransfer.remove({(uint16_t)(c[1] | c[2] << 8), c[3]});
        break;
    default:
        break;
    }
}

// --- Ride transfer ---------------------------------------------------------
// Ride data only while plenty of BLE buffers are free: the X5's GPS frames
// and the Fix/Status notifications use notify(), which drops silently when
// the pool is empty.
static int RIDE_BUFFER_RESERVE = 8;

static bool sendRidesToPhone(const uint8_t* data, size_t length) {
    if (os_msys_num_free() < RIDE_BUFFER_RESERVE) return false;
    return boardSvc.sendRides(x5.phoneHandleValue(), data, length);
}

static size_t ridesChunkPayload() {
    return min<size_t>(boardSvc.mtu(x5.phoneHandleValue()), 256) - 3 - board::RIDE_DATA_HEADER;
}

// The phone's link runs at 30-60 ms (iOS takes 60), which keeps three links
// stable during a ride but carries only ~6 KB/s of ride data. While a
// transfer runs it asks for exactly 15 ms (~30 KB/s, 2026-10-19; a 15-30 ms
// range left iOS at 30), and gives the calm rhythm back 5 s after.
static void pollTransferRhythm() {
    static bool fast = false;
    uint16_t phone = x5.phoneHandleValue();
    bool want = phone != 0xFFFF && rideTransfer.lastActivity() != 0 &&
                millis() - rideTransfer.lastActivity() < 5000;
    if (want == fast) return;
    fast = want;
    if (phone == 0xFFFF) return;
    if (fast) NimBLEDevice::getServer()->updateConnParams(phone, 12, 12, 0, 500);
    else NimBLEDevice::getServer()->updateConnParams(phone, 24, 48, 0, 500);
    logEvent("rides: %s link rhythm", fast ? "fast (15 ms)" : "calm");
}

static bool ridesReady() {
    ride::PartId first;
    return rideLog.finished(&first, 1) > 0;
}

static void openX5Pairing() {
    x5.forget();
    x5.setPairingAllowed(true);
    boardSvc.openPairingWindow(PAIRING_MS);  // a phone may pair as well
    osmo.pause(PAIRING_MS);
    pairingUntil = millis() + PAIRING_MS;
    logEvent("pairing: X5 window open, select the remote on the X5");
}

// Starts the wake sequence for whichever paired camera is not linked.
static void startWake() {
    wakeStep = WakeStep::none;
    if (!x5.linked() && x5Serial.length() == 6) {
        x5.advertiseTemporarily(insta::wakeAdvertisement(x5Serial), X5_WAKE_MS);
        wakeStep = WakeStep::x5;
        logEvent("wake: x5 beacon");
        return;
    }
    uint8_t address[6];
    if (!osmoReady() && osmo.pairedAddressNative(address)) {
        x5.advertiseTemporarily(dji::wakeAdvertisement(address), OSMO_WAKE_MS);
        wakeStep = WakeStep::osmo;
        logEvent("wake: osmo WKP");
        return;
    }
    logEvent("wake: nothing to wake");
}

// One step a time, once the previous advertisement has run out. The Osmo
// gets a second broadcast if the first did not wake it.
static void pollWake() {
    if (wakeStep == WakeStep::none || x5.advertisingTemporarily()) return;
    uint8_t address[6];
    bool osmoAsleep = !osmoReady() && osmo.pairedAddressNative(address);
    if (wakeStep == WakeStep::x5 && osmoAsleep) {
        x5.advertiseTemporarily(dji::wakeAdvertisement(address), OSMO_WAKE_MS);
        wakeStep = WakeStep::osmo;
        logEvent("wake: osmo WKP");
        return;
    }
    if (wakeStep == WakeStep::osmo && osmoAsleep) {
        x5.advertiseTemporarily(dji::wakeAdvertisement(address), OSMO_WAKE_MS);
        wakeStep = WakeStep::osmoAgain;
        logEvent("wake: osmo WKP again");
        return;
    }
    wakeStep = WakeStep::none;
    logEvent("wake: done");
}

// --- Radio: TX power and link quality ----------------------------------
// Without a setting, ESP-IDF transmits at +3 dBm on the S3 (esp_bt.h).
static int txPowerDbm() {
    esp_power_level_t level = esp_ble_tx_power_get(ESP_BLE_PWR_TYPE_DEFAULT);
    return level == ESP_PWR_LVL_INVALID ? 3 : (int)level * 3 - 24;
}

static void setTxPower(int dbm) {
    int level = (dbm + 24) / 3;
    if (level < ESP_PWR_LVL_N24) level = ESP_PWR_LVL_N24;
    if (level > ESP_PWR_LVL_P21) level = ESP_PWR_LVL_P21;
    // Default, advertising, scan, and every connection handle, so links that
    // already exist change too.
    for (int type = ESP_BLE_PWR_TYPE_CONN_HDL0; type <= ESP_BLE_PWR_TYPE_DEFAULT; type++) {
        esp_ble_tx_power_set((esp_ble_power_type_t)type, (esp_power_level_t)level);
    }
    logEvent("radio: TX power %d dBm", level * 3 - 24);
}

// Every 10 s on USB (not the event log): how strongly the board receives
// each link. The phone logs the reverse direction itself.
static void logLinkQuality() {
    char line[120];
    int n = snprintf(line, sizeof line, "RSSI tx=%ddBm", txPowerDbm());
    NimBLEServer* server = NimBLEDevice::getServer();
    for (uint16_t h : server->getPeerDevices()) {
        int8_t rssi = 0;
        if (ble_gap_conn_rssi(h, &rssi) != 0) continue;
        const char* who = h == x5.phoneHandleValue() ? "phone" : h == x5.cameraHandleValue() ? "x5" : "peer";
        n += snprintf(line + n, sizeof line - n, " %s=%d", who, rssi);
    }
    int osmoRssi = osmo.rssi();
    if (osmoRssi) snprintf(line + n, sizeof line - n, " osmo=%d", osmoRssi);
    Serial.println(line);
}

// USB commands: "gnss <sentence>" sends a raw command to the receiver,
// "shutter" presses the X5's shutter.
static String usbLine;
// Test aid: n synthetic 10 Hz points heading north from 52.0, 5.0 at 5 m/s,
// so the ride log and its transfer can be exercised indoors.
static void rideTest(int n) {
    static uint64_t at = (uint64_t)ride::unixTime(2026, 1, 1, 0, 0, 0) * 1000;
    static int32_t lat = 520000000;
    for (int i = 0; i < n; i++) {
        at += 100;
        lat += 45;  // 0.5 m
        rideLog.add({0, lat, 50000000, 10000, 500, 0, 9, 9}, at / 1000, at % 1000);
        if (i % 500 == 499) rideLog.flush();
    }
    Serial.printf("ridetest: %d points added\n", n);
}

// Test aid: the same chunked read the app gets, as hex over USB.
static bool printChunk(const uint8_t* data, size_t length) {
    static const char hex[] = "0123456789abcdef";
    char line[8 + 2 * (board::RIDE_DATA_HEADER + 256)] = "chunk ";
    size_t n = 6;
    for (size_t i = 0; i < length; i++) {
        line[n++] = hex[data[i] >> 4];
        line[n++] = hex[data[i] & 15];
    }
    line[n++] = '\n';
    Serial.write(line, n);
    return true;
}

static void rideDump(const String& args) {
    unsigned r = 0, p = 0;
    unsigned long offset = 0;  // optional, to resume after a garbled line
    if (sscanf(args.c_str(), "%u %u %lu", &r, &p, &offset) < 2) return;
    rideTransfer.read({(uint16_t)r, (uint8_t)p}, offset);
    while (rideTransfer.busy()) rideTransfer.poll(printChunk, 256 - 3 - board::RIDE_DATA_HEADER, 64);
}

// Test aid: how long the ride log's file operations take.
static void fsBench() {
    ride::PartId parts[8];
    if (rideLog.finished(parts, 8) == 0) return;
    uint8_t buf[256];
    uint32_t t = micros();
    rideLog.size(parts[0]);
    uint32_t tSize = micros() - t;
    t = micros();
    rideLog.read(parts[0], 500000, buf, 245);
    uint32_t tRead = micros() - t;
    t = micros();
    rideLog.read(parts[0], 1000, buf, 245);
    uint32_t tReadNear = micros() - t;
    t = micros();
    ride::PartId first;
    rideLog.finished(&first, 1);
    uint32_t tList = micros() - t;
    Serial.printf("fsbench: size %lu us, read@500k %lu us, read@1k %lu us, finished() %lu us\n",
                  (unsigned long)tSize, (unsigned long)tRead, (unsigned long)tReadNear, (unsigned long)tList);
}

static void pollUsbCommands() {
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\n' || c == '\r') {
            if (usbLine.startsWith("gnss ")) gnssCommand(usbLine.substring(5).c_str(), 500);
            if (usbLine == "shutter") x5.press(insta::Button::shutter);
            if (usbLine == "rec") toggleRecording();
            if (usbLine == "wake") startWake();
            if (usbLine == "log") printEventLog();
            if (usbLine == "off") switchOff();
            if (usbLine == "rides") rideLog.printList();
            if (usbLine == "ridenew") rideLog.newRide();
            if (usbLine == "fsbench") fsBench();
            if (usbLine.startsWith("xfer ")) {
                // Test aid: "xfer <min> <max> <reserve>", interval in 1.25 ms units.
                int mn = 0, mx = 0, reserve = 0;
                if (sscanf(usbLine.c_str() + 5, "%d %d %d", &mn, &mx, &reserve) == 3) {
                    RIDE_BUFFER_RESERVE = reserve;
                    if (x5.phoneHandleValue() != 0xFFFF)
                        NimBLEDevice::getServer()->updateConnParams(x5.phoneHandleValue(), mn, mx, 0, 500);
                    Serial.printf("xfer: interval %d-%d, reserve %d\n", mn, mx, reserve);
                }
            }
            if (usbLine.startsWith("ridedump ")) rideDump(usbLine.substring(9));
            if (usbLine.startsWith("ridetest ")) rideTest(usbLine.substring(9).toInt());
            if (usbLine == "pair") boardSvc.openPairingWindow(PAIRING_MS);
            if (usbLine.startsWith("power ")) setTxPower(usbLine.substring(6).toInt());
            if (usbLine == "unbond") {
                NimBLEDevice::deleteAllBonds();
                logEvent("ble: all bonds deleted");
            }
            if (usbLine == "conns") {
                NimBLEServer* server = NimBLEDevice::getServer();
                Serial.printf("server connections: %u, advertising: %d, BLE buffers free: %d\n",
                              server->getConnectedCount(), NimBLEDevice::getAdvertising()->isAdvertising(),
                              os_msys_num_free());
                for (uint16_t h : server->getPeerDevices()) {
                    NimBLEConnInfo info = server->getPeerIDInfo(h);
                    Serial.printf("  handle %u: %s encrypted=%d authenticated=%d bonded=%d interval=%.2f ms mtu=%u\n", h,
                                  info.getIdAddress().toString().c_str(), info.isEncrypted(),
                                  info.isAuthenticated(), info.isBonded(), info.getConnInterval() * 1.25,
                                  info.getMTU());
                }
            }
            usbLine = "";
        } else {
            usbLine += c;
        }
    }
}

// --- Off state -------------------------------------------------------------
// Off = Vext low (display, GNSS, LNA) and the ESP32 in deep sleep. The UC6580's
// V_BACK hangs on VDD_3V3 through D5, so its RTC and retention RAM keep time,
// position and ephemeris: switched back on within a few hours it hot-starts.
static const uint32_t CLICK_GAP_MS = 400;  // max pause between clicks of a series
static const int OFF_CLICKS = 5;
static const int ON_CLICKS = 4;            // one of the five may fall in the boot

[[noreturn]] static void sleepNow() {
    while (digitalRead(PIN_BUTTON) == LOW) delay(10);  // else it wakes at once
    delay(50);
    digitalWrite(PIN_VEXT, LOW);
    pinMode(PIN_BAT_CTRL, OUTPUT);
    digitalWrite(PIN_BAT_CTRL, LOW);
    pinMode(PIN_TFT_BL, OUTPUT);
    digitalWrite(PIN_TFT_BL, LOW);
    gpio_hold_en((gpio_num_t)PIN_VEXT);
    gpio_hold_en((gpio_num_t)PIN_BAT_CTRL);
    gpio_hold_en((gpio_num_t)PIN_TFT_BL);
    gpio_deep_sleep_hold_en();
    rtc_gpio_pullup_en(GPIO_NUM_0);
    rtc_gpio_pulldown_dis(GPIO_NUM_0);
    esp_sleep_enable_ext0_wakeup(GPIO_NUM_0, 0);
    esp_deep_sleep_start();
}

static bool anyRecording() {
    return osmo.recording() || x5Elapsed >= 0 || (x5.linked() && x5rec.effectiveRecording());
}

// Cameras to sleep to save their batteries: the Osmo with DJI's power mode 3
// (its link stays), the X5 with the remote's power-off (SchrodiL "01 00 03":
// it drops the link and the wake beacon brings it back; the "01 00 00"
// sleep/wake toggle did nothing on an X5). Wake brings both back.
static bool sleepCameras(uint8_t targets) {
    if (anyRecording()) {
        showNotice("stop recording first", 2500);
        logEvent("sleep: refused, a camera records");
        return false;
    }
    bool osmoAwake = osmo.state() == OsmoLink::State::connected && !osmo.asleep();
    if ((targets & board::TARGET_OSMO) && osmoAwake) osmo.requestSleep();
    if ((targets & board::TARGET_X5) && x5.linked()) x5.press(insta::Button::power, insta::POWER_OFF);
    logEvent("sleep: cameras (osmo %d, x5 %d)", osmoAwake, x5.linked());
    showNotice("cameras to sleep", 2500);
    return true;
}

static void switchOff() {
    if (graceSince) {  // five clicks while dark: on again
        logEvent("on again during the grace period");
        Serial.flush();
        esp_restart();
    }
    if (anyRecording()) {
        showNotice("stop recording first", 2500);
        logEvent("off: refused, a camera records");
        return;
    }
    logEvent("off");
    sleepCameras(board::TARGET_X5 | board::TARGET_OSMO);  // sent during the second of "off"
    rideLog.finish();
    Serial.flush();
    canvas.fillScreen(TFT_BLACK);
    canvas.setTextSize(2);
    canvas.setTextColor(TFT_WHITE);
    canvas.setCursor(62, 32);
    canvas.print("off");
    canvas.pushSprite(0, 0);
    delay(1000);
    tft.setBrightness(0);
    if (x5.phoneHandleValue() == 0xFFFF || !ridesReady()) sleepNow();

    // The phone is linked and a ride waits: stay reachable for it alone.
    digitalWrite(PIN_VEXT, LOW);
    x5.suspend();
    osmo.pause(24UL * 3600 * 1000);  // until sleep; not a timed reconnect
    // Only the phone is left: the fast rhythm for the transfer.
    NimBLEDevice::getServer()->updateConnParams(x5.phoneHandleValue(), 12, 12, 0, 500);
    graceSince = millis();
    logEvent("off: waiting for the app to fetch the rides");
}

static void graceLoop() {
    pollUsbCommands();
    pollButton();
    boardSvc.poll();
    rideTransfer.work();
    rideTransfer.poll(sendRidesToPhone, ridesChunkPayload(), 16);
    static uint32_t lastStatus = 0;
    if (millis() - lastStatus >= 500) {
        lastStatus = millis();
        notifyBoardStatus();
    }
    uint32_t lastActive = max(graceSince, rideTransfer.lastActivity());
    if (x5.phoneHandleValue() == 0xFFFF) {
        logEvent("off: phone gone");
    } else if (!ridesReady() && !rideTransfer.busy()) {
        logEvent("off: rides fetched");
    } else if (millis() - lastActive > GRACE_IDLE_MS) {
        logEvent("off: app idle for 60 s, rides stay on the board");
    } else {
        return;
    }
    Serial.flush();
    sleepNow();
}

// Woken from the off state: power up only after a series of clicks, so a
// pocket press sends the board straight back to sleep with the display dark.
static void checkPowerOn() {
    if (esp_sleep_get_wakeup_cause() != ESP_SLEEP_WAKEUP_EXT0) return;
    pinMode(PIN_BUTTON, INPUT_PULLUP);
    int clicks = 0;
    bool wasDown = digitalRead(PIN_BUTTON) == LOW;
    uint32_t last = millis();
    while (millis() - last < 3 * CLICK_GAP_MS / 2 && millis() < 4000) {
        bool down = digitalRead(PIN_BUTTON) == LOW;
        if (down != wasDown) last = millis();
        if (!down && wasDown) clicks++;
        wasDown = down;
        delay(10);
    }
    if (clicks < ON_CLICKS) sleepNow();
    gpio_hold_dis((gpio_num_t)PIN_VEXT);
    gpio_hold_dis((gpio_num_t)PIN_BAT_CTRL);
    gpio_hold_dis((gpio_num_t)PIN_TFT_BL);
    gpio_deep_sleep_hold_dis();
}

// USER button, acting on release: one click = record on both cameras (after
// CLICK_GAP_MS, in case more follow); three clicks = cameras to sleep; five
// clicks = cameras to sleep and the board off; 1.5-6 s = wake the
// sleeping ones; 6-12 s = X5 pairing window (forget the X5, pause the Osmo);
// 12 s or more = also forget the Osmo.
static void pollButton() {
    static bool wasDown = false;
    static uint32_t downAt = 0;
    static int clicks = 0;
    static uint32_t lastClickAt = 0;
    bool down = digitalRead(PIN_BUTTON) == LOW;
    if (down && !wasDown) downAt = millis();
    if (!down && clicks && millis() - lastClickAt > CLICK_GAP_MS) {
        if (clicks == 1 && !graceSince) toggleRecording();
        if (clicks == 3 && !graceSince) sleepCameras(board::TARGET_X5 | board::TARGET_OSMO);
        clicks = 0;
    }
    if (!down && wasDown) {
        uint32_t held = millis() - downAt;
        if (held >= 1000) clicks = 0;
        if (graceSince && held >= 1000) {
            // dark and without cameras: long presses mean nothing now
        } else if (held >= 12000) {
            osmo.forget();
            openX5Pairing();
        } else if (held >= 6000) {
            openX5Pairing();
        } else if (held >= 1500) {
            startWake();
        } else if (held > 30 && held < 1000) {
            lastClickAt = millis();
            if (++clicks >= OFF_CLICKS) {
                clicks = 0;
                switchOff();
            }
        }
    }
    wasDown = down;
}

// Diagnostics: every link-level event with its codes, to find out why the
// phone's link drops when an unknown device connects (2026-10-19).
static int logGapEvent(ble_gap_event* e, void*) {
    switch (e->type) {
    case BLE_GAP_EVENT_CONNECT: {
        ble_gap_conn_desc d;
        if (e->connect.status == 0 && ble_gap_conn_find(e->connect.conn_handle, &d) == 0)
            logEvent("gap: connect h=%u ota=%s id=%s role=%s itvl=%u", e->connect.conn_handle,
                     NimBLEAddress(d.peer_ota_addr).toString().c_str(),
                     NimBLEAddress(d.peer_id_addr).toString().c_str(),
                     d.role == BLE_GAP_ROLE_MASTER ? "central" : "peripheral", d.conn_itvl);
        else
            logEvent("gap: connect h=%u status=%d", e->connect.conn_handle, e->connect.status);
        break;
    }
    case BLE_GAP_EVENT_DISCONNECT:
        logEvent("gap: disconnect h=%u reason=0x%03x id=%s", e->disconnect.conn.conn_handle,
                 e->disconnect.reason, NimBLEAddress(e->disconnect.conn.peer_id_addr).toString().c_str());
        break;
    case BLE_GAP_EVENT_CONN_UPDATE: {
        ble_gap_conn_desc d;
        if (ble_gap_conn_find(e->conn_update.conn_handle, &d) == 0)
            logEvent("gap: conn update h=%u status=%d itvl=%u timeout=%u", e->conn_update.conn_handle,
                     e->conn_update.status, d.conn_itvl, d.supervision_timeout);
        break;
    }
    case BLE_GAP_EVENT_ENC_CHANGE:
        logEvent("gap: enc change h=%u status=%d", e->enc_change.conn_handle, e->enc_change.status);
        break;
    case BLE_GAP_EVENT_REPEAT_PAIRING:
        logEvent("gap: REPEAT PAIRING h=%u (NimBLE deletes the old bond)", e->repeat_pairing.conn_handle);
        break;
    case BLE_GAP_EVENT_PASSKEY_ACTION:
        logEvent("gap: passkey action h=%u action=%u", e->passkey.conn_handle, e->passkey.params.action);
        break;
    case BLE_GAP_EVENT_IDENTITY_RESOLVED:
        logEvent("gap: identity resolved h=%u", e->identity_resolved.conn_handle);
        break;
    default:
        break;
    }
    return 0;
}

void setup() {
    checkPowerOn();
    Serial.begin(115200);
    rideLog.begin();
    pinMode(PIN_VEXT, OUTPUT);
    digitalWrite(PIN_VEXT, HIGH);       // GNSS + display power
    pinMode(PIN_GNSS_RESET, OUTPUT);
    digitalWrite(PIN_GNSS_RESET, HIGH); // out of reset
    pinMode(PIN_BUTTON, INPUT_PULLUP);
    delay(100);
    // 2 KB instead of 256 B (~0.16 s of 10 Hz NMEA): a ride-log flush must
    // not cost a sentence.
    gnss.setRxBufferSize(2048);
    gnss.begin(GNSS_BAUD, SERIAL_8N1, PIN_GNSS_RX, PIN_GNSS_TX);

    tft.init();
    tft.setRotation(1);                 // landscape, 160x80
    tft.setBrightness(200);
    tft.setTextSize(1);
    canvas.setColorDepth(16);
    canvas.createSprite(160, 80);
    batteryBegin();
    boardBattery = batteryRead();

    NimBLEDevice::init("X5Remote");
    NimBLEDevice::setCustomGapHandler(logGapEvent);
    NimBLEDevice::setMTU(256);          // the GPS frame is 88 bytes
    // +18 dBm instead of ESP-IDF's +9: the phone then received the board about
    // 12 dB stronger at the same distance (-77 vs -89 dBm, 2026-10-18), still
    // under the EU's 20 dBm for 2.4 GHz.
    setTxPower(18);
    Preferences prefs;
    prefs.begin("x5remote", true);
    x5Serial = prefs.getString("x5serial", "");
    prefs.end();
    x5.onMessage = onX5Message;
    x5.onLink = onX5Link;
    x5.begin();
    boardSvc.onCommand = onBoardCommand;
    boardSvc.begin();
    // A fresh board pairs its first X5 like a window opened at boot.
    if (!x5.hasPairedCamera()) {
        x5.setPairingAllowed(true);
        pairingUntil = millis() + PAIRING_MS;
    }
    x5.startAdvertising();  // only now: all services exist
    osmo.begin();
    Serial.printf("X5Remote started, BLE address %s\n", NimBLEDevice::getAddress().toString().c_str());
}

static bool configured = false;

void loop() {
    if (graceSince) {
        graceLoop();
        return;
    }
    if (!configured && millis() > 3000) {
        configured = true;
        configureGnss();
    }
    while (gnss.available()) handleGnssChar(gnss.read());
    pollUsbCommands();
    pollButton();
    x5.poll();
    x5rec.poll();
    boardSvc.poll();
    if (pairingUntil && !pairingOpen()) {
        pairingUntil = 0;  // the Osmo's pause has run out as well
        x5.setPairingAllowed(false);
        logEvent("pairing: window closed without an X5");
    }
    pollWake();
    pollRecordWish();

    // Normally one frame per RMC (10 Hz); a fallback keeps the link fed.
    if (rmcPending || millis() - lastGpsSent > 300) {
        rmcPending = false;
        sendGps();
    }
    // Ride chunks every pass, but only while RIDE_BUFFER_RESERVE buffers stay
    // free for the next GPS frame.
    rideTransfer.poll(sendRidesToPhone, ridesChunkPayload(), 4);
    pollTransferRhythm();
    rideLog.poll();       // after the GPS frame: a flush can take a while
    rideTransfer.work();
    loopsThisSecond++;
    static uint16_t lastPhone = 0xFFFF;
    if (x5.phoneHandleValue() != lastPhone) {
        lastPhone = x5.phoneHandleValue();
        if (lastPhone == 0xFFFF) rideTransfer.reset();
    }

    uint32_t now = millis();
    if (now - lastSecond >= 1000) {
        lastSecond = now;
        rmcRate = rmcThisSecond;
        rmcThisSecond = 0;
        Serial.printf("loops=%lu nmea ok=%lu bad=%lu  ", (unsigned long)loopsThisSecond,
                      (unsigned long)gps.passedChecksum(), (unsigned long)gps.failedChecksum());
        loopsThisSecond = 0;
        trackFix();
        Serial.printf("sky %u/%u/%u best %u  ", sky.inView, sky.heard, sky.strong, sky.best);
        Serial.printf("fix=%d sats=%u rate=%uHz x5=%d sn=%s rec=%d text=%s osmo=%s rec=%d bat=%d board=%.2fV %d%%\n",
                      haveFix(), gps.satellites.value(), rmcRate, x5.linked(),
                      x5Serial.c_str(), x5Elapsed, x5Text.c_str(), osmo.stateName(),
                      osmo.recording(), osmo.battery(), boardBattery.volts, boardBattery.percent);
    }

    // The Osmo has no timer of its own; count from its first recording report.
    if (osmo.recording() && osmoRecordingSince == 0) osmoRecordingSince = now;
    if (!osmo.recording()) osmoRecordingSince = 0;

    static uint32_t lastRssi = 0;
    if (now - lastRssi >= 10000) {
        lastRssi = now;
        logLinkQuality();
    }

    static uint32_t lastBattery = 0;
    if (now - lastBattery >= 30000) {
        lastBattery = now;
        boardBattery = batteryRead();
    }

    static uint32_t lastDraw = 0;
    if (now - lastDraw >= 500) {  // twice a second keeps the timers smooth
        lastDraw = now;
        drawStatus();
        notifyBoardStatus();
    }
}
