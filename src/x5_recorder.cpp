#include "x5_recorder.h"
#include "event_log.h"

static const uint32_t WISH_MS = 20000;
static const uint32_t SETTLE_MS = 3000;
static const uint32_t CONFIRM_MS = 8000;

static bool passed(uint32_t at) { return (int32_t)(millis() - at) >= 0; }

void X5Recorder::request(bool recording) {
    hasWish = true;
    wish = recording;
    wishUntil = millis() + WISH_MS;
    if (hasPending && pendingTarget != recording) {
        logEvent("x5: %s queued until it confirms", recording ? "start" : "stop");
    }
    reconcile(true);
}

bool X5Recorder::effectiveRecording() const { return hasWish ? wish : reported; }

void X5Recorder::cameraReports(bool recording) {
    reported = recording;
    if (hasPending && recording == pendingTarget) hasPending = false;
    reconcile(false);
}

void X5Recorder::reset() {
    hasWish = false;
    hasPending = false;
    settleAt = 0;
    reported = false;
}

void X5Recorder::reconcile(bool immediately) {
    if (!hasWish) return;
    if (passed(wishUntil)) {
        hasWish = false;
        settleAt = 0;
        return;
    }
    if (hasPending || !remote.linked() || reported == wish) {
        settleAt = 0;
        return;
    }
    if (immediately) {
        settleAt = 0;
        press(wish);
    } else if (settleAt == 0) {
        settleAt = millis() + SETTLE_MS;
    }
}

void X5Recorder::press(bool target) {
    logEvent("x5: press toward %s (reports %s)", target ? "recording" : "idle",
             reported ? "recording" : "idle");
    hasPending = true;
    pendingTarget = target;
    pendingSince = millis();
    repeated = false;
    wishUntil = millis() + WISH_MS;
    remote.press(insta::Button::shutter);
}

void X5Recorder::poll() {
    if (settleAt && passed(settleAt)) {
        settleAt = 0;
        reconcile(true);
    }
    if (!hasPending || millis() - pendingSince < CONFIRM_MS) return;

    if (!repeated && hasWish && wish == pendingTarget && reported != pendingTarget && remote.linked()) {
        // A stop tapped meanwhile already matches an X5 that never started;
        // only repeat while the wish still points where the press did.
        logEvent("x5: not confirmed after 8 s, pressing again");
        repeated = true;
        pendingSince = millis();
        wishUntil = millis() + WISH_MS;
        remote.press(insta::Button::shutter);
        return;
    }
    if (repeated) {
        logEvent("x5: still unconfirmed, giving up");
        hasWish = false;
    }
    hasPending = false;
    reconcile(true);
}
