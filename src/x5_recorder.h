#pragma once
// Keeps the X5 recording (or not) as asked, although its remote only has a
// toggling shutter. Ported from RemoteGPS's view model, where each rule came
// from a field log:
// - The X5 takes 3-5 s to confirm a press, and a second press in that window
//   undoes the first, so after a press it is "pending" until it reports the
//   target state. A request made meanwhile is kept, not dropped.
// - The wanted state is held for 20 s after each press; if the camera then
//   settles in the wrong state for 3 s (a lost press, a late confirmation
//   undone by the repeat) it is pressed again. 3 s, because right after a
//   start or a link the X5 can send one stale idle screen.
// - No confirmation within 8 s: press once more; still nothing: give up
//   rather than toggle blind.
#include <Arduino.h>
#include "insta_remote.h"

class X5Recorder {
public:
    explicit X5Recorder(InstaRemote& remote) : remote(remote) {}

    // Ask for a state; presses at once when needed and not pending.
    void request(bool recording);

    // The state a button should toggle from: the wish while it is being
    // worked towards, else what the camera reports.
    bool effectiveRecording() const;

    // Feed every report of the camera's state (from its CE81 status).
    void cameraReports(bool recording);

    // Call from loop().
    void poll();

    // The link dropped: forget wishes and pending presses.
    void reset();

    bool pending() const { return hasPending; }

private:
    void reconcile(bool immediately);
    void press(bool target);

    InstaRemote& remote;
    bool reported = false;          // what the camera last said

    bool hasWish = false;
    bool wish = false;
    uint32_t wishUntil = 0;

    bool hasPending = false;
    bool pendingTarget = false;
    uint32_t pendingSince = 0;
    bool repeated = false;

    uint32_t settleAt = 0;          // 0 = no settle check scheduled
};
