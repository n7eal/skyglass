#pragma once
// Wake-only touch (ported from capsule-radar PR #95): while the screen is dimmed or off, a
// touch only wakes it. A tap or swipe meant to wake the radar can't also open a card,
// change the screen or zoom. The swallowed press still counts as activity (that is what
// wakes the screen), and it stays swallowed up to its lift even once the screen is bright.
#include <lvgl.h>

namespace touch_wake {

inline bool &enabled() { static bool on = false; return on; }

// Call on every touch read with whether a finger is down. True: report "released" to LVGL.
inline bool swallow(bool touching) {
    static bool held = false;            // a press that began while wake-only was on
    if (!touching) { held = false; return false; }
    if (!held && !enabled()) return false;
    held = true;
    lv_disp_trig_activity(nullptr);      // the touch still wakes the screen
    return true;
}

}  // namespace touch_wake
