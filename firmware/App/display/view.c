//
// view module - implementation
//
// - two timers: how long it has been tilted and slow (to come up), and how
//   long it has been level or fast (to go back); each one restarts as soon as
//   the condition breaks, so a short bump or a short level patch changes
//   nothing
//

#include "view.h"
#include <math.h>
#include <stdbool.h>

static view_mode_t mode;
static view_t shown;     // what auto has decided, forced or not
static float enter_s;
static float leave_s;

void view_init(void) {
    mode = VIEW_AUTO;
    shown = VIEW_MAIN;
    enter_s = 0.0f;
    leave_s = 0.0f;
}

void view_set_mode(view_mode_t m) {
    if ((m == VIEW_AUTO) && (mode != VIEW_AUTO)) {
        // a clean start, so it does not jump to whatever it decided before
        shown = VIEW_MAIN;
        enter_s = 0.0f;
        leave_s = 0.0f;
    }
    mode = m;
}

view_mode_t view_get_mode(void) {
    return mode;
}

view_t view_update(float pitch_deg, float roll_deg, float speed_kmh, float dt_s) {
    // a stalled task must not count as seconds of anything
    if (!(dt_s > 0.0f)) {
        dt_s = 0.0f;
    } else if (dt_s > 1.0f) {
        dt_s = 1.0f;
    }

    bool tilted = (fabsf(pitch_deg) > VIEW_TILT_DEG) || (fabsf(roll_deg) > VIEW_TILT_DEG);
    bool slow = speed_kmh < VIEW_SLOW_KMH;

    if (shown == VIEW_MAIN) {
        enter_s = (tilted && slow) ? (enter_s + dt_s) : 0.0f;
        if (enter_s >= VIEW_ENTER_S) {
            shown = VIEW_OFFROAD;
            enter_s = 0.0f;
            leave_s = 0.0f;
        }
    } else {
        leave_s = (!tilted || !slow) ? (leave_s + dt_s) : 0.0f;
        if (leave_s >= VIEW_LEAVE_S) {
            shown = VIEW_MAIN;
            enter_s = 0.0f;
            leave_s = 0.0f;
        }
    }

    if (mode == VIEW_FORCE_MAIN) {
        return VIEW_MAIN;
    }
    if (mode == VIEW_FORCE_OFFROAD) {
        return VIEW_OFFROAD;
    }
    return shown;
}
