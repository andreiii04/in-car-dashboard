//
// host test for view.c - which screen is up, from the angles and the speed
//
// - time is stepped by hand at the disp task's 50 ms, so every switch can be
//   counted to the frame
// - expected times come from the plan (2 s in, 5 s out, 12 deg, 35 km/h),
//   not from the code's own constants; a switch may land one frame late,
//   because 40 x 0.05 adds up to a hair under 2.0 in float
//

// how to run
//  cc -std=c11 -Wall -Wextra -I App/display tests/test_view.c App/display/view.c -lm
//  -o /tmp/test_view && /tmp/test_view

#include <stdio.h>
#include "view.h"

static int fails = 0;

static void check(const char *what, int ok) {
    printf("  %-52s %s\n", what, ok ? "ok" : "FAIL");
    if (!ok) {
        fails++;
    }
}

#define FRAME_S 0.05f

// run n frames with the same inputs; returns the screen after the last one,
// and the frame the screen first changed on (0 = never)
static view_t run(int n, float pitch, float roll, float kmh, int *changed_at) {
    view_t first = view_update(pitch, roll, kmh, FRAME_S);
    view_t v = first;
    *changed_at = 0;
    for (int i = 2; i <= n; i++) {
        view_t nv = view_update(pitch, roll, kmh, FRAME_S);
        if ((nv != v) && (*changed_at == 0)) {
            *changed_at = i;
        }
        v = nv;
    }
    return v;
}

int main(void) {
    int at;

    printf("view\n");

    view_init();
    check("starts on the drive view", run(1, 0.0f, 0.0f, 0.0f, &at) == VIEW_MAIN);

    // 15 deg nose up at walking pace: off-road after 2 s = 40 frames
    view_init();
    check("climb 15 deg at 8 km/h -> off-road", run(60, 15.0f, 0.0f, 8.0f, &at) == VIEW_OFFROAD);
    check("  after 2 s (frame 40, or 41)", (at == 40) || (at == 41));

    // roll alone does it too, either side
    view_init();
    check("roll -14 deg (left low) at 20 km/h -> off-road",
          run(60, 0.0f, -14.0f, 20.0f, &at) == VIEW_OFFROAD);

    // just under the angle, or at the speed limit: never
    view_init();
    check("11.9 deg for 10 s stays on the drive view",
          run(200, 11.9f, 11.9f, 5.0f, &at) == VIEW_MAIN);
    view_init();
    check("20 deg at 35 km/h stays on the drive view",
          run(200, 20.0f, 0.0f, 35.0f, &at) == VIEW_MAIN);

    // a bump: 1.5 s tilted, then level, then tilted again - the timer restarts
    view_init();
    run(30, 15.0f, 0.0f, 10.0f, &at);
    run(1, 0.0f, 0.0f, 10.0f, &at);
    check("1.5 s + level + 1.5 s is not 2 s", run(30, 15.0f, 0.0f, 10.0f, &at) == VIEW_MAIN);

    // no fix reads as 0 km/h, which is slow
    view_init();
    check("no fix (speed 0) counts as slow", run(41, 0.0f, 20.0f, 0.0f, &at) == VIEW_OFFROAD);

    // back: 5 s level = 100 frames
    check("level again -> drive view", run(120, 2.0f, 1.0f, 5.0f, &at) == VIEW_MAIN);
    check("  after 5 s (frame 100, or 101)", (at == 100) || (at == 101));

    // or 5 s of driving fast, still tilted (a steep road)
    view_init();
    run(41, 15.0f, 0.0f, 10.0f, &at);
    check("tilted but 50 km/h for 5 s -> drive view",
          run(120, 15.0f, 0.0f, 50.0f, &at) == VIEW_MAIN);
    check("  after 5 s (frame 100, or 101)", (at == 100) || (at == 101));

    // a short level patch on the trail does not drop it
    view_init();
    run(41, 15.0f, 0.0f, 10.0f, &at);
    run(80, 0.0f, 0.0f, 10.0f, &at);    // 4 s level
    check("4 s level then tilted again stays off-road",
          run(100, 15.0f, 0.0f, 10.0f, &at) == VIEW_OFFROAD);

    // the console wins over the angles, auto starts again from the drive view
    view_init();
    view_set_mode(VIEW_FORCE_OFFROAD);
    check("s2 on level ground -> off-road", run(1, 0.0f, 0.0f, 80.0f, &at) == VIEW_OFFROAD);
    view_set_mode(VIEW_FORCE_MAIN);
    check("s1 on a 30 deg slope -> drive view", run(100, 30.0f, 0.0f, 5.0f, &at) == VIEW_MAIN);
    view_set_mode(VIEW_AUTO);
    check("auto: starts from the drive view", view_update(30.0f, 0.0f, 5.0f, FRAME_S) == VIEW_MAIN);
    check("  and switches 2 s later", run(40, 30.0f, 0.0f, 5.0f, &at) == VIEW_OFFROAD);
    check("get_mode reads back auto", view_get_mode() == VIEW_AUTO);

    // a stalled task: a 30 s gap counts as at most 1 s, a negative one as 0
    view_init();
    check("one 30 s gap is not 2 s tilted",
          view_update(20.0f, 0.0f, 5.0f, 30.0f) == VIEW_MAIN);
    view_update(20.0f, 0.0f, 5.0f, -5.0f);
    check("  a second one makes 2 s", view_update(20.0f, 0.0f, 5.0f, 30.0f) == VIEW_OFFROAD);

    printf("%s - %d failed\n", fails ? "FAILED" : "all passed", fails);
    return fails ? 1 : 0;
}
