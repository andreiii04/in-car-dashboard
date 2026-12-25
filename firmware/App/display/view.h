//
// view module - public interface
//
// - decides which screen is up: the drive view (screen 1) or the off-road
//   view (screen 2, pitch and roll)
// - off-road comes up when pitch or roll stays past VIEW_TILT_DEG for
//   VIEW_ENTER_S while slower than VIEW_SLOW_KMH; it goes back after
//   VIEW_LEAVE_S of being level again, or of driving faster than that
// - no fix means a speed of 0, which counts as slow - off-road is where the
//   sky is worst
// - the console can force either screen (s1, s2) or hand back to the angles
//   (auto); power-up is auto
// - no HAL, no clock: time arrives as dt on every call, host-tested in
//   tests/test_view.c
//

#ifndef VIEW_H
#define VIEW_H

#define VIEW_TILT_DEG 12.0f   // pitch or roll past this, either way
#define VIEW_SLOW_KMH 35.0f   // only below this speed
#define VIEW_ENTER_S  2.0f    // tilted and slow this long before it switches
#define VIEW_LEAVE_S  5.0f    // level (or fast) this long before it goes back

typedef enum {
    VIEW_MAIN = 0,
    VIEW_OFFROAD,
} view_t;

typedef enum {
    VIEW_AUTO = 0,        // from the angles and the speed
    VIEW_FORCE_MAIN,
    VIEW_FORCE_OFFROAD,
} view_mode_t;

// back to auto and the drive view
void view_init(void);

// auto, or one of the two screens whatever the angles say; going back to
// auto starts again from the drive view
void view_set_mode(view_mode_t mode);
view_mode_t view_get_mode(void);

// pitch and roll in degrees, the speed in km/h, dt in seconds since the last
// call; returns the screen that should be up now
view_t view_update(float pitch_deg, float roll_deg, float speed_kmh, float dt_s);

#endif // VIEW_H
