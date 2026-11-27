//
// lever arm module - implementation
//
// - the spin change needs the gyro differentiated, which blows the noise up,
//   so the gyro is smoothed first (low-pass, LEVER_TAU_S) and the smoothed
//   one is differentiated
// - the spin x spin part uses the gyro as it is; it is squared, so its noise
//   stays tiny, and smoothing it would only make it lag
// - the peak is kept over one second windows, so the log task can pick up
//   one number a second without resetting anything here
//

#include "lever.h"
#include <math.h>
#include <stdbool.h>

// how hard the gyro is smoothed before differentiating, in seconds; 30 ms is
// about 5 Hz - a car's body moves slower than that, road buzz is faster
#define LEVER_TAU_S 0.03f

// a gap this long (a missed stretch of samples) restarts the smoothing,
// so the jump across it never reads as a spin change
#define LEVER_GAP_S 0.1f

#define LEVER_DEG_TO_RAD 0.017453293f
#define LEVER_G_MS2      9.80665f
#define LEVER_WINDOW_S   1.0f

static float r[3];
static float w_filt[3];     // smoothed gyro, rad/s
static bool  have_filt;
static float peak_now_g;    // biggest correction in the window running now
static float peak_last_g;   // the same over the last full window
static float window_s;

// out = a x b
static void cross(const float a[3], const float b[3], float out[3]) {
    out[0] = (a[1] * b[2]) - (a[2] * b[1]);
    out[1] = (a[2] * b[0]) - (a[0] * b[2]);
    out[2] = (a[0] * b[1]) - (a[1] * b[0]);
}

void lever_init(float rx_m, float ry_m, float rz_m) {
    r[0] = rx_m;
    r[1] = ry_m;
    r[2] = rz_m;
    for (int i = 0; i < 3; i++) {
        w_filt[i] = 0.0f;
    }
    have_filt = false;
    peak_now_g = 0.0f;
    peak_last_g = 0.0f;
    window_s = 0.0f;
}

void lever_correct(float accel_g[3], const float gyro_dps[3], float dt_s) {
    if (dt_s <= 0.0f) {
        return;
    }

    float w[3];
    float dw[3] = {0.0f, 0.0f, 0.0f};   // spin change, rad/s^2
    for (int i = 0; i < 3; i++) {
        w[i] = gyro_dps[i] * LEVER_DEG_TO_RAD;
    }

    // smooth, then the change of the smoothed rate; the first sample and
    // the one after a gap only start the filter
    if (!have_filt || (dt_s > LEVER_GAP_S)) {
        for (int i = 0; i < 3; i++) {
            w_filt[i] = w[i];
        }
        have_filt = true;
    } else {
        float k = dt_s / (LEVER_TAU_S + dt_s);
        for (int i = 0; i < 3; i++) {
            float prev = w_filt[i];
            w_filt[i] += k * (w[i] - w_filt[i]);
            dw[i] = (w_filt[i] - prev) / dt_s;
        }
    }

    // spin change x r, and spin x (spin x r); both in m/s^2
    float tang[3];
    float wr[3];
    float cent[3];
    cross(dw, r, tang);
    cross(w, r, wr);
    cross(w, wr, cent);

    float sum2 = 0.0f;
    for (int i = 0; i < 3; i++) {
        float c_g = (tang[i] + cent[i]) / LEVER_G_MS2;
        accel_g[i] -= c_g;
        sum2 += c_g * c_g;
    }

    float mag_g = sqrtf(sum2);
    if (mag_g > peak_now_g) {
        peak_now_g = mag_g;
    }
    window_s += dt_s;
    if (window_s >= LEVER_WINDOW_S) {
        peak_last_g = peak_now_g;
        peak_now_g = 0.0f;
        window_s = 0.0f;
    }
}

float lever_peak_g(void) {
    return peak_last_g;
}
