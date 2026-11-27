//
// host test for the lever arm module
//
// - lever.c has no HAL in it, so it runs on the mac like the others
// - what the sensor feels is not worked out with the cross products lever.c
//   uses: the sensor's position is turned in the world frame, differentiated
//   twice numerically, and turned back into car axes - plain kinematics
// - not part of the firmware build, CMakeLists never sees this file
//

// how to run
//  cc -std=c11 -Wall -Wextra -I App/fusion tests/test_lever.c
//  App/fusion/lever.c -lm -o /tmp/test_lever && /tmp/test_lever

#include <math.h>
#include <stdio.h>
#include "lever.h"

static int fails = 0;

static void check(const char *what, int ok) {
    printf("  %-46s %s\n", what, ok ? "ok" : "FAIL");
    if (!ok) {
        fails++;
    }
}

#define PI    3.14159265358979
#define G_MS2 9.80665
#define DT_S  (1.0 / 105.0)   // the LSM6DSO's sample rate
#define RX    0.7             // a dash position, in front of and above the cog
#define RZ    0.5

// how the car turns: about a fixed axis u, by theta(t) in rad
typedef double (*angle_fn)(double t);

// turn v about unit axis u by angle a (Rodrigues)
static void turn(const double u[3], double a, const double v[3], double out[3]) {
    double c = cos(a);
    double s = sin(a);
    double d = (u[0] * v[0]) + (u[1] * v[1]) + (u[2] * v[2]);
    double x[3] = {(u[1] * v[2]) - (u[2] * v[1]), (u[2] * v[0]) - (u[0] * v[2]),
                   (u[0] * v[1]) - (u[1] * v[0])};
    for (int i = 0; i < 3; i++) {
        out[i] = (v[i] * c) + (x[i] * s) + (u[i] * d * (1.0 - c));
    }
}

// what an accelerometer at r feels at time t, car axes, in g - the cog itself
// stays still, so this is the lever arm part alone
static void sensor_feels(const double u[3], angle_fn th, const double r[3], double t,
                         float out_g[3]) {
    const double h = 1e-4;
    double pm[3], p0[3], pp[3], a_world[3], a_car[3];
    turn(u, th(t - h), r, pm);
    turn(u, th(t), r, p0);
    turn(u, th(t + h), r, pp);
    for (int i = 0; i < 3; i++) {
        a_world[i] = (pp[i] - (2.0 * p0[i]) + pm[i]) / (h * h);
    }
    turn(u, -th(t), a_world, a_car);
    for (int i = 0; i < 3; i++) {
        out_g[i] = (float)(a_car[i] / G_MS2);
    }
}

// the gyro: turning about a fixed axis, the rate is theta' along u
static void gyro_reads(const double u[3], angle_fn th, double t, float out_dps[3]) {
    const double h = 1e-5;
    double rate = (th(t + h) - th(t - h)) / (2.0 * h);
    for (int i = 0; i < 3; i++) {
        out_dps[i] = (float)(rate * u[i] * 180.0 / PI);
    }
}

static double yaw_steady(double t) { return (30.0 * PI / 180.0) * t; }          // 30 dps
static double yaw_ramp(double t) { return 0.5 * (100.0 * PI / 180.0) * t * t; } // 100 dps/s
static double pitch_wobble(double t) { return (3.0 * PI / 180.0) * sin(2.0 * PI * t); } // 3 deg, 1 Hz

static float vlen(const float v[3]) {
    return sqrtf((v[0] * v[0]) + (v[1] * v[1]) + (v[2] * v[2]));
}

// run one motion for a while, return the worst raw and corrected magnitude
// seen after `settle_s`
static void run(const double u[3], angle_fn th, const double r[3], double secs, double settle_s,
                float *raw_max, float *left_max) {
    *raw_max = 0.0f;
    *left_max = 0.0f;
    lever_init((float)r[0], (float)r[1], (float)r[2]);
    for (double t = 0.0; t < secs; t += DT_S) {
        float a[3], g[3];
        sensor_feels(u, th, r, t, a);
        gyro_reads(u, th, t, g);
        float raw = vlen(a);
        lever_correct(a, g, (float)DT_S);
        if (t >= settle_s) {
            if (raw > *raw_max) {
                *raw_max = raw;
            }
            if (vlen(a) > *left_max) {
                *left_max = vlen(a);
            }
        }
    }
}

int main(void) {
    const double up[3] = {0.0, 0.0, 1.0};
    const double left[3] = {0.0, 1.0, 0.0};
    const double r[3] = {RX, 0.0, RZ};
    const double r0[3] = {0.0, 0.0, 0.0};
    float raw, left_g;

    printf("a steady turn: the pull towards the centre\n");
    run(up, yaw_steady, r, 2.0, 0.5, &raw, &left_g);
    printf("    raw %.4f g, left %.4f g\n", raw, left_g);
    check("the sensor feels it (~0.02 g at 30 dps)", fabsf(raw - 0.0196f) < 0.001f);
    check("and it is taken off", left_g < 0.001f);
    check("the peak over a second shows it", fabsf(lever_peak_g() - 0.0196f) < 0.001f);

    printf("turning in: the rate building up\n");
    run(up, yaw_ramp, r, 1.0, 0.3, &raw, &left_g);
    printf("    raw %.4f g, left %.4f g\n", raw, left_g);
    check("the sensor feels it (0.12 g sideways + the pull)", raw > 0.12f);
    check("and it is taken off", left_g < 0.005f);

    printf("pitching over bumps, 3 deg at 1 Hz\n");
    run(left, pitch_wobble, r, 4.0, 1.0, &raw, &left_g);
    printf("    raw %.4f g, left %.4f g\n", raw, left_g);
    check("the sensor feels it (~0.18 g)", raw > 0.15f);
    check("most of it is taken off (the smoothing lags)", left_g < (0.25f * raw));

    printf("no offset, no change\n");
    run(up, yaw_ramp, r0, 1.0, 0.0, &raw, &left_g);
    check("r of zero leaves the sample alone", (raw < 1e-6f) && (left_g < 1e-6f));

    printf("a gap in the samples\n");
    lever_init((float)RX, 0.0f, (float)RZ);
    {
        float a[3] = {0.0f, 0.0f, 1.0f};
        float g[3] = {0.0f, 0.0f, 0.0f};
        lever_correct(a, g, (float)DT_S);
        g[2] = 30.0f;                       // the rate jumped across a 200 ms gap
        a[0] = 0.0f;
        a[1] = 0.0f;
        a[2] = 1.0f;
        lever_correct(a, g, 0.2f);
        check("the jump is not read as a spin change", fabsf(a[1]) < 0.001f);
    }

    printf("\n%s\n", fails ? "SOME CHECKS FAILED" : "all checks passed");
    return fails != 0;
}
