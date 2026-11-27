//
// host test for the GPS diagnostic line
//
// - diag_line.c has no HAL and no FatFs, so it runs on the mac
// - what matters: every line has as many fields as the header, an unknown
//   time is an empty field, and the widest values ever possible still fit
//   in DIAG_LINE_MAX
// - not part of the firmware build, CMakeLists never sees this file
//

// how to run
//  cc -std=c11 -Wall -Wextra -I App/storage tests/test_diag_line.c
//  App/storage/diag_line.c -o /tmp/test_diag_line && /tmp/test_diag_line

#include <stdio.h>
#include <string.h>
#include "diag_line.h"

static int fails = 0;

static void check(const char *what, int ok) {
    printf("  %-46s %s\n", what, ok ? "ok" : "FAIL");
    if (!ok) {
        fails++;
    }
}

static int commas(const char *s) {
    int n = 0;
    for (; *s != '\0'; s++) {
        if (*s == ',') {
            n++;
        }
    }
    return n;
}

int main(void) {
    char line[DIAG_LINE_MAX];
    diag_row_t r;
    size_t n;

    printf("the header\n");
    const char *head = diag_line_header();
    check("starts with the session", strncmp(head, "session,", 8) == 0);
    check("ends in a newline", head[strlen(head) - 1u] == '\n');
    check("22 columns", commas(head) == 21);

    printf("an ordinary second in the city\n");
    memset(&r, 0, sizeof(r));
    r.session_n = 53;
    r.uptime_s = 3725;
    r.time_valid = true;
    r.year = 26;
    r.month = 11;
    r.day = 7;
    r.hour = 15;
    r.minute = 24;
    r.second = 56;
    r.fix_valid = true;
    r.fix_quality = 1;
    r.sats_used = 6;
    r.hdop = 2.6f;
    r.gps = DIAG_GPS_MARGINAL;
    r.rmc_kmh = 23.4f;
    r.trip_kmh = 23.4f;
    r.since_fix_s = 0.2f;
    r.distance_km = 87.125f;
    r.pitch_deg = -1.5f;
    r.roll_deg = 0.8f;
    r.gps_push_g = -0.12f;
    r.gps_alt_m = 84.3f;
    r.pressure_hpa = 1003.42f;
    r.alt_m = 81.7f;
    r.alt_gps = true;
    r.lever_g = 0.031f;
    n = diag_line_format(line, sizeof(line), &r);
    check("formatted", n > 0u);
    check("the exact text", strcmp(line,
          "53,3725,2026-11-07T15:24:56Z,1,1,6,2.60,marginal,23.4,23.4,0,0,0.2,"
          "87.125,-1.5,0.8,-0.120,84.3,1003.42,81.7,1,0.031\n") == 0);
    check("as many fields as the header", commas(line) == commas(head));
    check("length is what it returned", n == strlen(line));

    printf("no clock yet\n");
    r.time_valid = false;
    n = diag_line_format(line, sizeof(line), &r);
    check("an empty time field, not a made-up one", strstr(line, ",3725,,1,") != NULL);
    check("still as many fields", commas(line) == commas(head));

    printf("the widest a line can get\n");
    memset(&r, 0, sizeof(r));
    r.session_n = 4294967295u;
    r.uptime_s = 4294967295u;
    r.time_valid = true;
    r.year = 99;
    r.month = 99;
    r.day = 99;
    r.hour = 99;
    r.minute = 99;
    r.second = 99;
    r.fix_valid = true;
    r.fix_quality = 255;
    r.sats_used = 255;
    r.hdop = 1e9f;
    r.gps = DIAG_GPS_MARGINAL;
    r.rmc_kmh = 1e9f;
    r.trip_kmh = 1e9f;
    r.coasting = true;
    r.stopped = true;
    r.since_fix_s = 1e9f;
    r.distance_km = 1e9f;
    r.pitch_deg = -1e9f;
    r.roll_deg = -1e9f;
    r.gps_push_g = -1e9f;
    r.gps_alt_m = -1e9f;
    r.pressure_hpa = 1e9f;
    r.alt_m = -1e9f;
    r.alt_gps = true;
    r.lever_g = 1e9f;
    n = diag_line_format(line, sizeof(line), &r);
    printf("  widest line is %u bytes of %u\n", (unsigned)n, (unsigned)DIAG_LINE_MAX);
    check("fits in DIAG_LINE_MAX", (n > 0u) && (n < DIAG_LINE_MAX));
    check("wild values are clamped", strstr(line, ",99.99,") != NULL);

    printf("a buffer too small\n");
    check("returns 0 instead of a cut line", diag_line_format(line, 20u, &r) == 0u);

    printf("\n%s\n", fails ? "SOME CHECKS FAILED" : "all checks passed");
    return fails != 0;
}
