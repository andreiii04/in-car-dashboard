//
// GPS diagnostic line - implementation
//
// - plain CSV, a comma between fields and nothing quoted, so any spreadsheet
//   or a few lines of python read it straight off the card
// - every number is clamped to a range first, so the longest possible line
//   is known and DIAG_LINE_MAX can't be overrun by a wild value
// - an unknown time is an empty field, not a made-up one
//

#include "diag_line.h"
#include <stdio.h>

// keep a number inside a range, so its printed width is known
static float clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static const char *gps_word(diag_gps_t g) {
    switch (g) {
    case DIAG_GPS_POOR:     return "poor";
    case DIAG_GPS_MARGINAL: return "marginal";
    case DIAG_GPS_GOOD:     return "good";
    default:                return "none";
    }
}

const char *diag_line_header(void) {
    return "session,uptime_s,utc,fix,quality,sats,hdop,gps,rmc_kmh,trip_kmh,"
           "coasting,stopped,since_fix_s,distance_km,pitch_deg,roll_deg,gps_push_g,"
           "gps_alt_m,pressure_hpa,alt_m,alt_gps,lever_g\n";
}

size_t diag_line_format(char *buf, size_t size, const diag_row_t *r) {
    char utc[24];

    if ((buf == NULL) || (r == NULL) || (size == 0u)) {
        return 0;
    }
    utc[0] = '\0';
    if (r->time_valid) {
        snprintf(utc, sizeof(utc), "20%02u-%02u-%02uT%02u:%02u:%02uZ",
                 (unsigned)(r->year % 100u), (unsigned)(r->month % 100u),
                 (unsigned)(r->day % 100u), (unsigned)(r->hour % 100u),
                 (unsigned)(r->minute % 100u), (unsigned)(r->second % 100u));
    }

    int n = snprintf(buf, size,
                     "%lu,%lu,%s,%u,%u,%u,%.2f,%s,%.1f,%.1f,%u,%u,%.1f,%.3f,%.1f,%.1f,%.3f,"
                     "%.1f,%.2f,%.1f,%u,%.3f\n",
                     (unsigned long)r->session_n, (unsigned long)r->uptime_s, utc,
                     r->fix_valid ? 1u : 0u, (unsigned)r->fix_quality,
                     (unsigned)r->sats_used,
                     (double)clampf(r->hdop, 0.0f, 99.99f), gps_word(r->gps),
                     (double)clampf(r->rmc_kmh, 0.0f, 999.9f),
                     (double)clampf(r->trip_kmh, 0.0f, 999.9f),
                     r->coasting ? 1u : 0u, r->stopped ? 1u : 0u,
                     (double)clampf(r->since_fix_s, 0.0f, 99999.9f),
                     (double)clampf(r->distance_km, 0.0f, 9999.999f),
                     (double)clampf(r->pitch_deg, -180.0f, 180.0f),
                     (double)clampf(r->roll_deg, -180.0f, 180.0f),
                     (double)clampf(r->gps_push_g, -9.999f, 9.999f),
                     (double)clampf(r->gps_alt_m, -9999.9f, 99999.9f),
                     (double)clampf(r->pressure_hpa, 0.0f, 9999.99f),
                     (double)clampf(r->alt_m, -9999.9f, 99999.9f),
                     r->alt_gps ? 1u : 0u,
                     (double)clampf(r->lever_g, 0.0f, 9.999f));
    if ((n < 0) || ((size_t)n >= size)) {
        return 0;
    }
    return (size_t)n;
}
