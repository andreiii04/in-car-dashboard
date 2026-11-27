//
// GPS diagnostic line - public interface
//
// - one CSV line per second for GPSDIAG.CSV: what the module said, what the
//   gate made of it, and what trip did with the speed - so a drive can be
//   replayed on the mac and the gate, the floor and the coast tuned on it
// - one file for every drive, the session number in the first column; the
//   header row goes in only when the file is new
// - no HAL, no FatFs and no module types in here, so it runs on the mac like
//   session_record; diag_log does the card side
//

#ifndef DIAG_LINE_H
#define DIAG_LINE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// longest line diag_line_format can make, terminator included; the widest
// case is measured in tests/test_diag_line.c
#define DIAG_LINE_MAX 192u

// what the gate said about the fix, same order as trip_gps_t
typedef enum {
    DIAG_GPS_NONE = 0,
    DIAG_GPS_POOR,
    DIAG_GPS_MARGINAL,
    DIAG_GPS_GOOD,
} diag_gps_t;

typedef struct {
    uint32_t   session_n;       // 0 while no card is mounted
    uint32_t   uptime_s;        // since power-on

    // the module's clock, UTC
    bool       time_valid;
    uint8_t    year, month, day, hour, minute, second;

    // the fix as the module sent it
    bool       fix_valid;       // RMC status A
    uint8_t    fix_quality;     // GGA: 0 none, 1 GPS, 2 SBAS, 6 guessed
    uint8_t    sats_used;
    float      hdop;            // 0 = the field was empty
    diag_gps_t gps;             // what the gate made of it
    float      rmc_kmh;         // RMC speed, raw

    // what trip did with it
    float      trip_kmh;        // the speed it used - floored, or coasted
    bool       coasting;
    bool       stopped;
    float      since_fix_s;     // since the last fix the gate let through
    float      distance_km;

    // the attitude, to line the pitch and roll peaks up with stops and bends
    float      pitch_deg;
    float      roll_deg;
    float      gps_push_g;      // forward push from the GPS speed, what the filter gets

    // the altitude, to replay the elevation filter on the mac
    float      gps_alt_m;       // GGA height, raw
    float      pressure_hpa;    // the last pressure elevation got
    float      alt_m;           // elevation's combined figure, what the panel shows
    bool       alt_gps;         // that figure leaned on the GPS height last time

    float      lever_g;         // biggest lever arm correction over the last second
} diag_row_t;

// the header row, newline included
const char *diag_line_header(void);

// one row into buf as a CSV line ending in a newline; returns its length,
// 0 if it did not fit in size
size_t diag_line_format(char *buf, size_t size, const diag_row_t *r);

#endif // DIAG_LINE_H
