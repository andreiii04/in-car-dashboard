//
// GPS diagnostic log - public interface
//
// - GPSDIAG.CSV on the card, one file for every drive, lines from
//   diag_line. the log task adds one line a second and empties the buffer
//   onto the card every 10 s; nothing else touches it
// - opened, appended to and closed on every flush, like BSEC.BIN, so a
//   remount after a card error never finds a stale handle and FatFs never
//   has more than two files open (_FS_LOCK 2) - SESSIONS.JSON stays open
// - unlike the other two files this one grows while driving, ~1.4 KB every
//   10 s; a cut mid-write loses at most those 10 s
//

#ifndef DIAG_LOG_H
#define DIAG_LOG_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint32_t lines;         // lines on the card
    uint32_t dropped;       // lines thrown away - no card, a full buffer, a failed write
    uint32_t flushes;       // writes that went through
    uint32_t errors;        // writes that did not
    uint8_t  fatfs_err;     // the last FRESULT that was not FR_OK
    uint32_t last_ms;       // how long the last flush took, open to close
    uint32_t max_ms;
} diag_stats_t;

// one line, newline included, into the buffer; dropped if it is full
void diag_log_add(const char *line, size_t len);

// everything buffered onto the card; with no card it is thrown away
void diag_log_flush(void);

void diag_log_get_stats(diag_stats_t *out);

#endif // DIAG_LOG_H
