//
// GPS diagnostic log - implementation
//
// - FA_OPEN_APPEND puts the write position at the end of the file; a file
//   of length 0 is a new one and gets the header row first
// - f_close is what makes the lines safe: it writes the dirty sector, the FAT
//   and the directory entry, the same as f_sync and then lets go
// - a failed write only counts and drops - remounting is session_log's job,
//   and its next record write finds the same card error anyway
// - the append walks the file's cluster chain to reach the end, so it gets
//   slower as the file grows; ~1.3 MB a drive is nothing, but delete the file
//   now and then
//

#include "diag_log.h"
#include "diag_line.h"
#include "session_log.h"
#include "fatfs.h"
#include "stm32f4xx_hal.h"
#include <string.h>

#define DIAG_FILE_NAME "GPSDIAG.CSV"

// 10 s of lines at ~120 bytes each, with room for a slow flush
#define DIAG_BUF_LEN 2048u

static diag_stats_t stats;
static FIL diag_file;
static char buf[DIAG_BUF_LEN];
static uint32_t used;        // bytes in buf
static uint32_t pending;     // lines in buf

static void diag_drop(void) {
    stats.dropped += pending;
    used = 0;
    pending = 0;
}

static void diag_fail(FRESULT fr) {
    stats.fatfs_err = (uint8_t)fr;
    stats.errors++;
    diag_drop();
}

void diag_log_add(const char *line, size_t len) {
    if ((line == NULL) || (len == 0u)) {
        return;
    }
    if ((used + len) > DIAG_BUF_LEN) {
        stats.dropped++;
        return;
    }
    memcpy(&buf[used], line, len);
    used += (uint32_t)len;
    pending++;
}

void diag_log_flush(void) {
    FRESULT fr;
    UINT n;

    if (pending == 0u) {
        return;
    }
    // no card, nowhere to put them
    if (!session_log_ready()) {
        diag_drop();
        return;
    }

    uint32_t t0 = HAL_GetTick();
    fr = f_open(&diag_file, DIAG_FILE_NAME, FA_WRITE | FA_OPEN_APPEND);
    if (fr != FR_OK) {
        diag_fail(fr);
        return;
    }

    if (f_size(&diag_file) == 0u) {
        const char *head = diag_line_header();
        UINT head_len = (UINT)strlen(head);
        fr = f_write(&diag_file, head, head_len, &n);
        if ((fr == FR_OK) && (n != head_len)) {
            fr = FR_DISK_ERR;
        }
    }
    if (fr == FR_OK) {
        fr = f_write(&diag_file, buf, used, &n);
        if ((fr == FR_OK) && (n != used)) {
            fr = FR_DISK_ERR;
        }
    }
    // close even after a failed write, so the handle is never left open
    FRESULT fr_close = f_close(&diag_file);
    if (fr == FR_OK) {
        fr = fr_close;
    }
    if (fr != FR_OK) {
        diag_fail(fr);
        return;
    }

    stats.lines += pending;
    stats.flushes++;
    stats.last_ms = HAL_GetTick() - t0;
    if (stats.last_ms > stats.max_ms) {
        stats.max_ms = stats.last_ms;
    }
    used = 0;
    pending = 0;
}

void diag_log_get_stats(diag_stats_t *out) {
    if (out != NULL) {
        *out = stats;
    }
}
