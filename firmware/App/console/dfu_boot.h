//
// USB loader on request - public interface
//
// - type dfu and Enter in the console: the board restarts into ST's own
//   USB loader in ROM, the same one BOOT0 starts, and dfu-util flashes it
//   over USB-C with the case closed
// - the request crosses the restart in an RTC backup register; VBAT is on
//   +3.3V on this board, so a power cut wipes it, and it is cleared
//   before the jump anyway
//

#ifndef DFU_BOOT_H
#define DFU_BOOT_H

// first thing in main, before HAL_Init: jumps to the loader if a request
// is waiting, otherwise returns and the firmware starts as usual
void dfu_boot_check(void);

// store the request and restart; never returns
void dfu_boot_request(void);

#endif // DFU_BOOT_H
