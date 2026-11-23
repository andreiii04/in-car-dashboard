//
// USB loader on request - implementation
//
// - the jump happens right after a reset, before HAL_Init, so clocks,
//   interrupts and peripherals are all at their reset state - the same state
//   the loader sees when BOOT0 starts it
// - the loader sits in system memory; remapping that to address 0 and
//   reading its first two words gives its stack and its entry point, so no
//   loader address is typed in by hand
// - a software reset also stops the IWDG, so the loader runs with no watchdog
//

#include "dfu_boot.h"
#include "stm32f4xx_hal.h"

// a value a cleared or random register won't hold by accident
#define DFU_MAGIC 0xDF00B007u

// file scope on purpose: the Debug build is -O0, so a local would live on
// the stack, and the stack moves under it when MSP is set below
static void (*loader_entry)(void);

void dfu_boot_check(void) {
    // the backup registers are readable straight after reset; only writing
    // needs the PWR clock and the write protection off
    if (RTC->BKP0R != DFU_MAGIC) {
        // after the loader hands over with :leave, address 0 can still be
        // the loader; point the vector table at our own flash either way
        SCB->VTOR = FLASH_BASE;
        return;
    }

    // clear it first, so the next reset starts the firmware again
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
    RTC->BKP0R = 0u;
    HAL_PWR_DisableBkUpAccess();

    // system memory at address 0, the way BOOT0 leaves it
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_SYSCFG_REMAPMEMORY_SYSTEMFLASH();
    SCB->VTOR = 0u;

    // word 0 is the loader's stack, word 1 its entry point
    loader_entry = (void (*)(void))(*(volatile uint32_t *)0x00000004u);
    __set_MSP(*(volatile uint32_t *)0x00000000u);
    loader_entry();

    for (;;) {
    }
}

void dfu_boot_request(void) {
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
    RTC->BKP0R = DFU_MAGIC;
    // the reset clears everything else, the watchdog included
    NVIC_SystemReset();
}
