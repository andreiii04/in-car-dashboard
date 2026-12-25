//
// USB CDC serial console - implementation
//
// - syscalls.c calls __io_putchar once per character; that only appends here,
//   because one USB transfer per character would be slower than the printf
// - the buffer goes out on a newline, or when it fills up
// - two buffers, not one: the USB stack reads the buffer in the background
//   after CDC_Transmit_FS returns, so printf has to fill the other one
// - every send is gated on the port being open and bounded by a timeout, or a
//   board with no terminal attached would sit here forever
//

#include "usb_serial.h"

#include "stm32f4xx_hal.h"
#include "usbd_cdc_if.h"
#include "usbd_def.h"
#include <stdio.h>
#include <string.h>

// the device handle usb_device.c defines; it is not declared in usb_device.h
extern USBD_HandleTypeDef hUsbDeviceFS;

// one debug line, comfortably
#define USB_SERIAL_BUF_SIZE 128

// give up on a stalled transfer instead of blocking the firmware
#define USB_SERIAL_TX_TIMEOUT_MS 10

static uint8_t buf[2][USB_SERIAL_BUF_SIZE];
static uint8_t active; // the buffer printf is filling right now
static uint16_t used;
static uint32_t drops;

// typed input: one short line, checked on Enter
#define USB_SERIAL_RX_MAX 8u   // longer than any command; the rest is ignored
static char rx_line[USB_SERIAL_RX_MAX];
static uint8_t rx_len;
static volatile bool dfu_requested;   // set in the USB interrupt, read by the con task
static volatile uint8_t view_request; // s1 / s2 / auto, set there, taken by the disp task

void usb_serial_init(void) {
    active = 0;
    used = 0;
    drops = 0;

    // newlib keeps printf output in a buffer of its own otherwise, and a
    // debug line that arrives a kilobyte later is no use
    setvbuf(stdout, NULL, _IONBF, 0);
}

bool usb_serial_ready(void) {
    // CDC_Transmit_FS dereferences pClassData with no NULL check, and that
    // pointer is only set once the host configures the device
    return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED;
}

void usb_serial_flush(void) {
    if (used == 0u) {
        return;
    }

    if (!usb_serial_ready()) {
        drops += used; // nothing listening, drop the line
        used = 0u;
        return;
    }

    uint8_t res;
    uint32_t start = HAL_GetTick();

    // BUSY means the previous transfer has not finished; it never will if the
    // terminal is closed, so stop trying once the timeout is up
    for (;;) {
        res = CDC_Transmit_FS(buf[active], used);
        if (res != USBD_BUSY) {
            break;
        }
        if ((HAL_GetTick() - start) >= USB_SERIAL_TX_TIMEOUT_MS) {
            drops += used;
            used = 0u;
            return; // nothing was handed over, keep the same buffer
        }
    }

    if (res != USBD_OK) {
        drops += used;
        used = 0u;
        return;
    }

    // the stack is reading buf[active] in the background now, so move printf
    // to the other one and leave this one alone until it is done
    active ^= 1u;
    used = 0u;
}

uint32_t usb_serial_drops(void) { return drops; }

// put one byte in the buffer, flushing first if it is full
static void append(uint8_t c) {
    if (used >= USB_SERIAL_BUF_SIZE) {
        usb_serial_flush();
    }
    if (used < USB_SERIAL_BUF_SIZE) {
        buf[active][used++] = c;
    } else {
        drops++;
    }
}

// syscalls.c calls this once per character coming out of printf
int __io_putchar(int ch) {
    // screen leaves the cursor in place on a bare newline, so lines would
    // stair-step across the terminal; send the carriage return with it
    if (ch == '\n') {
        append((uint8_t)'\r');
    }
    append((uint8_t)ch);

    if (ch == '\n') {
        usb_serial_flush();
    }
    return ch;
}

// runs in the USB interrupt: collect one line, look at it on Enter, nothing
// else - no printf, no kernel calls
void usb_serial_rx(const uint8_t *data, uint32_t len) {
    for (uint32_t i = 0; i < len; i++) {
        char c = (char)data[i];
        if ((c == '\r') || (c == '\n')) {
            if ((rx_len == 3u) && (memcmp(rx_line, "dfu", 3) == 0)) {
                dfu_requested = true;
            } else if ((rx_len == 2u) && (memcmp(rx_line, "s1", 2) == 0)) {
                view_request = (uint8_t)USB_SERIAL_VIEW_MAIN;
            } else if ((rx_len == 2u) && (memcmp(rx_line, "s2", 2) == 0)) {
                view_request = (uint8_t)USB_SERIAL_VIEW_OFFROAD;
            } else if ((rx_len == 4u) && (memcmp(rx_line, "auto", 4) == 0)) {
                view_request = (uint8_t)USB_SERIAL_VIEW_AUTO;
            }
            rx_len = 0;
        } else if (rx_len < USB_SERIAL_RX_MAX) {
            rx_line[rx_len] = c;
            rx_len++;
        }
    }
}

bool usb_serial_dfu_requested(void) {
    return dfu_requested;
}

// read, then clear; a word typed in the few cycles between the two is lost,
// which is fine for something typed by hand
usb_serial_view_t usb_serial_take_view(void) {
    uint8_t v = view_request;
    if (v != (uint8_t)USB_SERIAL_VIEW_NONE) {
        view_request = (uint8_t)USB_SERIAL_VIEW_NONE;
    }
    return (usb_serial_view_t)v;
}
