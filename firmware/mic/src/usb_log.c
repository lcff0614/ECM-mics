#include <stdbool.h>
#include "usb_log.h"
#include "pico/stdlib.h"

#define ULOG_MAGIC 0x55534C47u
static usb_evt_t __uninitialized_ram(buf)[USB_LOG_LEN];   // kept across a watchdog reboot
static uint32_t  __uninitialized_ram(n_written);
static uint32_t  __uninitialized_ram(log_magic);

void ulog_init(bool keep_previous) {
    if (!keep_previous || log_magic != ULOG_MAGIC) {
        n_written = 0;
        log_magic = ULOG_MAGIC;
        return;
    }
    ulog(UEV_REBOOT, 0, 0, 0, 0);
}

void ulog(uint8_t type, uint8_t a, uint8_t b, uint8_t c, int32_t v) {
    usb_evt_t *e = &buf[n_written & (USB_LOG_LEN - 1)];
    e->ms = to_ms_since_boot(get_absolute_time());
    e->type = type; e->a = a; e->b = b; e->c = c; e->v = v;
    n_written++;
}

uint32_t ulog_count(void) { return n_written; }

bool ulog_get(uint32_t seq, usb_evt_t *out) {
    if (seq >= n_written || n_written - seq > USB_LOG_LEN) return false;
    *out = buf[seq & (USB_LOG_LEN - 1)];
    return true;
}
