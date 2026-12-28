#include <stdbool.h>
#include "usb_log.h"
#include "pico/stdlib.h"

static usb_evt_t buf[USB_LOG_LEN];
static uint32_t n_written;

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
