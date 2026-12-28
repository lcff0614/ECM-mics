// Small ring buffer of USB audio events, printed on the console with 'e' / 'E'.
#pragma once
#include <stdbool.h>
#include <stdint.h>

enum {
    UEV_MOUNT = 1,
    UEV_UMOUNT,
    UEV_SUSPEND,
    UEV_RESUME,
    UEV_ALT,          // a = interface, b = alt setting
    UEV_CLK_GET,      // a = control selector, b = request (1 CUR, 2 RANGE)
    UEV_CLK_SET,      // a = accepted (1/0), v = rate
    UEV_FU_GET,       // a = entity, b = control selector, c = channel, v = request
    UEV_FU_SET,       // a = entity, b = control selector, c = channel, v = value (int16 / mute)
    UEV_REQ_STALL,    // a = entity, b = control selector, c = request: answered with STALL
    UEV_RATE_APPLY,   // v = new rate, a = time it took in ms (saturated at 255)
    UEV_FEEDBACK,     // a = alt, v = nominal rate used for feedback
    UEV_REBOOT,       // marker: board restarted after a watchdog / crash reset
};

typedef struct {
    uint32_t ms;
    uint8_t  type, a, b, c;
    int32_t  v;
} usb_evt_t;

#define USB_LOG_LEN 256u   // power of two

void     ulog_init(bool keep_previous);           // keep = log survived a watchdog reset
void     ulog(uint8_t type, uint8_t a, uint8_t b, uint8_t c, int32_t v);
uint32_t ulog_count(void);                       // total events since boot
bool     ulog_get(uint32_t seq, usb_evt_t *out); // false if overwritten or not yet written
