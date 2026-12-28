#include <string.h>
#include "crash.h"
#include "audio_io.h"
#include "pico/stdlib.h"
#include "pico/platform.h"
#include "hardware/watchdog.h"
#include "hardware/irq.h"
#include "hardware/structs/m33.h"

#define CRASH_MAGIC 0xC7A5E0F1u
enum { KIND_NONE = 0, KIND_HARDFAULT = 1, KIND_STALL = 2 };

typedef struct {
    uint32_t magic;
    uint32_t kind;
    uint32_t core;
    uint32_t pc, lr, psr, sp;
    uint32_t cfsr, hfsr, mmfar, bfar;
    uint32_t stage;
    uint32_t stall_ms;
    uint32_t usb_irq_per_s;
    uint32_t core1_alive;
    uint32_t uptime_ms;
} crash_rec_t;

static crash_rec_t __uninitialized_ram(s_rec);   // survives a watchdog / fault reboot
static crash_rec_t s_prev;
static bool s_have_prev;

volatile uint32_t g_stage;
static volatile uint32_t s_heartbeat_ms;
static volatile uint32_t s_usb_irqs;
static uint32_t s_usb_irq_rate, s_irq_last, s_irq_win;
static uint32_t s_seq_last, s_seq_win;
static bool s_core1_alive = true;
static bool s_wd_on;

static const char *stage_names[ST_COUNT] = {
    "boot", "tud_task (TinyUSB)", "USB audio pump", "rate switch: wait core1 pause",
    "rate switch: ADC off", "rate switch: I2S restart", "rate switch: settle", "rate switch: ADC on",
    "rate switch: wait core1 resume", "apply host volume", "levels", "buttons/LED", "console",
    "console print", "flash save", "USB cb: stream start/stop", "USB cb: playback flush",
    "USB cb: clock/volume request", "capture DSP", "web config",
};

const char *crash_stage_name(uint32_t st) { return st < ST_COUNT ? stage_names[st] : "?"; }

static void usb_irq_counter(void) { s_usb_irqs++; }

void crash_init(void) {
    s_have_prev = false;
    if (watchdog_caused_reboot() && s_rec.magic == CRASH_MAGIC && s_rec.kind != KIND_NONE) {
        s_prev = s_rec;
        s_have_prev = true;
    }
    memset(&s_rec, 0, sizeof s_rec);
}

void crash_start_watchdog(void) {
    irq_add_shared_handler(USBCTRL_IRQ, usb_irq_counter, PICO_SHARED_IRQ_HANDLER_LOWEST_ORDER_PRIORITY);
    s_heartbeat_ms = to_ms_since_boot(get_absolute_time());
    watchdog_enable(3000, true);
    s_wd_on = true;
}

void crash_heartbeat(void) {
    s_heartbeat_ms = to_ms_since_boot(get_absolute_time());
    if (s_wd_on) watchdog_update();
}

void crash_tick_1ms(void) {
    uint32_t now = to_ms_since_boot(get_absolute_time());
    if (now - s_irq_win >= 100) {                 // 100 ms windows
        s_usb_irq_rate = (s_usb_irqs - s_irq_last) * 10u;
        s_irq_last = s_usb_irqs;
        uint32_t seq = g_astat.seq;
        s_core1_alive = (seq != s_seq_last);
        s_seq_last = seq;
        s_irq_win = now;
        (void)s_seq_win;
    }
    uint32_t stalled = now - s_heartbeat_ms;
    if (s_wd_on && stalled > 1500 && s_rec.kind == KIND_NONE) {
        s_rec.kind = KIND_STALL;
        s_rec.core = 0;
        s_rec.stage = g_stage;
        s_rec.stall_ms = stalled;
        s_rec.usb_irq_per_s = s_usb_irq_rate;
        s_rec.core1_alive = s_core1_alive;
        s_rec.uptime_ms = now;
        s_rec.magic = CRASH_MAGIC;                // watchdog fires ~1.5 s later
    }
}

bool crash_have_report(void) { return s_have_prev; }

void crash_print(void (*out)(const char *fmt, ...)) {
    if (!s_have_prev) { out("no crash / hang recorded before this boot\r\n"); return; }
    const crash_rec_t *r = &s_prev;
    out("\r\n*** previous run ended by the watchdog after %lu.%03lu s ***\r\n",
        (unsigned long)(r->uptime_ms / 1000), (unsigned long)(r->uptime_ms % 1000));
    if (r->kind == KIND_HARDFAULT) {
        out("HardFault on core %lu: PC=%08lX LR=%08lX xPSR=%08lX SP=%08lX\r\n", (unsigned long)r->core,
            (unsigned long)r->pc, (unsigned long)r->lr, (unsigned long)r->psr, (unsigned long)r->sp);
        out("CFSR=%08lX HFSR=%08lX MMFAR=%08lX BFAR=%08lX\r\n", (unsigned long)r->cfsr,
            (unsigned long)r->hfsr, (unsigned long)r->mmfar, (unsigned long)r->bfar);
        out("main loop stage at the time: %s\r\n", crash_stage_name(r->stage));
    } else {
        out("main loop stopped for > %lu ms in: %s\r\n", (unsigned long)r->stall_ms, crash_stage_name(r->stage));
        out("USB interrupts at that moment: %lu per second; audio core %s\r\n",
            (unsigned long)r->usb_irq_per_s, r->core1_alive ? "still running" : "STOPPED");
    }
    out("(the USB event log from before the reset is kept: press E)\r\n");
}

/* ---------------- HardFault capture ---------------- */
void __attribute__((used)) crash_hardfault_c(uint32_t *frame) {
    s_rec.kind = KIND_HARDFAULT;
    s_rec.core = get_core_num();
    s_rec.pc = frame[6];
    s_rec.lr = frame[5];
    s_rec.psr = frame[7];
    s_rec.sp = (uint32_t)frame;
    s_rec.cfsr = m33_hw->cfsr;
    s_rec.hfsr = m33_hw->hfsr;
    s_rec.mmfar = m33_hw->mmfar;
    s_rec.bfar = m33_hw->bfar;
    s_rec.stage = g_stage;
    s_rec.uptime_ms = to_ms_since_boot(get_absolute_time());
    s_rec.magic = CRASH_MAGIC;
    watchdog_reboot(0, 0, 10);
    for (;;) tight_loop_contents();
}

void __attribute__((naked)) isr_hardfault(void) {
    __asm volatile(
        "tst lr, #4        \n"
        "ite eq            \n"
        "mrseq r0, msp     \n"
        "mrsne r0, psp     \n"
        "b crash_hardfault_c \n");
}
