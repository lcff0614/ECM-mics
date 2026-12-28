// Hang / crash capture: a watchdog reboots the board if the main loop stops, and a
// record of where it stopped (or the faulting PC) survives the reboot in RAM.
#pragma once
#include <stdbool.h>
#include <stdint.h>

enum {
    ST_BOOT = 0,
    ST_TUD_TASK,         // inside tud_task() (TinyUSB, incl. class callbacks)
    ST_PUMP,             // USB <-> ring pumps
    ST_RATE_WAIT_HOLD,   // rate switch: waiting for core1 to pause
    ST_RATE_ADC_OFF,
    ST_RATE_I2S_START,
    ST_RATE_SETTLE,
    ST_RATE_ADC_ON,
    ST_RATE_WAIT_RESUME, // rate switch: waiting for core1 to resume
    ST_CTRL,             // applying host volume / mute
    ST_LEVELS,
    ST_UI,
    ST_CONSOLE,
    ST_CPRINTF,
    ST_SAVE,             // writing settings to flash
    ST_CB_ALT,           // USB callback: stream start / stop
    ST_CB_PLAY_FLUSH,    // USB callback: waiting for core1 to flush playback
    ST_CB_REQ,           // USB callback: clock / feature unit request
    ST_DSP,              // capture DSP block
    ST_WEBCFG,           // WebUSB configuration channel
    ST_COUNT
};

extern volatile uint32_t g_stage;

void crash_init(void);              // call first in main(): picks up the previous record
void crash_start_watchdog(void);    // after init is done
void crash_heartbeat(void);         // every main-loop pass (also feeds the watchdog)
void crash_tick_1ms(void);          // from the 1 kHz timer: detects a stalled main loop
bool crash_have_report(void);
void crash_print(void (*out)(const char *fmt, ...));
const char *crash_stage_name(uint32_t st);
