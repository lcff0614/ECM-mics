// User settings kept in the last 4 KB sector of the 2 MB flash.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "dsp.h"

typedef struct {
    uint32_t magic;
    uint16_t version;
    int8_t   pga_db;          // analog mic gain 0..42 dB
    int8_t   hp_vol;          // headphone amp 0..63
    int8_t   trim_hdb[2];     // per-capsule digital trim, 0.5 dB steps (-24..+24)
    int8_t   mon_mode;        // MON_OFF / MON_STEREO / MON_MONO
    int8_t   mon_level_db;    // direct monitor level, -40..+12 dB
    dsp_cfg_t dsp;            // capture DSP (v2)
    uint8_t  pad;
    int16_t  match_cdb;       // learned A/B match, 0.01 dB (v2)
    int8_t   hp_bal_hdb;      // headphone balance, 0.5 dB steps, + = right relatively louder (2.2)
    uint8_t  reserved[5];
    uint32_t crc;
} settings_t;

extern settings_t g_set;

void settings_defaults(void);
bool settings_load(void);      // false -> defaults used
void settings_save(void);      // erases + programs one sector, ~50 ms with IRQs off
void settings_mark_dirty(void);
bool settings_dirty(void);
uint32_t settings_dirty_age_ms(void);
