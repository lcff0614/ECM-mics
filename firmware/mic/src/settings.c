#include <string.h>
#include "settings.h"
#include "audio_io.h"
#include "pico/stdlib.h"
#include "hardware/flash.h"
#include "hardware/sync.h"

#define SETTINGS_MAGIC   0x45434D31u   // "ECM1"
#define SETTINGS_VERSION 1
#define SETTINGS_OFFSET  (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)

settings_t g_set;
static bool s_dirty;
static uint32_t s_dirty_since;

static uint32_t crc32(const uint8_t *p, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    while (n--) {
        c ^= *p++;
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}

void settings_defaults(void) {
    memset(&g_set, 0, sizeof g_set);
    g_set.magic = SETTINGS_MAGIC;
    g_set.version = SETTINGS_VERSION;
    g_set.pga_db = 18;
    g_set.hp_vol = 30;
    g_set.trim_hdb[0] = 0;
    g_set.trim_hdb[1] = 0;
    g_set.mon_mode = MON_STEREO;
    g_set.mon_level_db = 0;
}

bool settings_load(void) {
    const settings_t *f = (const settings_t *)(XIP_BASE + SETTINGS_OFFSET);
    if (f->magic == SETTINGS_MAGIC && f->version == SETTINGS_VERSION &&
        f->crc == crc32((const uint8_t *)f, offsetof(settings_t, crc))) {
        memcpy(&g_set, f, sizeof g_set);
        return true;
    }
    settings_defaults();
    return false;
}

void settings_save(void) {
    static uint8_t page[FLASH_PAGE_SIZE] __attribute__((aligned(4)));
    g_set.magic = SETTINGS_MAGIC;
    g_set.version = SETTINGS_VERSION;
    g_set.crc = crc32((const uint8_t *)&g_set, offsetof(settings_t, crc));
    memset(page, 0xFF, sizeof page);
    memcpy(page, &g_set, sizeof g_set);
    // core1 runs entirely from RAM and never touches flash, so only core0 has to stop
    uint32_t irq = save_and_disable_interrupts();
    flash_range_erase(SETTINGS_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(SETTINGS_OFFSET, page, FLASH_PAGE_SIZE);
    restore_interrupts(irq);
    s_dirty = false;
}

void settings_mark_dirty(void) {
    s_dirty = true;
    s_dirty_since = to_ms_since_boot(get_absolute_time());
}

bool settings_dirty(void) { return s_dirty; }

uint32_t settings_dirty_age_ms(void) {
    return to_ms_since_boot(get_absolute_time()) - s_dirty_since;
}
