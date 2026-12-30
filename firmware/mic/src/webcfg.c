#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "tusb.h"
#include "webcfg.h"
#include "version.h"
#include "dsp.h"
#include "settings.h"
#include "audio_io.h"
#include "usb_audio.h"
#include "usb_descriptors.h"

extern uint8_t const desc_ms_os_20[];   // usb_descriptors.c

/* ------------------------------------------------------------------ */
/* WebUSB landing page + Microsoft OS 2.0 descriptor requests           */
/* ------------------------------------------------------------------ */
static const tusb_desc_webusb_url_t desc_url = {
    .bLength = 3 + sizeof(WEBUSB_LANDING_URL) - 1,
    .bDescriptorType = 3,           // WEBUSB URL
    .bScheme = 1,                   // https://
    .url = WEBUSB_LANDING_URL
};

bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const *request) {
    if (stage != CONTROL_STAGE_SETUP) return true;
    if (request->bmRequestType_bit.type != TUSB_REQ_TYPE_VENDOR) return false;
    switch (request->bRequest) {
    case VENDOR_REQUEST_WEBUSB:
        return tud_control_xfer(rhport, request, (void *)(uintptr_t)&desc_url, desc_url.bLength);
    case VENDOR_REQUEST_MICROSOFT:
        if (request->wIndex == 7) {
            uint16_t total_len;
            memcpy(&total_len, desc_ms_os_20 + 8, 2);
            return tud_control_xfer(rhport, request, (void *)(uintptr_t)desc_ms_os_20, total_len);
        }
        return false;
    default:
        return false;
    }
}

/* ------------------------------------------------------------------ */
/* parameters                                                           */
/* ------------------------------------------------------------------ */
enum { K_DSP, K_SET, K_MUTE };
enum { T_U8, T_I8 };
typedef struct { const char *key; uint8_t kind, type; void *p; int16_t lo, hi; } param_t;

static const param_t params[] = {
    { "automatch",   K_DSP, T_U8, &g_dsp_cfg.automatch,      0, 1 },
    { "hpf",         K_DSP, T_U8, &g_dsp_cfg.hpf,            0, 2 },
    { "out",         K_DSP, T_U8, &g_dsp_cfg.out_mode,       0, 1 },
    { "nr",          K_DSP, T_U8, &g_dsp_cfg.nr,             0, 1 },
    { "nr_depth",    K_DSP, T_I8, &g_dsp_cfg.nr_depth_db,    0, 24 },
    { "gate",        K_DSP, T_U8, &g_dsp_cfg.gate,           0, 1 },
    { "gate_margin", K_DSP, T_I8, &g_dsp_cfg.gate_margin_db, 3, 30 },
    { "gate_range",  K_DSP, T_I8, &g_dsp_cfg.gate_range_db,  3, 60 },
    { "agc",         K_DSP, T_U8, &g_dsp_cfg.agc,            0, 1 },
    { "agc_target",  K_DSP, T_I8, &g_dsp_cfg.agc_target_db,  -30, -10 },
    { "agc_max",     K_DSP, T_I8, &g_dsp_cfg.agc_max_db,     0, 30 },
    { "pga",         K_SET, T_I8, &g_set.pga_db,             0, 42 },
    { "trimA",       K_SET, T_I8, &g_set.trim_hdb[0],        -24, 24 },
    { "trimB",       K_SET, T_I8, &g_set.trim_hdb[1],        -24, 24 },
    { "hp",          K_SET, T_I8, &g_set.hp_vol,             0, 63 },
    { "hp_bal",      K_SET, T_I8, &g_set.hp_bal_hdb,         -40, 40 },
    { "mon",         K_SET, T_I8, &g_set.mon_mode,           0, MON_COUNT - 1 },
    { "mon_level",   K_SET, T_I8, &g_set.mon_level_db,       -40, 12 },
    { "mute",        K_MUTE, T_U8, NULL,                     0, 1 },
};
#define N_PARAMS (sizeof params / sizeof params[0])

static int param_get(const param_t *p) {
    if (p->kind == K_MUTE) return g_actl.mic_mute ? 1 : 0;
    return p->type == T_I8 ? *(int8_t *)p->p : *(uint8_t *)p->p;
}

static void param_set(const param_t *p, int v) {
    if (v < p->lo) v = p->lo;
    if (v > p->hi) v = p->hi;
    if (p->kind == K_MUTE) { g_actl.mic_mute = v != 0; return; }
    if (p->type == T_I8) *(int8_t *)p->p = (int8_t)v; else *(uint8_t *)p->p = (uint8_t)v;
    if (p->kind == K_DSP) {
        if (p->p == &g_dsp_cfg.nr && v) g_dsp_stat.overload = 0;   // user asked again: try again
        g_set.dsp = g_dsp_cfg;
        settings_mark_dirty();
    } else {
        app_params_changed();
    }
}

/* ------------------------------------------------------------------ */
/* output                                                               */
/* ------------------------------------------------------------------ */
static char txline[640];

static void send_line(int n) {
    if (n <= 0) return;
    if ((uint32_t)n >= sizeof txline) n = sizeof txline - 1;
    if (tud_vendor_write_available() < (uint32_t)n + 1) return;   // host not reading: drop
    txline[n] = '\n';
    tud_vendor_write(txline, (uint32_t)n + 1);
    tud_vendor_write_flush();
}

static bool streaming(void) { return usb_audio_mic_alt() || usb_audio_spk_alt(); }

static void send_cfg(void) {
    int n = snprintf(txline, sizeof txline, "{\"t\":\"cfg\",\"fw\":\"%s\",\"fs\":%lu,\"rec\":%d,\"play\":%d,\"dirty\":%d,\"hop\":%lu",
                     FW_VERSION, (unsigned long)audio_io_rate(), usb_audio_mic_alt() ? 1 : 0,
                     usb_audio_spk_alt() ? 1 : 0, settings_dirty() ? 1 : 0, (unsigned long)dsp_hop());
    for (unsigned i = 0; i < N_PARAMS && n < (int)sizeof txline - 32; i++)
        n += snprintf(txline + n, sizeof txline - n, ",\"%s\":%d", params[i].key, param_get(&params[i]));
    n += snprintf(txline + n, sizeof txline - n, "}");
    send_line(n);
}

static void send_meter(void) {
    dsp_meter_t m;
    dsp_meter(&m, true);
    int n = snprintf(txline, sizeof txline,
        "{\"t\":\"m\",\"inA\":%.1f,\"inB\":%.1f,\"outL\":%.1f,\"outR\":%.1f,\"floor\":%.1f,\"lvl\":%.1f,"
        "\"gate\":%.1f,\"agc\":%.1f,\"lim\":%.1f,\"nr\":%.1f,\"match\":%.2f,\"mn\":%lu,\"voice\":%d,"
        "\"lat\":%u,\"load\":%u,\"loadmax\":%u,\"ovl\":%u,\"capovf\":%lu,\"outovf\":%lu,\"rec\":%d,\"fs\":%lu,\"mute\":%d}",
        m.in_pk_db[0], m.in_pk_db[1], m.out_pk_db[0], m.out_pk_db[1], m.floor_db, m.level_db,
        m.gate_db, m.agc_db, m.lim_db, m.nr_db, m.match_db, (unsigned long)m.match_updates, m.voice,
        m.latency, g_dsp_stat.load_pct, g_dsp_stat.load_max, g_dsp_stat.overload,
        (unsigned long)g_astat.cap_overflows, (unsigned long)g_dsp_stat.out_overflows,
        usb_audio_mic_alt() ? 1 : 0, (unsigned long)audio_io_rate(), g_actl.mic_mute ? 1 : 0);
    send_line(n);
}

static void send_msg(const char *msg) {
    send_line(snprintf(txline, sizeof txline, "{\"t\":\"msg\",\"text\":\"%s\"}", msg));
}

/* ------------------------------------------------------------------ */
/* commands                                                             */
/* ------------------------------------------------------------------ */
static bool meter_on;

static void command(char *line) {
    char *argv[4] = { 0 };
    int argc = 0;
    for (char *tok = strtok(line, " \t\r"); tok && argc < 4; tok = strtok(NULL, " \t\r")) argv[argc++] = tok;
    if (!argc) return;
    const char *cmd = argv[0];
    if (!strcmp(cmd, "get")) { send_cfg(); return; }
    if (!strcmp(cmd, "meter") && argc >= 2) { meter_on = atoi(argv[1]) != 0; return; }
    if (!strcmp(cmd, "set") && argc >= 3) {
        for (unsigned i = 0; i < N_PARAMS; i++) {
            if (!strcmp(argv[1], params[i].key)) {
                param_set(&params[i], atoi(argv[2]));
                send_cfg();
                return;
            }
        }
        send_msg("unknown parameter");
        return;
    }
    if (!strcmp(cmd, "match") && argc >= 2) {
        if (!strcmp(argv[1], "reset")) {
            dsp_match_set(0.0f);
            g_set.match_cdb = 0;
            settings_mark_dirty();
            send_msg("A/B estimate cleared");
        } else if (!strcmp(argv[1], "apply")) {
            // raw A is d dB hotter than B: trim A down and B up by d/2 each (0.5 dB steps)
            float d = dsp_match_get();
            int k = (int)lrintf(d);                         // half-dB steps per capsule
            int ta = g_set.trim_hdb[0] - k, tb = g_set.trim_hdb[1] + k;
            ta = ta < -24 ? -24 : ta > 24 ? 24 : ta;
            tb = tb < -24 ? -24 : tb > 24 ? 24 : tb;
            int moved = (g_set.trim_hdb[0] - ta) + (tb - g_set.trim_hdb[1]);   // half-dB, total A-B change
            g_set.trim_hdb[0] = (int8_t)ta;
            g_set.trim_hdb[1] = (int8_t)tb;
            dsp_match_set(d - 0.5f * (float)moved);
            g_set.match_cdb = (int16_t)lrintf(dsp_match_get() * 100.0f);
            app_params_changed();
            send_msg("estimate moved into the capsule trims");
        }
        send_cfg();
        return;
    }
    if (!strcmp(cmd, "save")) {
        g_set.dsp = g_dsp_cfg;
        g_set.match_cdb = (int16_t)lrintf(dsp_match_get() * 100.0f);
        if (!streaming()) { settings_save(); send_msg("saved"); }
        else { settings_mark_dirty(); send_msg("will be saved when recording and playback stop"); }
        send_cfg();
        return;
    }
    if (!strcmp(cmd, "defaults")) {
        dsp_cfg_defaults(&g_dsp_cfg);
        g_set.dsp = g_dsp_cfg;
        g_dsp_stat.overload = 0;
        settings_mark_dirty();
        send_cfg();
        return;
    }
    send_msg("unknown command");
}

void webcfg_task(uint32_t now_ms) {
    static char line[96];
    static uint32_t len, last_meter;
    static bool was_mounted;
    bool mounted = tud_vendor_mounted();
    if (!mounted) { meter_on = false; len = 0; was_mounted = false; return; }
    if (!was_mounted) { tud_vendor_read_flush(); was_mounted = true; }

    uint8_t buf[64];
    uint32_t n;
    while ((n = tud_vendor_available()) > 0) {
        if (n > sizeof buf) n = sizeof buf;
        n = tud_vendor_read(buf, n);
        for (uint32_t i = 0; i < n; i++) {
            char c = (char)buf[i];
            if (c == '\n') { line[len] = 0; command(line); len = 0; }
            else if (len < sizeof line - 1) line[len++] = c;
        }
    }
    if (meter_on && now_ms - last_meter >= 50) {
        last_meter = now_ms;
        send_meter();
    }
}
