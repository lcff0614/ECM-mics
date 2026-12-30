/*
 * ECM desktop mic - main firmware
 *
 * USB Audio Class 2.0 device (driverless on Windows 10+, macOS, Linux):
 *   - microphone: 2 channels (capsule A = left, B = right), 48 / 96 kHz, 16 or 24 bit
 *   - headphones: 2 channels from the computer, mixed with zero-latency direct monitor
 *   - capture DSP on core0: A/B auto-match, low-cut, noise reduction, gate, AGC + limiter
 *   - WebUSB configuration page (Chrome / Edge, no driver): lcff0614.github.io/ECM-mics/docs
 *   - USB serial console for settings and diagnostics
 *
 * Controls:
 *   knob         headphone volume (TPA6130A2)
 *   knob push    knob switches to mic gain for 5 s (LED blue), push again to leave
 *   MUTE         mute microphone (LED red)
 *   MODE         direct monitor: off -> stereo -> mono
 *   MUTE + MODE  hold both 5 s: reboot into BOOTSEL for a firmware update
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>

#include "pico/stdlib.h"
#include "pico/bootrom.h"
#include "hardware/clocks.h"
#include "hardware/vreg.h"
#include "tusb.h"

#include "board_pins.h"
#include "codec.h"
#include "audio_io.h"
#include "usb_audio.h"
#include "settings.h"
#include "usb_log.h"
#include "crash.h"
#include "usb_descriptors.h"
#include "dsp.h"
#include "webcfg.h"
#include "version.h"

/* 153.6 MHz = 1536 MHz / 5 / 2. I2S needs clk/(fs*128): 25 at 48 kHz, 12.5 at 96 kHz; with two PIO
   cycles per BCLK the .5 divider still gives an exact BCLK period. 2.4 % above the RP2350's 150 MHz
   rating, so the core voltage goes from 1.10 V to 1.15 V for margin. */
#define SYS_VCO_HZ 1536000000u

static bool g_adc_ok, g_amp_ok;

/* ------------------------------------------------------------------ */
/* Console over USB CDC                                                 */
/* ------------------------------------------------------------------ */
static uint32_t cdc_blocked_until;   // after a timed-out write, stop waiting on the console for 1 s

static void cprintf(const char *fmt, ...) {
    if (!tud_cdc_connected()) return;
    if ((int32_t)(cdc_blocked_until - to_ms_since_boot(get_absolute_time())) > 0) return;
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n > (int)sizeof buf - 1) n = sizeof buf - 1;
    int off = 0;
    uint32_t st = g_stage;
    g_stage = ST_CPRINTF;
    absolute_time_t t = make_timeout_time_ms(50);
    while (off < n && !time_reached(t)) {
        uint32_t w = tud_cdc_write(buf + off, (uint32_t)(n - off));
        off += (int)w;
        if (off < n) { tud_cdc_write_flush(); tud_task(); }
    }
    tud_cdc_write_flush();
    if (off < n) cdc_blocked_until = to_ms_since_boot(get_absolute_time()) + 1000;   // terminal not reading
    g_stage = st;
}

/* ------------------------------------------------------------------ */
/* LED                                                                  */
/* ------------------------------------------------------------------ */
static void led_set(bool r, bool g, bool b) {
    gpio_put(PIN_LED_R, !r);
    gpio_put(PIN_LED_G, !g);
    gpio_put(PIN_LED_B, !b);
}

/* ------------------------------------------------------------------ */
/* Inputs, polled at 1 kHz                                              */
/* ------------------------------------------------------------------ */
enum { BTN_ENC = 0, BTN_MUTE, BTN_MODE, BTN_N };
static const uint btn_pin[BTN_N] = { PIN_ENC_SW, PIN_BTN_MUTE, PIN_BTN_MODE };
static volatile uint8_t btn_stable[BTN_N] = { 1, 1, 1 };
static uint8_t btn_cnt[BTN_N];
static volatile uint32_t btn_press[BTN_N], btn_release[BTN_N];
static volatile int32_t enc_count;
static volatile uint32_t poll_ticks;      // 1 kHz input timer heartbeat (diagnostics)
static volatile int32_t enc_steps;       // one per detent
static uint8_t enc_state, enc_rest;
static int8_t enc_acc;

static bool input_poll_cb(repeating_timer_t *t) {
    (void)t;
    poll_ticks++;
    crash_tick_1ms();
    static const int8_t qdec[16] = { 0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0 };
    uint8_t ab = (uint8_t)((gpio_get(PIN_ENC_A) << 1) | gpio_get(PIN_ENC_B));
    int8_t q = qdec[(enc_state << 2) | ab];
    enc_state = ab;
    enc_count += q;                       // raw quadrature count (diagnostics)
    /* A detent is counted only when the encoder comes back to its resting A/B state after
       (almost) a full cycle. While the knob is pushed, and for 300 ms after it is let go,
       the shaft rocks: count nothing and keep taking the settled position as the new rest
       state (this also fixes a wrong rest state if the knob was held at power-up). */
    static uint32_t quiet_until;
    if (!gpio_get(PIN_ENC_SW)) quiet_until = poll_ticks + 300;
    if ((int32_t)(quiet_until - poll_ticks) > 0) {
        enc_rest = ab;
        enc_acc = 0;
    } else {
        enc_acc += q;
        /* This encoder (EC11 type) clicks every half quadrature cycle: it rests both at the
           power-up state and at its complement (A0B1 and A1B0), 2 counts per detent. */
        if (ab == enc_rest || ab == (enc_rest ^ 3u)) {
            if (enc_acc >= 2) enc_steps++;
            else if (enc_acc <= -2) enc_steps--;
            enc_acc = 0;
        } else if (enc_acc > 6 || enc_acc < -6) {
            enc_acc = 0;                  // lost track (bounce); resync at the next rest
        }
    }
    for (int i = 0; i < BTN_N; i++) {
        uint8_t lvl = gpio_get(btn_pin[i]);
        if (lvl != btn_stable[i]) {
            if (++btn_cnt[i] >= 20) {
                btn_stable[i] = lvl;
                btn_cnt[i] = 0;
                if (!lvl) btn_press[i]++; else btn_release[i]++;
            }
        } else {
            btn_cnt[i] = 0;
        }
    }
    return true;
}

/* ------------------------------------------------------------------ */
/* Applying settings and host controls                                  */
/* ------------------------------------------------------------------ */
static int32_t db_to_q16(float db) {
    return (int32_t)lrintf(65536.0f * powf(10.0f, db / 20.0f));
}

static void apply_mic_volume(void) {
    if (!g_adc_ok) return;
    for (int ch = 0; ch < 2; ch++) {
        bool mute = g_fu.mic_mute[0] || g_fu.mic_mute[1 + ch];
        int host = (g_fu.mic_vol[0] + g_fu.mic_vol[1 + ch]) / 128;   // master + channel, 0.5 dB
        if (host > 24) host = 24;                                      // never more than +12 dB total
        int half_db = host + g_set.trim_hdb[ch];
        adc_set_dvol(ch, mute ? -1000 : half_db);
    }
}

static void apply_spk_volume(void) {
    for (int ch = 0; ch < 2; ch++) {
        bool mute = g_fu.spk_mute[0] || g_fu.spk_mute[1 + ch];
        float db = (g_fu.spk_vol[0] + g_fu.spk_vol[1 + ch]) / 256.0f;
        g_actl.play_gain_q16[ch] = mute ? 0 : db_to_q16(db);
    }
}

static void apply_monitor(void) {
    g_actl.mon_mode = g_set.mon_mode;
    g_actl.mon_gain_q16 = db_to_q16((float)g_set.mon_level_db);
}

static void apply_hp(void) {
    if (g_amp_ok) amp_set(g_set.hp_vol, false);
    // balance: turn the louder side down, never boost (boosting would clip at full-scale playback)
    float b = g_set.hp_bal_hdb / 2.0f;
    g_actl.out_gain_q16[0] = b > 0 ? db_to_q16(-b) : 65536;
    g_actl.out_gain_q16[1] = b < 0 ? db_to_q16(b) : 65536;
}

static void apply_pga(void) {
    if (g_adc_ok) adc_set_pga(g_set.pga_db);
}

void app_params_changed(void) {
    apply_pga();
    apply_hp();
    apply_monitor();
    apply_mic_volume();
    settings_mark_dirty();
}

static void adc_off_cb(void) { if (g_adc_ok) adc_power(false); }
static void adc_on_cb(void)  { if (g_adc_ok) adc_power(true); }

/* ------------------------------------------------------------------ */
/* Levels                                                               */
/* ------------------------------------------------------------------ */
static int32_t lvl_peak[2];           // peak over the current 200 ms window
static int32_t lvl_show[2];           // last finished window
static uint32_t last_hot_ms, last_clip_ms;

static float to_dbfs(int32_t v) {
    if (v < 1) v = 1;
    return 20.0f * log10f((float)v / 8388608.0f);
}

static void levels_task(uint32_t now) {
    static uint32_t seq, win_start;
    if (g_astat.seq != seq) {
        seq = g_astat.seq;
        for (int c = 0; c < 2; c++) {
            int32_t p = g_astat.peak[c];
            if (p > lvl_peak[c]) lvl_peak[c] = p;
            if (p >= 7476000) last_clip_ms = now;          // >= -1 dBFS
            else if (p >= 2100000) last_hot_ms = now;      // >= -12 dBFS
        }
    }
    if (now - win_start >= 200) {
        win_start = now;
        lvl_show[0] = lvl_peak[0]; lvl_show[1] = lvl_peak[1];
        lvl_peak[0] = lvl_peak[1] = 0;
    }
}

/* ------------------------------------------------------------------ */
/* UI                                                                   */
/* ------------------------------------------------------------------ */
static const char *mon_name[MON_COUNT] = { "off", "stereo", "mono" };

#define BOOTSEL_HOLD_MS 5000
static uint32_t bootsel_countdown;
static const char *led_reason = "";

static void enter_bootsel(void) {
    cprintf("[BOOT] rebooting to BOOTSEL (RP2350 USB drive)\r\n");
    if (g_amp_ok) amp_set(g_set.hp_vol, true);   // no pop in the headphones
    gpio_put(PIN_XSMT, 0);
    if (settings_dirty()) settings_save();
    led_set(true, true, true);
    sleep_ms(200);
    reset_usb_boot(0, 0);
}
static bool knob_gain_mode;
static uint32_t knob_gain_until, mode_flash_until;

static void ui_task(uint32_t now) {
    static uint32_t seen[BTN_N];
    static int32_t last_det;

    /* MUTE + MODE held together for 5 s -> reboot into BOOTSEL (firmware update).
       MUTE and MODE act on release, so pressing both never toggles anything. */
    static bool combo, combo_used;
    static uint32_t combo_start;
    bool mute_down = !btn_stable[BTN_MUTE], mode_down = !btn_stable[BTN_MODE];
    if (mute_down && mode_down) {
        if (!combo) { combo = true; combo_used = true; combo_start = now; }
        uint32_t held = now - combo_start;
        if (held >= BOOTSEL_HOLD_MS) enter_bootsel();
        bootsel_countdown = held;
    } else {
        combo = false;
        bootsel_countdown = 0;
        if (!mute_down && !mode_down) combo_used = false;
    }

    if (seen[BTN_MUTE] != btn_release[BTN_MUTE]) {
        seen[BTN_MUTE] = btn_release[BTN_MUTE];
        if (!combo_used && !mode_down) {
            g_actl.mic_mute = !g_actl.mic_mute;
            cprintf("[MUTE] mic %s\r\n", g_actl.mic_mute ? "muted" : "live");
        }
    }
    if (seen[BTN_MODE] != btn_release[BTN_MODE]) {
        seen[BTN_MODE] = btn_release[BTN_MODE];
        if (!combo_used && !mute_down) {
            g_set.mon_mode = (int8_t)((g_set.mon_mode + 1) % MON_COUNT);
            apply_monitor();
            settings_mark_dirty();
            mode_flash_until = now + 800;
            cprintf("[MON] direct monitor %s\r\n", mon_name[g_set.mon_mode]);
        }
    }
    if (seen[BTN_ENC] != btn_press[BTN_ENC]) {
        seen[BTN_ENC] = btn_press[BTN_ENC];
        knob_gain_mode = !knob_gain_mode;
        knob_gain_until = now + 5000;
        cprintf("[KNOB] %s\r\n", knob_gain_mode ? "mic gain" : "headphone volume");
    }
    if (knob_gain_mode && (int32_t)(now - knob_gain_until) > 0) knob_gain_mode = false;

    int32_t det = enc_steps;
    if (!btn_stable[BTN_ENC]) last_det = det;      // ignore any turn while the knob is held down
    if (det != last_det) {
        int d = (int)(det - last_det);
        last_det = det;
        if (knob_gain_mode) {
            int g = g_set.pga_db + d;
            g_set.pga_db = (int8_t)(g < 0 ? 0 : g > 42 ? 42 : g);
            apply_pga();
            knob_gain_until = now + 5000;
            cprintf("[GAIN] mic %d dB\r\n", g_set.pga_db);
        } else {
            int v = g_set.hp_vol + d;
            g_set.hp_vol = (int8_t)(v < 0 ? 0 : v > 63 ? 63 : v);
            apply_hp();
            cprintf("[VOL] headphones %d/63\r\n", g_set.hp_vol);
        }
        settings_mark_dirty();
    }

    /* LED, highest priority first */
    if (bootsel_countdown >= 1000) {                    // both buttons held: magenta, blinking faster
        uint32_t period = bootsel_countdown > 3500 ? 100 : bootsel_countdown > 2000 ? 200 : 400;
        bool on = (now / period) & 1;
        led_set(on, false, on);
        led_reason = "BOOTSEL countdown (magenta)";
    } else if (!g_adc_ok || !g_amp_ok) {                       // hardware fault: fast red blink
        led_set((now / 100) & 1, false, false);
        led_reason = "codec missing (fast red blink)";
    } else if (g_actl.mic_mute) {
        led_set(true, false, false);
        led_reason = "mic muted (red)";
    } else if ((int32_t)(mode_flash_until - now) > 0) {
        if (g_set.mon_mode == MON_OFF) led_set(true, true, true);
        else if (g_set.mon_mode == MON_STEREO) led_set(false, true, true);
        else led_set(true, false, true);
        led_reason = "monitor mode flash";
    } else if (now - last_clip_ms < 300) {
        led_set(true, false, false);
        led_reason = "clipping > -1 dBFS (red)";
    } else if (knob_gain_mode) {
        led_set(false, false, true);
        led_reason = "knob = mic gain (blue)";
    } else if (now - last_hot_ms < 300) {
        led_set(true, true, false);
        led_reason = "level > -12 dBFS (yellow)";
    } else if (!tud_mounted()) {
        led_set(false, false, (now / 500) & 1);       // standalone: slow blue blink
        led_reason = "USB not mounted (blue blink)";
    } else {
        led_set(false, true, false);
        led_reason = "normal (green)";
    }
}

/* ------------------------------------------------------------------ */
/* USB event log printing                                               */
/* ------------------------------------------------------------------ */
static const char *entity_name(uint8_t id) {
    switch (id) {
    case UAC2_ENTITY_CLOCK:            return "clock";
    case UAC2_ENTITY_SPK_FEATURE_UNIT: return "headphone-FU";
    case UAC2_ENTITY_MIC_FEATURE_UNIT: return "mic-FU";
    case UAC2_ENTITY_SPK_INPUT_TERMINAL:  return "headphone-IT";
    case UAC2_ENTITY_SPK_OUTPUT_TERMINAL: return "headphone-OT";
    case UAC2_ENTITY_MIC_INPUT_TERMINAL:  return "mic-IT";
    case UAC2_ENTITY_MIC_OUTPUT_TERMINAL: return "mic-OT";
    default: return "entity?";
    }
}

static const char *req_name(uint8_t r) {
    return (r & 0x7F) == 1 ? "CUR" : (r & 0x7F) == 2 ? "RANGE" : (r & 0x7F) == 3 ? "MEM" : "?";
}

static void print_event(const usb_evt_t *e) {
    char t[16];
    snprintf(t, sizeof t, "%lu.%03lu", (unsigned long)(e->ms / 1000), (unsigned long)(e->ms % 1000));
    switch (e->type) {
    case UEV_MOUNT:   cprintf("[USB %s] mounted (configured by host)\r\n", t); break;
    case UEV_UMOUNT:  cprintf("[USB %s] unmounted\r\n", t); break;
    case UEV_SUSPEND: cprintf("[USB %s] suspend\r\n", t); break;
    case UEV_RESUME:  cprintf("[USB %s] resume\r\n", t); break;
    case UEV_ALT: {
        const char *itf = e->a == ITF_NUM_AUDIO_STREAMING_MIC ? "mic" :
                          e->a == ITF_NUM_AUDIO_STREAMING_SPK ? "headphones" : "itf?";
        const char *fmt[3] = { "stop", "start 16-bit", "start 24-bit" };
        cprintf("[USB %s] %s stream: alt %u = %s\r\n", t, itf, e->b, e->b < 3 ? fmt[e->b] : "?");
        break;
    }
    case UEV_CLK_GET:
        cprintf("[USB %s] host GET clock %s %s (current %ld Hz)\r\n", t,
                e->a == AUDIO_CS_CTRL_SAM_FREQ ? "sample-rate" : e->a == AUDIO_CS_CTRL_CLK_VALID ? "valid" : "ctrl?",
                req_name(e->b), (long)e->v);
        break;
    case UEV_CLK_SET:
        cprintf("[USB %s] host SET sample rate %ld Hz -> %s\r\n", t, (long)e->v,
                e->a ? "accepted" : "REJECTED (not 48000/96000)");
        break;
    case UEV_FU_GET:
        cprintf("[USB %s] host GET %s %s ch%u %s\r\n", t, entity_name(e->a),
                e->b == AUDIO_FU_CTRL_MUTE ? "mute" : e->b == AUDIO_FU_CTRL_VOLUME ? "volume" : "ctrl?",
                e->c, req_name((uint8_t)e->v));
        break;
    case UEV_FU_SET:
        if (e->b == AUDIO_FU_CTRL_VOLUME)
            cprintf("[USB %s] host SET %s volume ch%u = %+.1f dB\r\n", t, entity_name(e->a), e->c, e->v / 256.0);
        else
            cprintf("[USB %s] host SET %s mute ch%u = %ld\r\n", t, entity_name(e->a), e->c, (long)e->v);
        break;
    case UEV_REQ_STALL:
        cprintf("[USB %s] STALL: %s %s ctrl %u %s (not supported)\r\n", t, (e->c & 0x80) ? "SET" : "GET",
                entity_name(e->a), e->b, req_name(e->c));
        break;
    case UEV_RATE_APPLY:
        cprintf("[USB %s] I2S/ADC switched to %ld Hz (took %u ms)\r\n", t, (long)e->v, e->a);
        break;
    case UEV_REBOOT:
        cprintf("[USB ------] ===== board restarted by the watchdog (hang or crash); times restart from 0 =====\r\n");
        break;
    case UEV_FEEDBACK:
        cprintf("[USB %s] headphone feedback set up for alt %u at %ld Hz\r\n", t, e->a, (long)e->v);
        break;
    default:
        cprintf("[USB %s] event %u (%u %u %u %ld)\r\n", t, e->type, e->a, e->b, e->c, (long)e->v);
        break;
    }
}

/* ------------------------------------------------------------------ */
/* Console commands                                                     */
/* ------------------------------------------------------------------ */
static bool live_meter, live_inputs, live_usb;
static uint32_t usb_log_seen;

static void print_help(void) {
    cprintf("\r\n=== ECM Desktop Mic %s ===\r\n", FW_VERSION);
    cprintf("  s  status                     l  live level meter on/off\r\n");
    cprintf("  [ ]  mic gain -/+ 1 dB         + -  headphone volume\r\n");
    cprintf("  1 2  trim capsule A -/+ 0.5 dB 3 4  trim capsule B -/+ 0.5 dB\r\n");
    cprintf("  m  direct monitor off/stereo/mono   < >  monitor level -/+ 1 dB\r\n");
    cprintf("  ( )  headphone balance: ( = left louder, ) = right louder, 0.5 dB steps\r\n");
    cprintf("  u  mute mic on/off            d  capture DSP status (settings: web page)\r\n");
    cprintf("  k  live button/knob/LED diagnostics on/off   t  LED colour test\r\n");
    cprintf("  e  live USB event log on/off   E  print the last 256 USB events\r\n");
    cprintf("  c  report of the last hang / crash (if the watchdog restarted the board)\r\n");
    cprintf("  w  save settings now          R  reset settings to defaults\r\n");
    cprintf("  b  reboot to BOOTSEL (firmware update)\r\n");
}

static void print_status(void) {
    uint8_t asi = 0, sts1 = 0;
    if (g_adc_ok) { codec_read(ADC5120_ADDR, 0x15, &asi); codec_read(ADC5120_ADDR, 0x77, &sts1); }
    static const char *fmt[3] = { "idle", "16-bit", "24-bit" };
    cprintf("\r\n--- status ---\r\n");
    cprintf("sample rate   : %lu Hz (clk_sys %lu Hz)\r\n", (unsigned long)audio_io_rate(),
            (unsigned long)clock_get_hz(clk_sys));
    cprintf("USB           : %s, mic stream %s, headphone stream %s\r\n",
            tud_mounted() ? "connected" : "not connected",
            fmt[usb_audio_mic_alt() % 3], fmt[usb_audio_spk_alt() % 3]);
    cprintf("codecs        : ADC %s (ASI_STS %02X, DEV_STS1 %02X), amp %s\r\n",
            g_adc_ok ? "ok" : "MISSING", asi, sts1, g_amp_ok ? "ok" : "MISSING");
    cprintf("mic gain      : %d dB analog, trim A %+.1f dB, B %+.1f dB, %s\r\n", g_set.pga_db,
            g_set.trim_hdb[0] / 2.0, g_set.trim_hdb[1] / 2.0, g_actl.mic_mute ? "MUTED" : "live");
    cprintf("host mic vol  : master %+.1f, A %+.1f, B %+.1f dB%s\r\n", g_fu.mic_vol[0] / 256.0,
            g_fu.mic_vol[1] / 256.0, g_fu.mic_vol[2] / 256.0,
            (g_fu.mic_mute[0] || g_fu.mic_mute[1] || g_fu.mic_mute[2]) ? " (host mute)" : "");
    cprintf("host play vol : master %+.1f, L %+.1f, R %+.1f dB%s\r\n", g_fu.spk_vol[0] / 256.0,
            g_fu.spk_vol[1] / 256.0, g_fu.spk_vol[2] / 256.0,
            (g_fu.spk_mute[0] || g_fu.spk_mute[1] || g_fu.spk_mute[2]) ? " (host mute)" : "");
    cprintf("headphones    : volume %d/63, balance %s %.1f dB, direct monitor %s at %+d dB\r\n", g_set.hp_vol,
            g_set.hp_bal_hdb > 0 ? "L down" : g_set.hp_bal_hdb < 0 ? "R down" : "centre",
            (g_set.hp_bal_hdb < 0 ? -g_set.hp_bal_hdb : g_set.hp_bal_hdb) / 2.0,
            mon_name[g_set.mon_mode], g_set.mon_level_db);
    cprintf("levels        : A %.1f dBFS, B %.1f dBFS (peak, 200 ms)\r\n",
            to_dbfs(lvl_show[0]), to_dbfs(lvl_show[1]));
    cprintf("counters      : capture overflow %lu, playback underrun %lu, I2S underrun %lu\r\n",
            (unsigned long)g_astat.cap_overflows, (unsigned long)g_astat.play_underruns,
            (unsigned long)g_astat.tx_underruns);
    cprintf("settings      : %s\r\n", settings_dirty() ? "changed, not saved yet" : "saved");
}

static void console_task(uint32_t now) {
    static bool was_connected;
    static uint32_t last_meter;
    bool conn = tud_cdc_connected();
    if (conn && !was_connected) {
        print_help();
        cprintf("%lu USB events recorded (E = show, e = live)\r\n", (unsigned long)ulog_count());
        if (crash_have_report()) crash_print(cprintf);
    }
    if (live_usb) {
        usb_evt_t ev;
        uint32_t n = ulog_count();
        if (n - usb_log_seen > USB_LOG_LEN) usb_log_seen = n - USB_LOG_LEN;
        int printed = 0;
        while (usb_log_seen < n && printed < 16) {          // a few per loop, keep USB serviced
            if (ulog_get(usb_log_seen, &ev)) print_event(&ev);
            usb_log_seen++;
            printed++;
        }
    }
    was_connected = conn;

    static uint32_t last_diag, last_ticks, seen_p[BTN_N], seen_r[BTN_N];
    if (live_inputs) {
        static const char *bn[BTN_N] = { "ENC_SW", "MUTE", "MODE" };
        for (int i = 0; i < BTN_N; i++) {
            while (seen_p[i] != btn_press[i])   { seen_p[i]++; cprintf("[BTN] %s pressed\r\n", bn[i]); }
            while (seen_r[i] != btn_release[i]) { seen_r[i]++; cprintf("[BTN] %s released\r\n", bn[i]); }
        }
        if (now - last_diag >= 500) {
            uint32_t ticks = poll_ticks;
            cprintf("raw A%d B%d SW%d MUTE%d MODE%d | debounced SW%d MUTE%d MODE%d | enc %ld (detents %ld) | "
                    "timer %lu Hz | knob %s | mic %s | LED: %s\r\n",
                    gpio_get(PIN_ENC_A), gpio_get(PIN_ENC_B), gpio_get(PIN_ENC_SW),
                    gpio_get(PIN_BTN_MUTE), gpio_get(PIN_BTN_MODE),
                    btn_stable[BTN_ENC], btn_stable[BTN_MUTE], btn_stable[BTN_MODE],
                    (long)enc_count, (long)enc_steps, (unsigned long)((ticks - last_ticks) * 1000u / (now - last_diag)),
                    knob_gain_mode ? "gain" : "volume", g_actl.mic_mute ? "MUTED" : "live", led_reason);
            last_ticks = ticks;
            last_diag = now;
        }
    } else {
        for (int i = 0; i < BTN_N; i++) { seen_p[i] = btn_press[i]; seen_r[i] = btn_release[i]; }
    }

    if (live_meter && now - last_meter >= 200) {
        last_meter = now;
        cprintf("A %6.1f  B %6.1f dBFS peak\r\n", to_dbfs(lvl_show[0]), to_dbfs(lvl_show[1]));
    }

    while (tud_cdc_available()) {
        int c = tud_cdc_read_char();
        bool changed = true;
        switch (c) {
        case 'h': case '?': case '\r': print_help(); changed = false; break;
        case 's': print_status(); changed = false; break;
        case 'l': live_meter = !live_meter; changed = false; break;
        case '[': case ']':
            g_set.pga_db = (int8_t)(g_set.pga_db + (c == ']' ? 1 : -1));
            if (g_set.pga_db < 0) g_set.pga_db = 0;
            if (g_set.pga_db > 42) g_set.pga_db = 42;
            apply_pga();
            cprintf("mic gain %d dB\r\n", g_set.pga_db);
            break;
        case '+': case '=': case '-': case '_': {
            int v = g_set.hp_vol + ((c == '+' || c == '=') ? 1 : -1);
            g_set.hp_vol = (int8_t)(v < 0 ? 0 : v > 63 ? 63 : v);
            apply_hp();
            cprintf("headphone volume %d/63\r\n", g_set.hp_vol);
            break;
        }
        case '1': case '2': case '3': case '4': {
            int ch = (c >= '3');
            int d = (c == '2' || c == '4') ? 1 : -1;
            int t = g_set.trim_hdb[ch] + d;
            g_set.trim_hdb[ch] = (int8_t)(t < -24 ? -24 : t > 24 ? 24 : t);
            apply_mic_volume();
            cprintf("trim %c %+.1f dB\r\n", ch ? 'B' : 'A', g_set.trim_hdb[ch] / 2.0);
            break;
        }
        case 'm':
            g_set.mon_mode = (int8_t)((g_set.mon_mode + 1) % MON_COUNT);
            apply_monitor();
            cprintf("direct monitor %s\r\n", mon_name[g_set.mon_mode]);
            break;
        case '<': case '>': {
            int v = g_set.mon_level_db + (c == '>' ? 1 : -1);
            g_set.mon_level_db = (int8_t)(v < -40 ? -40 : v > 12 ? 12 : v);
            apply_monitor();
            cprintf("monitor level %+d dB\r\n", g_set.mon_level_db);
            break;
        }
        case '(': case ')': {
            int v = g_set.hp_bal_hdb + (c == ')' ? 1 : -1);
            g_set.hp_bal_hdb = (int8_t)(v < -40 ? -40 : v > 40 ? 40 : v);
            apply_hp();
            cprintf("headphone balance %s %.1f dB\r\n", v > 0 ? "right louder, left down" : v < 0 ? "left louder, right down" : "centre",
                    (v < 0 ? -v : v) / 2.0);
            break;
        }
        case 'e':
            live_usb = !live_usb;
            usb_log_seen = ulog_count();
            cprintf("live USB event log %s\r\n", live_usb ? "on" : "off");
            changed = false;
            break;
        case 'c':
            crash_print(cprintf);
            changed = false;
            break;
        case 'E': {
            uint32_t n = ulog_count();
            uint32_t first = n > USB_LOG_LEN ? n - USB_LOG_LEN : 0;
            cprintf("--- last %lu of %lu USB events ---\r\n", (unsigned long)(n - first), (unsigned long)n);
            usb_evt_t ev;
            for (uint32_t i = first; i < n; i++) {
                if (ulog_get(i, &ev)) print_event(&ev);
                crash_heartbeat();
                tud_task();
            }
            cprintf("--- end ---\r\n");
            changed = false;
            break;
        }
        case 'k':
            live_inputs = !live_inputs;
            cprintf("input diagnostics %s (1 = released, 0 = pressed)\r\n", live_inputs ? "on" : "off");
            changed = false;
            break;
        case 't': {
            static const struct { bool r, g, b; const char *n; } seq[] = {
                {1,0,0,"red"}, {0,1,0,"green"}, {0,0,1,"blue"}, {1,1,0,"yellow"},
                {0,1,1,"cyan"}, {1,0,1,"magenta"}, {1,1,1,"white"} };
            for (unsigned i = 0; i < sizeof seq / sizeof seq[0]; i++) {
                cprintf("LED %s\r\n", seq[i].n);
                led_set(seq[i].r, seq[i].g, seq[i].b);
                absolute_time_t until = make_timeout_time_ms(600);
                while (!time_reached(until)) { crash_heartbeat(); tud_task(); usb_audio_task(); }
            }
            changed = false;
            break;
        }
        case 'u':
            g_actl.mic_mute = !g_actl.mic_mute;
            cprintf("mic %s\r\n", g_actl.mic_mute ? "muted" : "live");
            changed = false;
            break;
        case 'w':
            settings_save();
            cprintf("settings saved\r\n");
            changed = false;
            break;
        case 'd': {
            dsp_meter_t dm;
            dsp_meter(&dm, false);
            const dsp_cfg_t *dc = &g_dsp_cfg;
            cprintf("\r\n--- capture DSP ---\r\n");
            cprintf("auto-match %s: raw A-B %+.2f dB (%lu blocks learned)\r\n", dc->automatch ? "on" : "off",
                    dm.match_db, (unsigned long)dm.match_updates);
            cprintf("low-cut %s, output %s\r\n", dc->hpf == 2 ? "120 Hz" : dc->hpf == 1 ? "80 Hz" : "off",
                    dc->out_mode ? "mono (A+B)" : "stereo (A, B)");
            cprintf("noise reduction %s, depth %d dB, now %+.1f dB%s\r\n", dc->nr ? "on" : "off", dc->nr_depth_db,
                    dm.nr_db, g_dsp_stat.overload ? " (SWITCHED OFF: CPU overload)" : "");
            cprintf("gate %s, opens %d dB over the floor, closed -%d dB, now %+.1f dB\r\n", dc->gate ? "on" : "off",
                    dc->gate_margin_db, dc->gate_range_db, dm.gate_db);
            cprintf("AGC %s, target %d dBFS, max +%d dB, now %+.1f dB, limiter %.1f dB\r\n", dc->agc ? "on" : "off",
                    dc->agc_target_db, dc->agc_max_db, dm.agc_db, dm.lim_db);
            cprintf("noise floor %.1f dBFS, level %.1f dBFS, voice %s, latency %u frames\r\n", dm.floor_db,
                    dm.level_db, dm.voice ? "yes" : "no", dm.latency);
            cprintf("CPU %u %% (max %u %%), DSP blocks %lu, USB output drops %lu\r\n", g_dsp_stat.load_pct,
                    g_dsp_stat.load_max, (unsigned long)g_dsp_stat.blocks, (unsigned long)g_dsp_stat.out_overflows);
            changed = false;
            break;
        }
        case 'R':
            settings_defaults();
            g_dsp_cfg = g_set.dsp;
            apply_pga(); apply_hp(); apply_monitor(); apply_mic_volume();
            cprintf("settings reset to defaults (press w to save)\r\n");
            break;
        case 'b':
            enter_bootsel();
            break;
        default:
            changed = false;
            break;
        }
        if (changed) settings_mark_dirty();
    }
}

/* ------------------------------------------------------------------ */
/* main                                                                 */
/* ------------------------------------------------------------------ */
int main(void) {
    crash_init();
    ulog_init(crash_have_report());
    vreg_set_voltage(VREG_VOLTAGE_1_15);
    busy_wait_us(1000);
    set_sys_clock_pll(SYS_VCO_HZ, 5, 2);

    const uint leds[3] = { PIN_LED_R, PIN_LED_G, PIN_LED_B };
    for (int i = 0; i < 3; i++) {
        gpio_init(leds[i]);
        gpio_put(leds[i], 1);
        gpio_set_dir(leds[i], GPIO_OUT);
    }
    led_set(false, false, true);

    const uint ins[5] = { PIN_ENC_A, PIN_ENC_B, PIN_ENC_SW, PIN_BTN_MUTE, PIN_BTN_MODE };
    for (int i = 0; i < 5; i++) {
        gpio_init(ins[i]);
        gpio_set_dir(ins[i], GPIO_IN);
        gpio_disable_pulls(ins[i]);            // external pull-ups on PCB2 (RP2350 E9)
    }
    enc_state = (uint8_t)((gpio_get(PIN_ENC_A) << 1) | gpio_get(PIN_ENC_B));
    enc_rest = enc_state;                      // the knob sits in a detent at power-up

    gpio_init(PIN_XSMT);
    gpio_put(PIN_XSMT, 0);                     // DAC muted until I2S runs
    gpio_set_dir(PIN_XSMT, GPIO_OUT);

    settings_load();
    dsp_cfg_clamp(&g_set.dsp);
    g_dsp_cfg = g_set.dsp;
    dsp_match_set((float)g_set.match_cdb / 100.0f);
    g_fu.mic_vol[0] = g_fu.mic_vol[1] = g_fu.mic_vol[2] = 0;
    g_fu.spk_vol[0] = g_fu.spk_vol[1] = g_fu.spk_vol[2] = 0;

    codec_i2c_init();
    g_adc_ok = codec_present(ADC5120_ADDR);
    g_amp_ok = codec_present(TPA6130_ADDR);
    if (g_adc_ok) {
        adc_init();
        apply_pga();
        apply_mic_volume();
    }
    if (g_amp_ok) {
        amp_init();
        amp_set(g_set.hp_vol, true);           // muted while clocks start
    }
    apply_monitor();
    apply_spk_volume();

    audio_io_init(48000);
    usb_audio_dsp_reset(48000);
    sleep_ms(10);
    gpio_put(PIN_XSMT, 1);
    if (g_adc_ok) adc_power(true);
    sleep_ms(50);
    apply_hp();

    tud_init(BOARD_TUD_RHPORT);

    static repeating_timer_t poll_timer;
    add_repeating_timer_ms(-1, input_poll_cb, NULL, &poll_timer);

    if (crash_have_report()) {                   // 3 yellow blinks: the last run hung or crashed
        for (int i = 0; i < 3; i++) { led_set(true, true, false); sleep_ms(150); led_set(false, false, false); sleep_ms(150); }
    }
    crash_start_watchdog();

    for (;;) {
        crash_heartbeat();
        g_stage = ST_TUD_TASK;
        tud_task();
        g_stage = ST_DSP;
        usb_audio_dsp_task();
        g_stage = ST_PUMP;
        usb_audio_task();

        uint32_t fs;
        if (usb_audio_take_rate_request(&fs) && fs != audio_io_rate()) {
            uint32_t t0 = to_ms_since_boot(get_absolute_time());
            audio_io_set_rate(fs, adc_off_cb, adc_on_cb);
            usb_audio_dsp_reset(fs);
            uint32_t dt = to_ms_since_boot(get_absolute_time()) - t0;
            ulog(UEV_RATE_APPLY, (uint8_t)(dt > 255 ? 255 : dt), 0, 0, (int32_t)fs);
        }
        g_stage = ST_CTRL;
        if (usb_audio_take_ctrl_change()) {
            apply_mic_volume();
            apply_spk_volume();
        }

        uint32_t now = to_ms_since_boot(get_absolute_time());
        g_stage = ST_LEVELS;
        levels_task(now);
        g_stage = ST_UI;
        ui_task(now);
        g_stage = ST_CONSOLE;
        console_task(now);
        g_stage = ST_WEBCFG;
        webcfg_task(now);

        // keep the learned A/B match across power cycles (at most every 10 min, only if it moved)
        static uint32_t last_match_store;
        int match_cdb = (int)lrintf(dsp_match_get() * 100.0f);
        if (abs(match_cdb - g_set.match_cdb) >= 25 && now - last_match_store > 600000u) {
            last_match_store = now;
            g_set.match_cdb = (int16_t)match_cdb;
            settings_mark_dirty();
        }

        // save changed settings once things are quiet and no audio is streaming
        if (settings_dirty() && settings_dirty_age_ms() > 3000 &&
            !usb_audio_mic_alt() && !usb_audio_spk_alt()) {
            g_stage = ST_SAVE;
            settings_save();
        }
    }
}
