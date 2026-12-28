/*
 * ECM desktop mic - hardware test firmware (PCB1 + PCB2)
 *
 * Tests: clocks / flash / temperature, I2C bus, TLV320ADC5120 (mic ADC),
 * PCM5102A (DAC), TPA6130A2 (headphone amp), RGB LED, buttons, encoder,
 * and an end-to-end mic -> headphone monitor path.
 *
 * Console: USB CDC serial (any baud rate). Press 'h' for the menu.
 * Works without a PC too: MODE button cycles test modes, encoder = volume,
 * MUTE = mute, encoder push = ADC gain step.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/bootrom.h"
#include "pico/unique_id.h"
#include "pico/stdio_usb.h"
#include "hardware/clocks.h"
#include "hardware/pio.h"
#include "hardware/i2c.h"
#include "hardware/adc.h"
#include "hardware/flash.h"
#include "hardware/sync.h"

#include "i2s.pio.h"

#define FW_VERSION "hwtest 1.5"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ------------------------------------------------------------------ */
/* Pin map (from the PCB1 / PCB2 netlists)                             */
/* ------------------------------------------------------------------ */
#define PIN_I2C_SDA   0
#define PIN_I2C_SCL   1
#define PIN_XSMT      4   /* PCM5102A soft mute, high = play (R21 pull-up) */
#define PIN_I2S_DIN   5   /* to PCM5102A DIN */
#define PIN_I2S_FSYNC 9   /* LRCK / FSYNC */
#define PIN_I2S_BCLK  10
#define PIN_I2S_SDOUT 11  /* from TLV320ADC5120 SDOUT */
#define PIN_ENC_A     18
#define PIN_ENC_B     19
#define PIN_ENC_SW    20
#define PIN_BTN_MUTE  21
#define PIN_BTN_MODE  22
#define PIN_LED_R     23  /* RGB LED, common anode -> active low */
#define PIN_LED_G     24
#define PIN_LED_B     25

#define ADC5120_ADDR  0x4E
#define TPA6130_ADDR  0x60

#define ENC_COUNTS_PER_DETENT 4

/* 61.44 MHz = 1536 MHz VCO / 5 / 5: an exact multiple of 128*48k and 128*96k */
#define SYS_VCO_HZ    1536000000u
#define SYS_PD1       5
#define SYS_PD2       5

static PIO const audio_pio = pio0;
#define SM_TX 0
#define SM_RX 1
static uint off_tx, off_rx;

/* ------------------------------------------------------------------ */
/* Shared state between core0 (UI) and core1 (audio)                   */
/* ------------------------------------------------------------------ */
enum { MODE_SILENCE = 0, MODE_MONITOR, MODE_TONE_L, MODE_TONE_R, MODE_TONE_LR, MODE_METER, MODE_COUNT };
static const char *mode_name[MODE_COUNT] = {
    "silence", "monitor (mic A->L, mic B->R)", "tone 1 kHz LEFT", "tone 1 kHz RIGHT",
    "tone 1 kHz BOTH", "level meter (LED)"
};

static volatile int  g_mode = MODE_MONITOR;
static volatile int  g_audio_hold = 0;
static volatile int  g_audio_held = 0;
static volatile uint32_t g_phase_step;
static volatile int  g_mon_gain_shift = 0;      /* digital monitor gain, 6 dB steps */

#define SINE_LEN 256
static int32_t sine_tab[SINE_LEN];              /* in RAM: core1 never touches flash */

typedef struct {
    volatile uint32_t seq;      /* odd while being written */
    uint32_t frames;
    int32_t  peak[2];
    uint64_t sumsq[2];
    int64_t  sum[2];
    uint32_t stuck_words;       /* words equal to 0x00000000 or 0xFFFFFFFF */
    uint32_t changed_words;     /* words differing from the previous word */
    uint32_t tx_underruns;
} audio_stats_t;
static audio_stats_t g_stats;

static uint32_t g_fs = 48000;
static uint32_t g_bootsel_hold;       /* ms that MUTE + MODE have been held together */

/* ------------------------------------------------------------------ */
/* Small helpers                                                        */
/* ------------------------------------------------------------------ */
static void led_set(bool r, bool g, bool b) {
    gpio_put(PIN_LED_R, !r);
    gpio_put(PIN_LED_G, !g);
    gpio_put(PIN_LED_B, !b);
}

static int i2c_wr(uint8_t addr, uint8_t reg, uint8_t val) {
    uint8_t buf[2] = { reg, val };
    return i2c_write_timeout_us(i2c0, addr, buf, 2, false, 5000) == 2 ? 0 : -1;
}

static int i2c_rd(uint8_t addr, uint8_t reg, uint8_t *val) {
    if (i2c_write_timeout_us(i2c0, addr, &reg, 1, true, 5000) != 1) return -1;
    return i2c_read_timeout_us(i2c0, addr, val, 1, false, 5000) == 1 ? 0 : -1;
}

static bool i2c_present(uint8_t addr) {
    uint8_t d;
    return i2c_read_timeout_us(i2c0, addr, &d, 1, false, 5000) == 1;
}

static double to_dbfs(double v) {
    if (v < 1.0) v = 1.0;
    return 20.0 * log10(v / 8388608.0);
}

/* ------------------------------------------------------------------ */
/* Core1: audio loop (runs from RAM)                                   */
/* ------------------------------------------------------------------ */
static inline int32_t __not_in_flash_func(sat24)(int64_t v) {
    if (v > 8388607) v = 8388607;
    if (v < -8388608) v = -8388608;
    return (int32_t)v;
}

static void __not_in_flash_func(core1_audio)(void) {
    uint32_t phase = 0, prev_word = 0;
    uint32_t frames = 0, stuck = 0, changed = 0, underruns = 0;
    int32_t  peak[2] = {0, 0};
    uint64_t sumsq[2] = {0, 0};
    int64_t  sum[2] = {0, 0};

    for (;;) {
        if (g_audio_hold) {
            g_audio_held = 1;
            while (g_audio_hold) tight_loop_contents();
            g_audio_held = 0;
            frames = stuck = changed = 0;
            peak[0] = peak[1] = 0; sumsq[0] = sumsq[1] = 0; sum[0] = sum[1] = 0;
        }
        if (pio_sm_get_rx_fifo_level(audio_pio, SM_RX) < 2) continue;

        uint32_t w[2];
        w[0] = pio_sm_get(audio_pio, SM_RX);
        w[1] = pio_sm_get(audio_pio, SM_RX);

        int32_t s[2];
        for (int c = 0; c < 2; c++) {
            if (w[c] == 0u || w[c] == 0xFFFFFFFFu) stuck++;
            if (w[c] != prev_word) changed++;
            prev_word = w[c];
            s[c] = ((int32_t)w[c]) >> 8;            /* 24-bit sample */
            int32_t a = s[c] < 0 ? -s[c] : s[c];
            if (a > peak[c]) peak[c] = a;
            sumsq[c] += (uint64_t)((int64_t)s[c] * s[c]);
            sum[c] += s[c];
        }

        int32_t o[2] = {0, 0};
        int mode = g_mode;
        if (mode == MODE_MONITOR) {
            int sh = g_mon_gain_shift;
            o[0] = sat24((int64_t)s[0] << sh);
            o[1] = sat24((int64_t)s[1] << sh);
        } else if (mode == MODE_TONE_L || mode == MODE_TONE_R || mode == MODE_TONE_LR) {
            int32_t t = sine_tab[phase >> 24];
            phase += g_phase_step;
            if (mode != MODE_TONE_R) o[0] = t;
            if (mode != MODE_TONE_L) o[1] = t;
        }

        if (pio_sm_get_tx_fifo_level(audio_pio, SM_TX) == 0) underruns++;
        while (pio_sm_is_tx_fifo_full(audio_pio, SM_TX)) tight_loop_contents();
        pio_sm_put(audio_pio, SM_TX, (uint32_t)o[0] << 8);
        while (pio_sm_is_tx_fifo_full(audio_pio, SM_TX)) tight_loop_contents();
        pio_sm_put(audio_pio, SM_TX, (uint32_t)o[1] << 8);

        if (++frames >= g_fs / 10) {               /* publish every 100 ms */
            g_stats.seq++;
            __dmb();
            g_stats.frames = frames;
            g_stats.peak[0] = peak[0]; g_stats.peak[1] = peak[1];
            g_stats.sumsq[0] = sumsq[0]; g_stats.sumsq[1] = sumsq[1];
            g_stats.sum[0] = sum[0]; g_stats.sum[1] = sum[1];
            g_stats.stuck_words = stuck;
            g_stats.changed_words = changed;
            g_stats.tx_underruns = underruns;
            __dmb();
            g_stats.seq++;
            frames = stuck = changed = underruns = 0;
            peak[0] = peak[1] = 0; sumsq[0] = sumsq[1] = 0; sum[0] = sum[1] = 0;
        }
    }
}

static bool stats_snapshot(audio_stats_t *out) {
    for (int i = 0; i < 100; i++) {
        uint32_t s1 = g_stats.seq;
        if (s1 & 1) { sleep_us(50); continue; }
        __dmb();
        memcpy(out, (const void *)&g_stats, sizeof(*out));
        __dmb();
        if (g_stats.seq == s1) return s1 != 0;
    }
    return false;
}

/* ------------------------------------------------------------------ */
/* I2S PIO setup                                                       */
/* ------------------------------------------------------------------ */
static void i2s_start(uint32_t fs) {
    pio_sm_set_enabled(audio_pio, SM_TX, false);
    pio_sm_set_enabled(audio_pio, SM_RX, false);

    /* TX: clocks + DAC data */
    pio_sm_config c = i2s_out_program_get_default_config(off_tx);
    sm_config_set_out_pins(&c, PIN_I2S_DIN, 1);
    sm_config_set_sideset_pins(&c, PIN_I2S_FSYNC);
    sm_config_set_out_shift(&c, false, true, 32);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
    uint32_t div = clock_get_hz(clk_sys) / (fs * 128u);
    sm_config_set_clkdiv_int_frac8(&c, div, 0);
    pio_sm_init(audio_pio, SM_TX, off_tx + i2s_out_offset_entry_point, &c);
    pio_sm_set_pins_with_mask(audio_pio, SM_TX, 0,
        (1u << PIN_I2S_DIN) | (1u << PIN_I2S_FSYNC) | (1u << PIN_I2S_BCLK));
    pio_sm_set_pindirs_with_mask(audio_pio, SM_TX, ~0u,
        (1u << PIN_I2S_DIN) | (1u << PIN_I2S_FSYNC) | (1u << PIN_I2S_BCLK));

    /* RX: follows the clocks at full speed */
    pio_sm_config r = i2s_in_program_get_default_config(off_rx);
    sm_config_set_in_pins(&r, PIN_I2S_SDOUT);
    sm_config_set_in_shift(&r, false, true, 32);
    sm_config_set_fifo_join(&r, PIO_FIFO_JOIN_RX);
    sm_config_set_clkdiv_int_frac8(&r, 1, 0);
    pio_sm_init(audio_pio, SM_RX, off_rx, &r);
    pio_sm_set_pindirs_with_mask(audio_pio, SM_RX, 0, 1u << PIN_I2S_SDOUT);

    for (int i = 0; i < 8; i++) pio_sm_put(audio_pio, SM_TX, 0);   /* pre-fill */
    pio_enable_sm_mask_in_sync(audio_pio, (1u << SM_TX) | (1u << SM_RX));
}

static void tone_set(uint32_t fs, float dbfs) {
    float amp = 8388607.0f * powf(10.0f, dbfs / 20.0f);
    for (int i = 0; i < SINE_LEN; i++)
        sine_tab[i] = (int32_t)lrintf(amp * sinf(2.0f * (float)M_PI * i / SINE_LEN));
    g_phase_step = (uint32_t)(1000.0 / fs * 4294967296.0);
}

/* ------------------------------------------------------------------ */
/* TLV320ADC5120                                                        */
/* ------------------------------------------------------------------ */
static int g_adc_gain_db = 24;          /* analog PGA gain, 0..42 dB */
static bool g_adc_ok, g_amp_ok;

static int adc5120_set_gain(int db) {
    if (db < 0) db = 0;
    if (db > 42) db = 42;
    g_adc_gain_db = db;
    uint8_t v = (uint8_t)((db * 2) << 1);    /* CH_GAIN[7:1], 0.5 dB steps */
    int e = i2c_wr(ADC5120_ADDR, 0x3D, v);
    e |= i2c_wr(ADC5120_ADDR, 0x42, v);
    return e;
}

static int adc5120_init(void) {
    int e = 0;
    e |= i2c_wr(ADC5120_ADDR, 0x00, 0x00);   /* page 0 */
    e |= i2c_wr(ADC5120_ADDR, 0x01, 0x01);   /* software reset */
    sleep_ms(10);
    e |= i2c_wr(ADC5120_ADDR, 0x02, 0x81);   /* wake, internal AREG (AVDD = 3.3 V) */
    sleep_ms(10);
    e |= i2c_wr(ADC5120_ADDR, 0x07, 0x70);   /* I2S, 32-bit word */
    e |= i2c_wr(ADC5120_ADDR, 0x0B, 0x00);   /* CH1 -> left slot 0 */
    e |= i2c_wr(ADC5120_ADDR, 0x0C, 0x20);   /* CH2 -> right slot 0 */
    e |= i2c_wr(ADC5120_ADDR, 0x3C, 0x04);   /* CH1: mic, differential, AC, 10 kOhm */
    e |= i2c_wr(ADC5120_ADDR, 0x41, 0x04);   /* CH2: same */
    e |= adc5120_set_gain(g_adc_gain_db);
    e |= i2c_wr(ADC5120_ADDR, 0x73, 0xC0);   /* enable input CH1, CH2 */
    e |= i2c_wr(ADC5120_ADDR, 0x74, 0xC0);   /* enable ASI output CH1, CH2 */
    return e;
}

static int adc5120_power(bool on) {
    /* ADC + PLL on, MICBIAS off (capsules are biased by U4 / VBIAS) */
    return i2c_wr(ADC5120_ADDR, 0x75, on ? 0x60 : 0x00);
}

/* ------------------------------------------------------------------ */
/* TPA6130A2                                                            */
/* ------------------------------------------------------------------ */
static int  g_hp_vol = 30;      /* 0..63 (63 = +4 dB, 0 = -59.5 dB) */
static bool g_hp_mute = false;

static int tpa_apply(void) {
    uint8_t v = (uint8_t)(g_hp_vol & 0x3F);
    if (g_hp_mute) v |= 0xC0;
    return i2c_wr(TPA6130_ADDR, 0x02, v);
}

static int tpa_init(void) {
    int e = i2c_wr(TPA6130_ADDR, 0x01, 0xC0);  /* both channels on, stereo, SWS = 0 */
    e |= tpa_apply();
    return e;
}

/* ------------------------------------------------------------------ */
/* Sample-rate change                                                   */
/* ------------------------------------------------------------------ */
static void audio_set_rate(uint32_t fs) {
    g_audio_hold = 1;
    while (!g_audio_held) tight_loop_contents();
    if (g_adc_ok) adc5120_power(false);
    g_fs = fs;
    tone_set(fs, -20.0f);
    i2s_start(fs);
    sleep_ms(5);
    if (g_adc_ok) adc5120_power(true);
    g_audio_hold = 0;
    while (g_audio_held) tight_loop_contents();
}

/* ------------------------------------------------------------------ */
/* Buttons / encoder (polled at 1 kHz from a timer)                    */
/* ------------------------------------------------------------------ */
typedef struct { uint pin; const char *name; uint8_t stable, cnt; } button_t;
static button_t buttons[3] = {
    { PIN_ENC_SW,   "ENC_SW",   1, 0 },
    { PIN_BTN_MUTE, "BTN_MUTE", 1, 0 },
    { PIN_BTN_MODE, "BTN_MODE", 1, 0 },
};
static volatile uint32_t btn_press_evt[3], btn_release_evt[3];
static volatile int32_t  enc_count;
static volatile uint32_t enc_errors;
static volatile int32_t  enc_steps;
static uint8_t enc_state, enc_rest;
static int8_t enc_acc;

static bool input_poll_cb(repeating_timer_t *t) {
    (void)t;
    static const int8_t qdec[16] = { 0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0 };
    uint8_t ab = (uint8_t)((gpio_get(PIN_ENC_A) << 1) | gpio_get(PIN_ENC_B));
    uint8_t idx = (uint8_t)((enc_state << 2) | ab);
    if (((enc_state ^ ab) & 3) == 3) enc_errors++;          /* both lines changed */
    enc_count += qdec[idx];
    enc_state = ab;
    static uint32_t ticks, quiet_until;                     /* ignore rocking while pushed */
    ticks++;
    if (!gpio_get(PIN_ENC_SW)) quiet_until = ticks + 300;
    if ((int32_t)(quiet_until - ticks) > 0) {
        enc_rest = ab;
        enc_acc = 0;
    } else {
        enc_acc += qdec[idx];                     /* detents at rest state and its complement */
        if (ab == enc_rest || ab == (enc_rest ^ 3u)) {
            if (enc_acc >= 2) enc_steps++;
            else if (enc_acc <= -2) enc_steps--;
            enc_acc = 0;
        } else if (enc_acc > 6 || enc_acc < -6) {
            enc_acc = 0;
        }
    }

    for (int i = 0; i < 3; i++) {
        uint8_t lvl = gpio_get(buttons[i].pin);
        if (lvl != buttons[i].stable) {
            if (++buttons[i].cnt >= 20) {                   /* 20 ms debounce */
                buttons[i].stable = lvl;
                buttons[i].cnt = 0;
                if (lvl == 0) btn_press_evt[i]++; else btn_release_evt[i]++;
            }
        } else {
            buttons[i].cnt = 0;
        }
    }
    return true;
}

/* ------------------------------------------------------------------ */
/* Reports                                                              */
/* ------------------------------------------------------------------ */
static uint8_t  g_flash_id[3];
static uint32_t g_flash_bytes;
static char     g_boot_report[1024];

static float read_temp_c(void) {
    adc_select_input(ADC_TEMPERATURE_CHANNEL_NUM);
    uint32_t acc = 0;
    for (int i = 0; i < 16; i++) acc += adc_read();
    float v = (acc / 16.0f) * 3.3f / 4096.0f;
    return 27.0f - (v - 0.706f) / 0.001721f;
}

static void print_status(void) {
    pico_unique_board_id_t id;
    pico_get_unique_board_id(&id);
    printf("\n--- System ---\n");
    printf("firmware      : %s (%s %s)\n", FW_VERSION, __DATE__, __TIME__);
    printf("clk_sys       : %lu Hz   clk_usb: %lu Hz\n",
           (unsigned long)clock_get_hz(clk_sys), (unsigned long)clock_get_hz(clk_usb));
    printf("flash JEDEC   : %02X %02X %02X  -> %lu KB\n", g_flash_id[0], g_flash_id[1],
           g_flash_id[2], (unsigned long)(g_flash_bytes / 1024));
    printf("board id      : ");
    for (int i = 0; i < PICO_UNIQUE_BOARD_ID_SIZE_BYTES; i++) printf("%02X", id.id[i]);
    printf("\nchip temp     : %.1f C\n", read_temp_c());
    printf("sample rate   : %lu Hz\n", (unsigned long)g_fs);
}

static void print_i2c_scan(void) {
    printf("\n--- I2C scan (SDA=GP0, SCL=GP1) ---\n");
    int n = 0;
    for (int a = 0x08; a < 0x78; a++) {
        if (i2c_present((uint8_t)a)) {
            printf("  0x%02X %s\n", a,
                   a == ADC5120_ADDR ? "TLV320ADC5120 (U6)" :
                   a == TPA6130_ADDR ? "TPA6130A2 (U8)" : "unknown");
            n++;
        }
    }
    if (!n) printf("  no devices. Check R13/R14 pull-ups, U6/U8 power and soldering.\n");
    uint8_t v;
    if (i2c_rd(TPA6130_ADDR, 0x04, &v) == 0)
        printf("TPA6130A2 reg4 = 0x%02X (version %u, expect 2)\n", v, v & 0x0F);
}

static void print_adc_regs(void) {
    static const uint8_t regs[] = { 0x02, 0x07, 0x0B, 0x0C, 0x13, 0x15, 0x3C, 0x3D,
                                    0x41, 0x42, 0x73, 0x74, 0x75, 0x76, 0x77 };
    printf("\n--- TLV320ADC5120 registers ---\n");
    for (unsigned i = 0; i < sizeof regs; i++) {
        uint8_t v;
        if (i2c_rd(ADC5120_ADDR, regs[i], &v) == 0) printf("  0x%02X = 0x%02X\n", regs[i], v);
        else printf("  0x%02X = (no ack)\n", regs[i]);
    }
    printf("  0x15 ASI_STS : 0xFF = no clock detected\n");
    printf("  0x76 DEV_STS0: expect 0xC0 (CH1+CH2 powered)\n");
    printf("  0x77 DEV_STS1: expect 0xE0 (active, channels recording)\n");
}

static void print_levels_once(void) {
    audio_stats_t s;
    if (!stats_snapshot(&s) || s.frames == 0) { printf("no audio data yet\n"); return; }
    for (int c = 0; c < 2; c++) {
        double rms = sqrt((double)s.sumsq[c] / s.frames);
        double dc = (double)s.sum[c] / s.frames;
        printf("Mic %c  rms %6.1f dBFS  peak %6.1f dBFS  dc %+7.3f %%FS%s",
               c ? 'B' : 'A', to_dbfs(rms), to_dbfs((double)s.peak[c]),
               dc / 8388608.0 * 100.0, c ? "\n" : "  |  ");
    }
}

static bool run_auto_tests(char *out, size_t len) {
    size_t p = 0;
    bool all_ok = true;
#define REP(...) do { if (p < len) p += (size_t)snprintf(out + p, len - p, __VA_ARGS__); } while (0)

    REP("\n=== Automatic tests ===\n");
    REP("[%s] clk_sys %lu Hz (expect 61440000)\n",
        clock_get_hz(clk_sys) == 61440000u ? "PASS" : "WARN", (unsigned long)clock_get_hz(clk_sys));
    REP("[%s] flash %lu KB (expect 2048)\n", g_flash_bytes == 2u * 1024 * 1024 ? "PASS" : "WARN",
        (unsigned long)(g_flash_bytes / 1024));

    g_adc_ok = i2c_present(ADC5120_ADDR);
    REP("[%s] TLV320ADC5120 answers at 0x4E\n", g_adc_ok ? "PASS" : "FAIL");
    all_ok &= g_adc_ok;

    uint8_t v = 0;
    g_amp_ok = i2c_present(TPA6130_ADDR) && i2c_rd(TPA6130_ADDR, 0x04, &v) == 0;
    REP("[%s] TPA6130A2 answers at 0x60, version %u\n",
        g_amp_ok && (v & 0x0F) == 2 ? "PASS" : "FAIL", v & 0x0F);
    all_ok &= g_amp_ok;

    if (g_amp_ok) {
        uint8_t r1 = 0, r2 = 0;
        i2c_rd(TPA6130_ADDR, 0x01, &r1);
        i2c_rd(TPA6130_ADDR, 0x02, &r2);
        bool ok = (r1 & 0xC1) == 0xC0 && (r2 & 0x3F) == (uint8_t)g_hp_vol;
        REP("[%s] TPA6130A2 control 0x%02X volume 0x%02X (register write/read back)\n",
            ok ? "PASS" : "FAIL", r1, r2);
        all_ok &= ok;
    }

    if (g_adc_ok) {
        uint8_t sts0 = 0, sts1 = 0, asi = 0, gain = 0;
        i2c_rd(ADC5120_ADDR, 0x3D, &gain);
        i2c_rd(ADC5120_ADDR, 0x15, &asi);
        i2c_rd(ADC5120_ADDR, 0x76, &sts0);
        i2c_rd(ADC5120_ADDR, 0x77, &sts1);
        bool gok = gain == (uint8_t)((g_adc_gain_db * 2) << 1);
        REP("[%s] ADC gain register 0x%02X (%d dB)\n", gok ? "PASS" : "FAIL", gain, g_adc_gain_db);
        bool clk = asi != 0xFF;
        REP("[%s] ADC sees BCLK/FSYNC: ASI_STS 0x%02X\n", clk ? "PASS" : "FAIL", asi);
        bool act = (sts1 >> 5) == 7 && (sts0 & 0xC0) == 0xC0;
        REP("[%s] ADC recording: DEV_STS0 0x%02X DEV_STS1 0x%02X (expect C0 / E0)\n",
            act ? "PASS" : "FAIL", sts0, sts1);
        all_ok &= gok && clk && act;
    }

    audio_stats_t s;
    sleep_ms(250);
    if (stats_snapshot(&s) && s.frames) {
        bool data = s.changed_words > s.frames / 4;
        REP("[%s] I2S data from ADC is changing (%lu of %lu words changed, %lu stuck)\n",
            data ? "PASS" : "FAIL", (unsigned long)s.changed_words,
            (unsigned long)(2 * s.frames), (unsigned long)s.stuck_words);
        all_ok &= data;
        REP("[%s] I2S TX underruns in last 100 ms: %lu\n", s.tx_underruns ? "WARN" : "PASS",
            (unsigned long)s.tx_underruns);
        for (int c = 0; c < 2; c++) {
            double rms = sqrt((double)s.sumsq[c] / s.frames);
            REP("[INFO] mic %c: rms %.1f dBFS, peak %.1f dBFS at %d dB gain\n", c ? 'B' : 'A',
                to_dbfs(rms), to_dbfs((double)s.peak[c]), g_adc_gain_db);
        }
    } else {
        REP("[FAIL] no I2S frames received by RP2354 (check GP11 / R12 / U6 SDOUT)\n");
        all_ok = false;
    }

    gpio_set_dir(PIN_XSMT, GPIO_IN);
    bool xsmt_pullup = gpio_get(PIN_XSMT);
    gpio_set_dir(PIN_XSMT, GPIO_OUT);
    gpio_put(PIN_XSMT, 1);
    REP("[%s] XSMT pull-up R21 reads high when released\n", xsmt_pullup ? "PASS" : "FAIL");
    all_ok &= xsmt_pullup;

    REP("Manual checks: 'l' LED, 'k' buttons/encoder, 't' tones, 'o' monitor.\n");
    REP("=== %s ===\n", all_ok ? "ALL AUTOMATIC TESTS PASSED" : "SOME TESTS FAILED");
#undef REP
    return all_ok;
}

static void print_menu(void) {
    printf("\n=== ECM mic %s  (fs %lu Hz, mode: %s) ===\n", FW_VERSION,
           (unsigned long)g_fs, mode_name[g_mode]);
    printf("  a  run automatic tests          s  system status\n");
    printf("  i  I2C scan                     r  ADC register dump\n");
    printf("  l  LED colour test              k  buttons / encoder live test\n");
    printf("  m  mic level meter (live)       t  tone sweep: L, R, both (2 s each)\n");
    printf("  o  monitor mics -> headphones   0  silence\n");
    printf("  + / -  headphone volume         [ / ]  ADC gain -/+ 3 dB\n");
    printf("  u  headphone mute on/off        x  DAC XSMT soft-mute on/off\n");
    printf("  g  monitor digital gain +6 dB (cycles 0..24 dB)\n");
    printf("  f  sample rate 48k / 96k        b  reboot to BOOTSEL (USB drive)\n");
    printf("Buttons: MODE = next mode, MUTE = mute, encoder = volume, push = ADC gain\n");
    printf("Hold MUTE + MODE for 5 s = reboot to BOOTSEL (firmware update)\n");
    printf("Volume %d/63%s, ADC gain %d dB, monitor +%d dB\n", g_hp_vol,
           g_hp_mute ? " (MUTED)" : "", g_adc_gain_db, 6 * g_mon_gain_shift);
}

/* ------------------------------------------------------------------ */
/* Mode handling and LED feedback                                      */
/* ------------------------------------------------------------------ */
static void set_mode(int m) {
    g_mode = m;
    printf("[MODE] %s\n", mode_name[m]);
}

static void update_mode_led(void) {
    static uint32_t last;
    uint32_t now = to_ms_since_boot(get_absolute_time());
    if (now - last < 50) return;
    last = now;
    if (g_bootsel_hold >= 1000) return;          /* handle_inputs drives the LED */
    if (g_hp_mute) { led_set(true, false, false); return; }
    switch (g_mode) {
    case MODE_MONITOR: led_set(false, true, false); break;
    case MODE_TONE_L:  led_set(false, false, true); break;
    case MODE_TONE_R:  led_set(true, false, true); break;
    case MODE_TONE_LR: led_set(false, true, true); break;
    case MODE_METER: {
        audio_stats_t s;
        if (stats_snapshot(&s) && s.frames) {
            int32_t pk = s.peak[0] > s.peak[1] ? s.peak[0] : s.peak[1];
            double db = to_dbfs((double)pk);
            if (db > -6) led_set(true, false, false);
            else if (db > -24) led_set(true, true, false);
            else if (db > -48) led_set(false, true, false);
            else led_set(false, false, false);
        }
        break;
    }
    default: led_set(false, false, false); break;
    }
}

#define BOOTSEL_HOLD_MS 5000

static void enter_bootsel(void) {
    printf("[BOOT] rebooting to BOOTSEL (RP2350 USB drive)\n");
    if (g_amp_ok) i2c_wr(TPA6130_ADDR, 0x02, 0xC0);   /* mute amp: no pop */
    gpio_put(PIN_XSMT, 0);
    led_set(true, true, true);
    sleep_ms(200);
    reset_usb_boot(0, 0);
}

static void handle_inputs(bool verbose) {
    static uint32_t seen_press[3], seen_release[3];
    static int32_t last_detent;
    static bool combo, combo_used;
    static uint32_t combo_start;

    /* MUTE + MODE held 5 s -> BOOTSEL. MUTE/MODE act on release so the combo toggles nothing. */
    uint32_t now = to_ms_since_boot(get_absolute_time());
    bool mute_down = !buttons[1].stable, mode_down = !buttons[2].stable;
    if (mute_down && mode_down) {
        if (!combo) {
            combo = true; combo_used = true; combo_start = now;
            printf("[BOOT] keep holding MUTE + MODE for 5 s to enter BOOTSEL\n");
        }
        g_bootsel_hold = now - combo_start;
        if (g_bootsel_hold >= BOOTSEL_HOLD_MS) enter_bootsel();
        if (g_bootsel_hold >= 1000) {
            uint32_t period = g_bootsel_hold > 3500 ? 100 : g_bootsel_hold > 2000 ? 200 : 400;
            bool on = (now / period) & 1;
            led_set(on, false, on);
        }
    } else {
        combo = false;
        g_bootsel_hold = 0;
        if (!mute_down && !mode_down) combo_used = false;
    }

    for (int i = 0; i < 3; i++) {
        while (seen_press[i] != btn_press_evt[i]) {
            seen_press[i]++;
            if (verbose) printf("[BTN] %s pressed\n", buttons[i].name);
            if (buttons[i].pin == PIN_ENC_SW) {
                int gdb = g_adc_gain_db + 6;
                if (gdb > 42) gdb = 0;
                adc5120_set_gain(gdb);
                printf("[ADC] gain %d dB\n", g_adc_gain_db);
            }
        }
        while (seen_release[i] != btn_release_evt[i]) {
            seen_release[i]++;
            if (verbose) printf("[BTN] %s released\n", buttons[i].name);
            if (combo_used || mute_down || mode_down) continue;
            if (buttons[i].pin == PIN_BTN_MODE) {
                int m = g_mode + 1;
                if (m >= MODE_COUNT) m = MODE_MONITOR;
                set_mode(m);
            } else if (buttons[i].pin == PIN_BTN_MUTE) {
                g_hp_mute = !g_hp_mute;
                tpa_apply();
                printf("[AMP] %s\n", g_hp_mute ? "muted" : "unmuted");
            }
        }
    }
    int32_t cnt = enc_count;
    int32_t det = enc_steps;
    if (!buttons[0].stable) last_detent = det;              /* ignore turns while the knob is held */
    if (det != last_detent) {
        int d = (int)(det - last_detent);
        last_detent = det;
        g_hp_vol += d;
        if (g_hp_vol < 0) g_hp_vol = 0;
        if (g_hp_vol > 63) g_hp_vol = 63;
        tpa_apply();
        printf("[ENC] %+d detent (raw count %ld, errors %lu) -> volume %d/63\n",
               d, (long)cnt, (unsigned long)enc_errors, g_hp_vol);
    }
}

static void led_test(void) {
    static const struct { bool r, g, b; const char *n; } seq[] = {
        {1,0,0,"RED"}, {0,1,0,"GREEN"}, {0,0,1,"BLUE"}, {1,1,0,"YELLOW"},
        {0,1,1,"CYAN"}, {1,0,1,"MAGENTA"}, {1,1,1,"WHITE"}, {0,0,0,"OFF"} };
    printf("\n--- LED test (GP23 R, GP24 G, GP25 B, active low) ---\n");
    for (unsigned i = 0; i < sizeof seq / sizeof seq[0]; i++) {
        printf("  %s\n", seq[i].n);
        led_set(seq[i].r, seq[i].g, seq[i].b);
        sleep_ms(700);
    }
}

static bool key_quit(void) {
    int c = getchar_timeout_us(0);
    return c == 'q' || c == 'Q' || c == 27;
}

static void live_inputs(void) {
    printf("\n--- Buttons / encoder live test (q = quit) ---\n");
    printf("Press MODE, MUTE, encoder push, turn the encoder both ways.\n");
    printf("Raw levels: 1 = released (pull-ups R29..R33)\n");
    uint32_t last = 0;
    while (!key_quit()) {
        handle_inputs(true);
        uint32_t now = to_ms_since_boot(get_absolute_time());
        if (now - last > 1000) {
            last = now;
            printf("  A=%d B=%d SW=%d MUTE=%d MODE=%d count=%ld\n", gpio_get(PIN_ENC_A),
                   gpio_get(PIN_ENC_B), gpio_get(PIN_ENC_SW), gpio_get(PIN_BTN_MUTE),
                   gpio_get(PIN_BTN_MODE), (long)enc_count);
        }
        sleep_ms(5);
    }
}

static void live_meter(void) {
    printf("\n--- Mic level meter, 5 updates/s (q = quit) ---\n");
    printf("Tap or talk into each capsule: mic A = J2 pin 1, mic B = J2 pin 3.\n");
    int prev = g_mode;
    if (prev != MODE_MONITOR) g_mode = MODE_METER;
    while (!key_quit()) {
        handle_inputs(false);
        update_mode_led();
        print_levels_once();
        sleep_ms(200);
    }
    g_mode = prev;
}

static void tone_sweep(void) {
    int prev = g_mode;
    printf("\n--- Tone test, 1 kHz at -20 dBFS, headphone volume %d/63 ---\n", g_hp_vol);
    printf("Listen: LEFT ear only, then RIGHT ear only, then both.\n");
    set_mode(MODE_TONE_L);  sleep_ms(2000);
    set_mode(MODE_TONE_R);  sleep_ms(2000);
    set_mode(MODE_TONE_LR); sleep_ms(2000);
    set_mode(prev);
    printf("If left and right are swapped, note it for the main firmware.\n");
}

/* ------------------------------------------------------------------ */
/* main                                                                 */
/* ------------------------------------------------------------------ */
static void read_flash_info(void) {
    uint8_t tx[4] = { 0x9F, 0, 0, 0 }, rx[4] = { 0 };
    flash_do_cmd(tx, rx, 4);
    memcpy(g_flash_id, rx + 1, 3);
    g_flash_bytes = (rx[3] >= 0x10 && rx[3] <= 0x1F) ? (1u << rx[3]) : 0;
}

int main(void) {
    set_sys_clock_pll(SYS_VCO_HZ, SYS_PD1, SYS_PD2);

    /* LEDs first so the board shows life immediately */
    const uint leds[3] = { PIN_LED_R, PIN_LED_G, PIN_LED_B };
    for (int i = 0; i < 3; i++) {
        gpio_init(leds[i]);
        gpio_put(leds[i], 1);
        gpio_set_dir(leds[i], GPIO_OUT);
    }
    led_set(false, false, true);

    /* Inputs have external pull-ups on PCB2; internal pulls off (RP2350 E9) */
    const uint ins[5] = { PIN_ENC_A, PIN_ENC_B, PIN_ENC_SW, PIN_BTN_MUTE, PIN_BTN_MODE };
    for (int i = 0; i < 5; i++) {
        gpio_init(ins[i]);
        gpio_set_dir(ins[i], GPIO_IN);
        gpio_disable_pulls(ins[i]);
    }
    enc_state = (uint8_t)((gpio_get(PIN_ENC_A) << 1) | gpio_get(PIN_ENC_B));
    enc_rest = enc_state;

    gpio_init(PIN_XSMT);
    gpio_put(PIN_XSMT, 0);                    /* DAC muted until clocks run */
    gpio_set_dir(PIN_XSMT, GPIO_OUT);

    stdio_init_all();

    i2c_init(i2c0, 400 * 1000);
    gpio_set_function(PIN_I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(PIN_I2C_SCL, GPIO_FUNC_I2C);
    gpio_disable_pulls(PIN_I2C_SDA);          /* R13 / R14 on the board */
    gpio_disable_pulls(PIN_I2C_SCL);

    adc_init();
    adc_set_temp_sensor_enabled(true);
    read_flash_info();

    /* PIO I2S */
    off_tx = pio_add_program(audio_pio, &i2s_out_program);
    off_rx = pio_add_program(audio_pio, &i2s_in_program);
    pio_gpio_init(audio_pio, PIN_I2S_DIN);
    pio_gpio_init(audio_pio, PIN_I2S_FSYNC);
    pio_gpio_init(audio_pio, PIN_I2S_BCLK);
    pio_gpio_init(audio_pio, PIN_I2S_SDOUT);
    gpio_disable_pulls(PIN_I2S_SDOUT);
    tone_set(g_fs, -20.0f);

    g_adc_ok = i2c_present(ADC5120_ADDR);
    g_amp_ok = i2c_present(TPA6130_ADDR);
    if (g_adc_ok) adc5120_init();

    i2s_start(g_fs);
    multicore_launch_core1(core1_audio);
    sleep_ms(20);
    gpio_put(PIN_XSMT, 1);                    /* DAC play */
    if (g_adc_ok) adc5120_power(true);
    if (g_amp_ok) tpa_init();
    sleep_ms(800);                            /* let the ADC settle before measuring */

    static repeating_timer_t poll_timer;
    add_repeating_timer_ms(-1, input_poll_cb, NULL, &poll_timer);

    bool ok = run_auto_tests(g_boot_report, sizeof g_boot_report);

    /* boot result on the LED: 3 green blinks = pass, 3 red blinks = fail */
    for (int i = 0; i < 3; i++) {
        led_set(!ok, ok, false); sleep_ms(250);
        led_set(false, false, false); sleep_ms(250);
    }

    bool was_connected = false;
    for (;;) {
        bool conn = stdio_usb_connected();
        if (conn && !was_connected) {
            sleep_ms(300);
            printf("%s", g_boot_report);
            print_menu();
        }
        was_connected = conn;

        handle_inputs(true);
        update_mode_led();

        int c = getchar_timeout_us(1000);
        if (c == PICO_ERROR_TIMEOUT) continue;
        switch (c) {
        case 'h': case '?': case '\r': case '\n': print_menu(); break;
        case 'a': run_auto_tests(g_boot_report, sizeof g_boot_report); printf("%s", g_boot_report); break;
        case 's': print_status(); break;
        case 'i': print_i2c_scan(); break;
        case 'r': print_adc_regs(); break;
        case 'l': led_test(); break;
        case 'k': live_inputs(); break;
        case 'm': live_meter(); break;
        case 't': tone_sweep(); break;
        case 'o': set_mode(MODE_MONITOR); break;
        case '0': set_mode(MODE_SILENCE); break;
        case '+': case '=':
            if (g_hp_vol < 63) g_hp_vol++;
            tpa_apply(); printf("[AMP] volume %d/63\n", g_hp_vol); break;
        case '-': case '_':
            if (g_hp_vol > 0) g_hp_vol--;
            tpa_apply(); printf("[AMP] volume %d/63\n", g_hp_vol); break;
        case 'u':
            g_hp_mute = !g_hp_mute; tpa_apply();
            printf("[AMP] %s\n", g_hp_mute ? "muted" : "unmuted"); break;
        case '[': adc5120_set_gain(g_adc_gain_db - 3); printf("[ADC] gain %d dB\n", g_adc_gain_db); break;
        case ']': adc5120_set_gain(g_adc_gain_db + 3); printf("[ADC] gain %d dB\n", g_adc_gain_db); break;
        case 'g':
            g_mon_gain_shift = (g_mon_gain_shift + 1) % 5;
            printf("[MON] digital gain +%d dB\n", 6 * g_mon_gain_shift); break;
        case 'x': {
            bool on = !gpio_get_out_level(PIN_XSMT);
            gpio_put(PIN_XSMT, on);
            printf("[DAC] XSMT %s\n", on ? "high (playing)" : "low (soft mute)");
            break;
        }
        case 'f':
            audio_set_rate(g_fs == 48000 ? 96000 : 48000);
            printf("[I2S] sample rate %lu Hz (BCLK %lu Hz)\n", (unsigned long)g_fs,
                   (unsigned long)(g_fs * 64));
            break;
        case 'b':
            enter_bootsel();
            break;
        default: break;
        }
    }
}
