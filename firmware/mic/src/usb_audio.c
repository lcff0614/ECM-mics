#include <string.h>
#include "tusb.h"
#include "usb_descriptors.h"
#include "usb_audio.h"
#include "audio_io.h"
#include "usb_log.h"
#include "crash.h"
#include "hardware/structs/usb.h"
#include "hardware/sync.h"
#include "pico/time.h"
#include "dsp.h"

static const uint32_t sample_rates[] = { 48000, 96000 };
#define N_RATES TU_ARRAY_SIZE(sample_rates)

#define SPK_VOL_MIN  (-60 * 256)
#define SPK_VOL_MAX  0
#define MIC_VOL_MIN  (-40 * 256)
#define MIC_VOL_MAX  (12 * 256)
#define VOL_RES      128          // 0.5 dB

usb_fu_state_t g_fu;

static uint32_t cur_rate = 48000;
static volatile bool rate_req, ctrl_changed;
static uint8_t spk_alt, mic_alt;
static bool spk_primed;

uint8_t  usb_audio_mic_alt(void) { return mic_alt; }
uint8_t  usb_audio_spk_alt(void) { return spk_alt; }
uint32_t usb_audio_cur_rate(void) { return cur_rate; }

bool usb_audio_take_rate_request(uint32_t *fs) {
    if (!rate_req) return false;
    rate_req = false;
    *fs = cur_rate;
    return true;
}

bool usb_audio_take_ctrl_change(void) {
    if (!ctrl_changed) return false;
    ctrl_changed = false;
    return true;
}

/* ------------------------------------------------------------------ */
/* Capture DSP: capture ring (core1) -> DSP -> out ring -> USB            */
/* Runs whether or not the host records, so meters and the A/B match     */
/* estimator keep working.                                              */
/* ------------------------------------------------------------------ */
#define OUT_RING_FRAMES 2048u
static int32_t out_buf[OUT_RING_FRAMES * 2];
static uint32_t out_wr, out_rd;
static int32_t dsp_in[256 * 2], dsp_out[256 * 2];
usb_dsp_stat_t g_dsp_stat;
static uint32_t load_busy_us, load_t0, load_hot;

static void out_flush(void) { out_rd = out_wr; }

void usb_audio_dsp_reset(uint32_t fs) {
    dsp_init(fs);
    cap_flush();
    out_flush();
}

void usb_audio_dsp_task(void) {
    const uint32_t h = dsp_hop();
    uint32_t now = time_us_32();
    if (!load_t0) load_t0 = now;
    for (int iter = 0; iter < 8 && cap_available() >= h; iter++) {
        if (OUT_RING_FRAMES - (out_wr - out_rd) < h) {
            if (!mic_alt) out_flush();
            else { g_dsp_stat.out_overflows++; out_flush(); }
        }
        uint32_t t0 = time_us_32();
        cap_read(dsp_in, h);
        dsp_process(dsp_in, dsp_out);
        for (uint32_t i = 0; i < h; i++) {
            uint32_t k = ((out_wr + i) & (OUT_RING_FRAMES - 1)) * 2;
            out_buf[k] = dsp_out[2 * i];
            out_buf[k + 1] = dsp_out[2 * i + 1];
        }
        out_wr += h;
        load_busy_us += time_us_32() - t0;
        g_dsp_stat.blocks++;
    }
    now = time_us_32();
    if (now - load_t0 >= 500000) {               // DSP share of real time, every 0.5 s
        uint32_t pct = (uint32_t)(((uint64_t)load_busy_us * 100u) / (now - load_t0));
        g_dsp_stat.load_pct = (uint8_t)(pct > 255 ? 255 : pct);
        if (g_dsp_stat.load_pct > g_dsp_stat.load_max) g_dsp_stat.load_max = g_dsp_stat.load_pct;
        // more than 85 % for a whole second: the noise reduction is the heavy part, drop it
        if (pct > 85) {
            if (++load_hot >= 2 && g_dsp_cfg.nr) { g_dsp_cfg.nr = 0; g_dsp_stat.overload = 1; }
        } else load_hot = 0;
        load_busy_us = 0;
        load_t0 = now;
    }
}

/* ------------------------------------------------------------------ */
/* Pumps                                                                */
/* ------------------------------------------------------------------ */
#define PUMP_FRAMES 64
static int32_t lr_tmp[PUMP_FRAMES * 2];
static uint8_t byte_tmp[PUMP_FRAMES * 2 * 4];

static void pump_capture(void) {
    if (!mic_alt) { out_flush(); return; }
    tu_fifo_t *ff = tud_audio_get_ep_in_ff();
    if (!ff) return;
    const uint32_t fb = mic_alt == 1 ? 4u : 6u;
    for (int iter = 0; iter < 8; iter++) {
        uint32_t space = tu_fifo_remaining(ff) / fb;
        uint32_t n = out_wr - out_rd;
        if (n > space) n = space;
        if (n > PUMP_FRAMES) n = PUMP_FRAMES;
        if (!n) break;
        for (uint32_t i = 0; i < n; i++) {
            uint32_t k = ((out_rd + i) & (OUT_RING_FRAMES - 1)) * 2;
            lr_tmp[2 * i] = out_buf[k];
            lr_tmp[2 * i + 1] = out_buf[k + 1];
        }
        out_rd += n;
        uint8_t *p = byte_tmp;
        for (uint32_t i = 0; i < 2 * n; i++) {
            int32_t s = lr_tmp[i];
            if (mic_alt == 1) {
                int32_t v = (s + 128) >> 8;          // round 24 -> 16 bit
                if (v > 32767) v = 32767;
                *p++ = (uint8_t)v; *p++ = (uint8_t)(v >> 8);
            } else {
                *p++ = (uint8_t)s; *p++ = (uint8_t)(s >> 8); *p++ = (uint8_t)(s >> 16);
            }
        }
        tud_audio_write(byte_tmp, (uint16_t)(n * fb));
    }
}

static void pump_playback(void) {
    if (!spk_alt) return;
    tu_fifo_t *ff = tud_audio_get_ep_out_ff();
    if (!ff) return;
    const uint32_t fb = spk_alt == 1 ? 4u : 6u;
    if (!spk_primed) {
        // let the EP FIFO fill to the feedback set-point before we start pulling
        if (tud_audio_available() < tu_fifo_depth(ff) / 2) return;
        spk_primed = true;
    }
    const uint32_t target = (audio_io_rate() / 1000u) * 2u;    // keep ~2 ms in the ring
    uint32_t lvl = play_level();
    while (lvl < target) {
        uint32_t n = target - lvl;
        uint32_t avail = tud_audio_available() / fb;
        if (n > avail) n = avail;
        if (n > PUMP_FRAMES) n = PUMP_FRAMES;
        if (!n) break;
        tud_audio_read(byte_tmp, (uint16_t)(n * fb));
        const uint8_t *p = byte_tmp;
        for (uint32_t i = 0; i < 2 * n; i++) {
            if (spk_alt == 1) {
                int16_t v = (int16_t)(p[0] | (p[1] << 8));
                lr_tmp[i] = (int32_t)v << 8;
                p += 2;
            } else {
                int32_t v = (int32_t)((uint32_t)p[0] << 8 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 24) >> 8;
                lr_tmp[i] = v;
                p += 3;
            }
        }
        play_write(lr_tmp, n);
        lvl += n;
    }
}

void usb_audio_task(void) {
    pump_capture();
    pump_playback();
}

/* ------------------------------------------------------------------ */
/* Interface (alt setting) callbacks                                    */
/* ------------------------------------------------------------------ */
static void set_alt(uint8_t itf, uint8_t alt) {
    uint32_t st = g_stage;
    g_stage = ST_CB_ALT;
    ulog(UEV_ALT, itf, alt, 0, 0);
    if (itf == ITF_NUM_AUDIO_STREAMING_MIC) {
        mic_alt = alt;
        out_flush();
    } else if (itf == ITF_NUM_AUDIO_STREAMING_SPK) {
        spk_alt = alt;
        spk_primed = false;
        play_flush();
    }
    g_stage = st;
}

bool tud_audio_set_itf_cb(uint8_t rhport, tusb_control_request_t const *p_request) {
    (void)rhport;
    set_alt(tu_u16_low(tu_le16toh(p_request->wIndex)), tu_u16_low(tu_le16toh(p_request->wValue)));
    return true;
}

/* Work-around for TinyUSB on RP2040/RP2350 (TUP_DCD_EDPT_ISO_ALLOC): when a stream stops,
   the isochronous endpoints are not closed, so a buffer that was armed for the host stays
   marked AVAILABLE in the USB controller. When the stream starts again, the driver arms the
   buffer once more and the DCD panics ("ep 81 was already available") -> HardFault.
   FL Studio's ASIO open (start, stop, set rate, start) triggers this every time.
   Disarm the stream's endpoints in hardware as soon as the stream stops. */
static void iso_ep_disarm(uint8_t itf) {
    uint32_t irq = save_and_disable_interrupts();
    if (itf == ITF_NUM_AUDIO_STREAMING_MIC) {
        usb_dpram->ep_buf_ctrl[EPNUM_AUDIO_IN & 0x0F].in = 0;
    } else if (itf == ITF_NUM_AUDIO_STREAMING_SPK) {
        usb_dpram->ep_buf_ctrl[EPNUM_AUDIO_OUT & 0x0F].out = 0;
        usb_dpram->ep_buf_ctrl[EPNUM_AUDIO_FB & 0x0F].in = 0;
    }
    restore_interrupts(irq);
}

bool tud_audio_set_itf_close_EP_cb(uint8_t rhport, tusb_control_request_t const *p_request) {
    (void)rhport;
    uint8_t itf = tu_u16_low(tu_le16toh(p_request->wIndex));
    uint8_t alt = tu_u16_low(tu_le16toh(p_request->wValue));
    iso_ep_disarm(itf);
    if (alt == 0) set_alt(itf, 0);
    return true;
}

void tud_mount_cb(void) { ulog(UEV_MOUNT, 0, 0, 0, 0); }
void tud_suspend_cb(bool remote_wakeup_en) { (void)remote_wakeup_en; ulog(UEV_SUSPEND, 0, 0, 0, 0); }
void tud_resume_cb(void) { ulog(UEV_RESUME, 0, 0, 0, 0); }

void tud_umount_cb(void) {
    ulog(UEV_UMOUNT, 0, 0, 0, 0);
    mic_alt = 0;
    spk_alt = 0;
}

void tud_audio_feedback_params_cb(uint8_t func_id, uint8_t alt_itf, audio_feedback_params_t *feedback_param) {
    (void)func_id;
    (void)alt_itf;
    ulog(UEV_FEEDBACK, alt_itf, 0, 0, (int32_t)cur_rate);
    feedback_param->method = AUDIO_FEEDBACK_METHOD_FIFO_COUNT;
    feedback_param->sample_freq = cur_rate;
}

/* ------------------------------------------------------------------ */
/* Entity requests                                                      */
/* ------------------------------------------------------------------ */
static bool clock_get(uint8_t rhport, audio_control_request_t const *req) {
    ulog(UEV_CLK_GET, req->bControlSelector, req->bRequest, 0, (int32_t)cur_rate);
    if (req->bControlSelector == AUDIO_CS_CTRL_SAM_FREQ) {
        if (req->bRequest == AUDIO_CS_REQ_CUR) {
            audio_control_cur_4_t cur = { (int32_t)tu_htole32(cur_rate) };
            return tud_audio_buffer_and_schedule_control_xfer(rhport, (tusb_control_request_t const *)req, &cur, sizeof cur);
        }
        if (req->bRequest == AUDIO_CS_REQ_RANGE) {
            audio_control_range_4_n_t(N_RATES) range = { .wNumSubRanges = tu_htole16(N_RATES) };
            for (uint8_t i = 0; i < N_RATES; i++) {
                range.subrange[i].bMin = (int32_t)sample_rates[i];
                range.subrange[i].bMax = (int32_t)sample_rates[i];
                range.subrange[i].bRes = 0;
            }
            return tud_audio_buffer_and_schedule_control_xfer(rhport, (tusb_control_request_t const *)req, &range, sizeof range);
        }
    } else if (req->bControlSelector == AUDIO_CS_CTRL_CLK_VALID && req->bRequest == AUDIO_CS_REQ_CUR) {
        audio_control_cur_1_t valid = { .bCur = 1 };
        return tud_audio_buffer_and_schedule_control_xfer(rhport, (tusb_control_request_t const *)req, &valid, sizeof valid);
    }
    return false;
}

static bool clock_set(audio_control_request_t const *req, uint8_t const *buf) {
    TU_VERIFY(req->bRequest == AUDIO_CS_REQ_CUR);
    if (req->bControlSelector != AUDIO_CS_CTRL_SAM_FREQ) return false;
    TU_VERIFY(req->wLength == sizeof(audio_control_cur_4_t));
    uint32_t fs = (uint32_t)((audio_control_cur_4_t const *)buf)->bCur;
    for (uint8_t i = 0; i < N_RATES; i++) {
        if (sample_rates[i] == fs) {
            ulog(UEV_CLK_SET, 1, 0, 0, (int32_t)fs);
            cur_rate = fs;
            rate_req = true;
            return true;
        }
    }
    ulog(UEV_CLK_SET, 0, 0, 0, (int32_t)fs);
    return false;
}

static bool fu_get(uint8_t rhport, audio_control_request_t const *req, bool spk) {
    uint8_t ch = req->bChannelNumber;
    ulog(UEV_FU_GET, req->bEntityID, req->bControlSelector, ch, req->bRequest);
    TU_VERIFY(ch < 3);
    if (req->bControlSelector == AUDIO_FU_CTRL_MUTE && req->bRequest == AUDIO_CS_REQ_CUR) {
        audio_control_cur_1_t m = { .bCur = spk ? g_fu.spk_mute[ch] : g_fu.mic_mute[ch] };
        return tud_audio_buffer_and_schedule_control_xfer(rhport, (tusb_control_request_t const *)req, &m, sizeof m);
    }
    if (req->bControlSelector == AUDIO_FU_CTRL_VOLUME) {
        if (req->bRequest == AUDIO_CS_REQ_RANGE) {
            audio_control_range_2_n_t(1) r = {
                .wNumSubRanges = tu_htole16(1),
                .subrange[0] = { .bMin = tu_htole16(spk ? SPK_VOL_MIN : MIC_VOL_MIN),
                                 .bMax = tu_htole16(spk ? SPK_VOL_MAX : MIC_VOL_MAX),
                                 .bRes = tu_htole16(VOL_RES) }
            };
            return tud_audio_buffer_and_schedule_control_xfer(rhport, (tusb_control_request_t const *)req, &r, sizeof r);
        }
        if (req->bRequest == AUDIO_CS_REQ_CUR) {
            audio_control_cur_2_t v = { .bCur = tu_htole16(spk ? g_fu.spk_vol[ch] : g_fu.mic_vol[ch]) };
            return tud_audio_buffer_and_schedule_control_xfer(rhport, (tusb_control_request_t const *)req, &v, sizeof v);
        }
    }
    return false;
}

static bool fu_set(audio_control_request_t const *req, uint8_t const *buf, bool spk) {
    uint8_t ch = req->bChannelNumber;
    TU_VERIFY(ch < 3);
    TU_VERIFY(req->bRequest == AUDIO_CS_REQ_CUR);
    if (req->bControlSelector == AUDIO_FU_CTRL_MUTE) {
        TU_VERIFY(req->wLength == sizeof(audio_control_cur_1_t));
        int8_t m = (int8_t)((audio_control_cur_1_t const *)buf)->bCur;
        ulog(UEV_FU_SET, req->bEntityID, req->bControlSelector, ch, m);
        if (spk) g_fu.spk_mute[ch] = m; else g_fu.mic_mute[ch] = m;
        ctrl_changed = true;
        return true;
    }
    if (req->bControlSelector == AUDIO_FU_CTRL_VOLUME) {
        TU_VERIFY(req->wLength == sizeof(audio_control_cur_2_t));
        int32_t v = (int16_t)((audio_control_cur_2_t const *)buf)->bCur;
        ulog(UEV_FU_SET, req->bEntityID, req->bControlSelector, ch, v);
        int32_t lo = spk ? SPK_VOL_MIN : MIC_VOL_MIN, hi = spk ? SPK_VOL_MAX : MIC_VOL_MAX;
        if (v < lo) v = lo;
        if (v > hi) v = hi;
        if (spk) g_fu.spk_vol[ch] = (int16_t)v; else g_fu.mic_vol[ch] = (int16_t)v;
        ctrl_changed = true;
        return true;
    }
    return false;
}

bool tud_audio_get_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request) {
    audio_control_request_t const *req = (audio_control_request_t const *)p_request;
    bool ok;
    uint32_t st = g_stage;
    g_stage = ST_CB_REQ;
    switch (req->bEntityID) {
    case UAC2_ENTITY_CLOCK:            ok = clock_get(rhport, req); break;
    case UAC2_ENTITY_SPK_FEATURE_UNIT: ok = fu_get(rhport, req, true); break;
    case UAC2_ENTITY_MIC_FEATURE_UNIT: ok = fu_get(rhport, req, false); break;
    default: ok = false; break;
    }
    if (!ok) ulog(UEV_REQ_STALL, req->bEntityID, req->bControlSelector, req->bRequest, 0);
    g_stage = st;
    return ok;
}

bool tud_audio_set_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request, uint8_t *buf) {
    (void)rhport;
    audio_control_request_t const *req = (audio_control_request_t const *)p_request;
    bool ok;
    uint32_t st = g_stage;
    g_stage = ST_CB_REQ;
    switch (req->bEntityID) {
    case UAC2_ENTITY_CLOCK:            ok = clock_set(req, buf); break;
    case UAC2_ENTITY_SPK_FEATURE_UNIT: ok = fu_set(req, buf, true); break;
    case UAC2_ENTITY_MIC_FEATURE_UNIT: ok = fu_set(req, buf, false); break;
    default: ok = false; break;
    }
    if (!ok) ulog(UEV_REQ_STALL, req->bEntityID, req->bControlSelector, (uint8_t)(0x80 | req->bRequest), 0);
    g_stage = st;
    return ok;
}
