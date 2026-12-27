#include "codec.h"
#include "board_pins.h"
#include "pico/stdlib.h"
#include "hardware/i2c.h"

static int wr(uint8_t addr, uint8_t reg, uint8_t val) {
    uint8_t b[2] = { reg, val };
    return i2c_write_timeout_us(i2c0, addr, b, 2, false, 5000) == 2 ? 0 : -1;
}

int codec_read(uint8_t addr, uint8_t reg, uint8_t *val) {
    if (i2c_write_timeout_us(i2c0, addr, &reg, 1, true, 5000) != 1) return -1;
    return i2c_read_timeout_us(i2c0, addr, val, 1, false, 5000) == 1 ? 0 : -1;
}

bool codec_present(uint8_t addr) {
    uint8_t d;
    return i2c_read_timeout_us(i2c0, addr, &d, 1, false, 5000) == 1;
}

void codec_i2c_init(void) {
    i2c_init(i2c0, 400 * 1000);
    gpio_set_function(PIN_I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(PIN_I2C_SCL, GPIO_FUNC_I2C);
    gpio_disable_pulls(PIN_I2C_SDA);   // R13 / R14 on the board
    gpio_disable_pulls(PIN_I2C_SCL);
}

/* ---------------- TLV320ADC5120 ---------------- */

int adc_init(void) {
    int e = 0;
    e |= wr(ADC5120_ADDR, 0x00, 0x00);   // page 0
    e |= wr(ADC5120_ADDR, 0x01, 0x01);   // software reset
    sleep_ms(10);
    e |= wr(ADC5120_ADDR, 0x02, 0x81);   // wake, internal AREG (AVDD = 3.3 V)
    sleep_ms(10);
    e |= wr(ADC5120_ADDR, 0x07, 0x70);   // I2S, 32-bit word
    e |= wr(ADC5120_ADDR, 0x0B, 0x00);   // CH1 -> left slot 0
    e |= wr(ADC5120_ADDR, 0x0C, 0x20);   // CH2 -> right slot 0
    e |= wr(ADC5120_ADDR, 0x3C, 0x04);   // CH1: mic, differential, AC coupled, 10 kOhm
    e |= wr(ADC5120_ADDR, 0x41, 0x04);   // CH2: same
    e |= wr(ADC5120_ADDR, 0x73, 0xC0);   // input CH1 + CH2 on
    e |= wr(ADC5120_ADDR, 0x74, 0xC0);   // ASI output CH1 + CH2 on
    return e;
}

int adc_power(bool on) {
    return wr(ADC5120_ADDR, 0x75, on ? 0x60 : 0x00);
}

int adc_set_pga(int db) {
    if (db < 0) db = 0;
    if (db > 42) db = 42;
    uint8_t v = (uint8_t)((db * 2) << 1);   // CH_GAIN[7:1], 0.5 dB steps
    return wr(ADC5120_ADDR, 0x3D, v) | wr(ADC5120_ADDR, 0x42, v);
}

int adc_set_dvol(int ch, int half_db) {
    // CHx_DVOL: 0 = mute, 1 = -100 dB ... 0xC9 = 0 dB ... 0xFF = +27 dB
    int v = 0xC9 + half_db;
    if (half_db < -200) v = 0;
    if (v > 0xFF) v = 0xFF;
    if (v < 0) v = 0;
    return wr(ADC5120_ADDR, ch ? 0x43 : 0x3E, (uint8_t)v);
}

/* ---------------- TPA6130A2 ---------------- */

int amp_init(void) {
    return wr(TPA6130_ADDR, 0x01, 0xC0);  // both channels on, stereo, SWS = 0
}

int amp_set(int vol, bool mute) {
    if (vol < 0) vol = 0;
    if (vol > 63) vol = 63;
    uint8_t v = (uint8_t)vol;
    if (mute) v |= 0xC0;
    return wr(TPA6130_ADDR, 0x02, v);
}
