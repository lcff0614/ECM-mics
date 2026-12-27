// TLV320ADC5120 (mic ADC) and TPA6130A2 (headphone amp) over I2C0.
#pragma once
#include <stdbool.h>
#include <stdint.h>

void codec_i2c_init(void);
bool codec_present(uint8_t addr);
int  codec_read(uint8_t addr, uint8_t reg, uint8_t *val);

// TLV320ADC5120
int  adc_init(void);                  // reset + I2S 32-bit, CH1 -> left, CH2 -> right
int  adc_power(bool on);              // ADC + PLL (MICBIAS stays off, capsules use VBIAS)
int  adc_set_pga(int db);             // analog gain 0..42 dB, both channels
int  adc_set_dvol(int ch, int half_db); // digital volume, 0.5 dB steps, -200..+54; below -200 = mute

// TPA6130A2
int  amp_init(void);
int  amp_set(int vol, bool mute);     // vol 0..63 (63 = +4 dB, 0 = -59.5 dB)
