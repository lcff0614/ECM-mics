// Pin map of the ECM desktop mic (PCB1 + PCB2), read from the PCB netlists.
#pragma once

#define PIN_I2C_SDA   0
#define PIN_I2C_SCL   1
#define PIN_XSMT      4   // PCM5102A soft mute, high = play (R21 pull-up)
#define PIN_I2S_DIN   5   // to PCM5102A DIN
#define PIN_I2S_FSYNC 9   // LRCK / FSYNC (side-set base)
#define PIN_I2S_BCLK  10
#define PIN_I2S_SDOUT 11  // from TLV320ADC5120 SDOUT
#define PIN_ENC_A     18
#define PIN_ENC_B     19
#define PIN_ENC_SW    20
#define PIN_BTN_MUTE  21
#define PIN_BTN_MODE  22
#define PIN_LED_R     23  // RGB LED, common anode -> active low
#define PIN_LED_G     24
#define PIN_LED_B     25

#define ADC5120_ADDR  0x4E
#define TPA6130_ADDR  0x60
