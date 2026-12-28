// WebUSB configuration channel: a page in Chrome / Edge talks to the vendor interface.
// Text protocol, one command per line; the device answers with one JSON object per line.
//   get                      -> {"t":"cfg",...}
//   set <key> <int>          -> {"t":"cfg",...}   (keys: see the table in webcfg.c)
//   meter 1|0                -> {"t":"m",...} 20 times a second while on
//   match reset|apply        -> forget the A/B estimate | move it into the capsule trims
//   save                     -> write settings to flash now (or when recording stops)
//   defaults                 -> DSP settings back to defaults
#pragma once
#include <stdint.h>

void webcfg_task(uint32_t now_ms);

// provided by main.c
void app_params_changed(void);      // apply gain / headphone / monitor / trims, mark settings dirty
