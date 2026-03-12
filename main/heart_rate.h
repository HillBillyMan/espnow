// heart_rate.h — SparkFun/Maxim PBA beat detector (ESP-IDF, pure C)
#pragma once
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// Reset internal state; call once at startup (e.g., in app_main()).
void hr_init(void);

// Feed one IR sample (18-bit typical from MAX30102) with a timestamp in ms.
// Returns true if a beat was detected and the averaged BPM was updated.
bool hr_process_sample(uint32_t ir_sample, uint32_t now_ms);

// Get the latest 4-sample averaged BPM (0 until stabilized).
int  hr_get_bpm(void);

#ifdef __cplusplus
}
#endif