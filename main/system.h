/*
 * system.h  –  Battery monitor, relay driver, and alert/trigger logic
 *
 * Battery monitor
 * ───────────────
 *   Reads a resistor-divider (R1 = 150 kΩ, R2 = 100 kΩ) on ADC_CHANNEL_9
 *   (GPIO 10) to measure a 2S Li-ion pack (6.0 V – 8.4 V).
 *
 * Relay driver
 * ────────────
 *   GPIO 21, active-HIGH, auto-off after RELAY_ON_TIME_MS via a FreeRTOS
 *   software timer.  A RELAY_DEBOUNCE_MS guard prevents re-triggering too
 *   quickly.
 *
 * Alert / trigger task
 * ────────────────────
 *   Runs at 10 Hz.  Fires the relay when:
 *     • Real BPM exceeds HR_HIGH_BPM_THRESHOLD or drops below HR_LOW_BPM_THRESHOLD, OR
 *     • Gas PPM exceeds GAS_PPM_THRESHOLD (defined in gas_sensor.h), OR
 *     • Accelerometer delta exceeds its threshold for 3 consecutive cycles.
 */
#ifndef SYSTEM_H
#define SYSTEM_H

#include <stdbool.h>
#include "esp_adc/adc_oneshot.h"

/* ── Relay config ─────────────────────────────────────────────────── */
#define RELAY_ON_TIME_MS    5000   /* relay stays on for this long (ms) */
#define RELAY_DEBOUNCE_MS   3000   /* minimum ms between relay triggers  */

/* ── Alert thresholds ─────────────────────────────────────────────── */
#define HR_HIGH_BPM_THRESHOLD         160    /* relay fires if BPM exceeds this   */
#define HR_LOW_BPM_THRESHOLD           40    /* relay fires if BPM falls below this (must be > 0) */
#define ACCEL_X_THRESHOLD             720
#define ACCEL_Y_THRESHOLD             720
#define ACCEL_Z_THRESHOLD             1000

/* ══════════════════════════════════════════════════════════════════
 * Battery
 * ══════════════════════════════════════════════════════════════════ */

/**
 * @brief  Configure the battery ADC channel on the supplied unit handle.
 *         The ADC unit must already be created with adc_oneshot_new_unit().
 * @param  handle  Shared ADC_UNIT_1 handle created in main.
 */
void battery_init(adc_oneshot_unit_handle_t handle);

/** @return  Battery terminal voltage in Volts (after divider correction). */
float battery_read_voltage(void);

/** @return  State-of-charge estimate as a 0–100 % float. */
float battery_read_percentage(void);

/* ══════════════════════════════════════════════════════════════════
 * Relay
 * ══════════════════════════════════════════════════════════════════ */

/**
 * @brief  Configure GPIO 21 as output and create the auto-off software timer.
 *         Call once from app_main before starting any tasks.
 */
void relay_init(void);

/**
 * @brief  Assert the relay (GPIO 21 HIGH) and start the auto-off timer.
 *         Respects the debounce guard; safe to call from any task.
 */
void relay_trigger(void);

/** @return  true while the relay output is asserted. */
bool relay_is_active(void);

/* ══════════════════════════════════════════════════════════════════
 * Alert / trigger task
 * ══════════════════════════════════════════════════════════════════ */

/**
 * @brief  FreeRTOS task: monitors heart-rate proxy and accelerometer delta;
 *         calls relay_trigger() on alert.
 *
 *         Startup sequence:
 *           1. Delays 2 s to allow I2C sensor tasks to populate readings.
 *           2. Calls i2c_sensors_calibrate_baseline() to record resting accel.
 *           3. Enters the 10 Hz monitoring loop.
 *
 *         pvParameter is unused; pass NULL.
 */
void trigger_task(void *pvParameter);

#endif /* SYSTEM_H */