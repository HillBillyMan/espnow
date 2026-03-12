/*
 * i2c_sensors.h  –  I2C bus + MAX30102 (heart-rate/SpO2) + LIS3DH (accelerometer)
 *
 * Exposes:
 *   • I2C master bus initialisation
 *   • MAX30102 configuration and FIFO reader
 *   • LIS3DH configuration and axis reader
 *   • FreeRTOS task entry points (sensor_task, accel_task)
 *   • Thread-safe getters for every shared measurement
 *
 * Hardware mapping
 * ────────────────
 *   I2C SDA  → GPIO 47
 *   I2C SCL  → GPIO 48
 *   MAX30102  → 0x57  (IR + RED FIFO)
 *   LIS3DH    → 0x18  (X / Y / Z @ 100 Hz)
 */
#ifndef I2C_SENSOR_H
#define I2C_SENSOR_H

#include <stdint.h>
#include <stdbool.h>
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Number of IR samples kept in the rolling buffer for HR% estimation  */
#define HR_SAMPLE_COUNT  10

/* ── Bus ──────────────────────────────────────────────────────────── */

/**
 * @brief  Create and configure the shared I2C master bus (I2C_NUM_0).
 * @param[out] out_handle  Populated with the new bus handle.
 */
void i2c_sensors_bus_init(i2c_master_bus_handle_t *out_handle);

/* ── MAX30102 ─────────────────────────────────────────────────────── */

/**
 * @brief  Write the four MAX30102 configuration registers and wait 100 ms
 *         for the sensor to stabilise.  Call before starting sensor_task.
 */
void max30102_sensor_init(i2c_master_bus_handle_t bus);

/**
 * @brief  FreeRTOS task: reads MAX30102 FIFO at 20 Hz.
 *         Pass the i2c_master_bus_handle_t as pvParameter.
 */
void sensor_task(void *pvParameter);

/* ── LIS3DH ───────────────────────────────────────────────────────── */

/**
 * @brief  FreeRTOS task: initialises LIS3DH then reads XYZ at 20 Hz.
 *         Pass the i2c_master_bus_handle_t as pvParameter.
 */
void accel_task(void *pvParameter);

/* ── State getters (safe to call from any task) ───────────────────── */

/** Latest raw IR value from the MAX30102 FIFO.                        */
uint32_t i2c_sensors_get_ir(void);

/** Latest raw RED value from the MAX30102 FIFO.                       */
uint32_t i2c_sensors_get_red(void);

/**
 * @brief  Mean of the last HR_SAMPLE_COUNT raw IR readings.
 *         Useful for signal-quality diagnostics.
 */
float i2c_sensors_get_avg_ir(void);

/**
 * @brief  Latest 4-beat averaged BPM from the SparkFun/Maxim PBA algorithm.
 *         Returns 0 until at least 4 valid beats have been detected.
 */
int i2c_sensors_get_bpm(void);

/**
 * @brief  Latest accelerometer readings.
 * @param[out] x, y, z  Raw 16-bit signed counts from LIS3DH.
 */
void i2c_sensors_get_accel(int16_t *x, int16_t *y, int16_t *z);

/**
 * @brief  Calibrated baseline accelerometer readings (set by
 *         i2c_sensors_calibrate_baseline).
 * @param[out] bx, by, bz  Baseline counts.
 */
void i2c_sensors_get_base_accel(int16_t *bx, int16_t *by, int16_t *bz);

/**
 * @brief  Sample the current accelerometer 10 times over 1 s and record
 *         the mean as the resting baseline.  Call once from trigger_task
 *         after a short startup delay.
 */
void i2c_sensors_calibrate_baseline(void);

#endif /* I2C_SENSORS_H */