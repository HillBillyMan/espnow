/*
 * gas_sensor.h  –  MQ-2 gas sensor (LPG / smoke proxy via ADC)
 *
 * The MQ-2 output voltage is read on ADC_CHANNEL_0 (GPIO 1).
 * Rs/Ro ratio is converted to ppm using the log–log curve:
 *
 *   ppm = 10 ^ (A × log10(Rs/Ro) + B)
 *
 * with A = -0.45, B = 2.95 (calibrated for LPG / smoke proxy).
 *
 * Usage
 * ─────
 *   1. Create an ADC unit handle in main (ADC_UNIT_1, 12-bit, 12 dB atten).
 *   2. Call gas_sensor_init(handle) once to register the channel.
 *   3. Call gas_sensor_read_ppm() from any task to obtain the latest reading.
 */
#ifndef GAS_SENSOR_H
#define GAS_SENSOR_H

#include "esp_adc/adc_oneshot.h"

/* Relay trigger threshold – matches the reference firmware value.          */
#define GAS_PPM_THRESHOLD  1000.0f

/**
 * @brief  Configure the MQ-2 ADC channel on the supplied unit handle.
 *         The ADC unit must already be created with adc_oneshot_new_unit().
 * @param  handle  Shared ADC_UNIT_1 handle created in main.
 */
void gas_sensor_init(adc_oneshot_unit_handle_t handle);

/**
 * @brief  Read the MQ-2 output and return a gas concentration in ppm.
 *         Assumes gas_sensor_init() has already been called.
 * @return  Estimated gas concentration in parts-per-million.
 */
float gas_sensor_read_ppm(void);

#endif /* GAS_SENSOR_H */