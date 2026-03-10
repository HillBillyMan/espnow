/*
 * i2c_sensors.c  –  I2C bus, MAX30102 (heart-rate proxy) and LIS3DH (accelerometer)
 *
 * All sensor state is kept as module-level statics.  Other translation units
 * access it exclusively through the getter functions declared in i2c_sensors.h.
 *
 * FIX – i2c_master_bus_add_device() memory leak
 * ──────────────────────────────────────────────
 * The original code called i2c_master_bus_add_device() inside every helper
 * function (max30102_write_register, max30102_read_fifo, lis3dh_read_accel,
 * lis3dh_init).  Because those helpers are called from 20 Hz task loops the
 * device-handle pool was exhausted within ~2 minutes, producing:
 *
 *   E i2c.master: i2c_master_bus_add_device(1107): no memory for i2c master device
 *   ESP_ERR_NO_MEM → abort() → reboot
 *
 * The fix is straightforward: create each device handle exactly ONCE during
 * the relevant init function and store it as a module-level static.  All read
 * helpers then use the pre-created handle directly without touching the
 * allocator on every call.
 *
 *   s_max30102_dev  – created in max30102_sensor_init(), used by every
 *                     max30102_write_register() and max30102_read_fifo() call.
 *
 *   s_lis3dh_dev    – created in lis3dh_init(), used by every
 *                     lis3dh_read_accel() call.
 */

#include "I2C_sensor.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_err.h"

static const char *TAG = "i2c_sensors";

/* ── I2C bus config ───────────────────────────────────────────────── */
#define I2C_MASTER_TIMEOUT_MS  1000
#define I2C_SDA_GPIO           GPIO_NUM_47
#define I2C_SCL_GPIO           GPIO_NUM_48

/* ── MAX30102 register map ────────────────────────────────────────── */
#define MAX30102_ADDR             0x57
#define MAX30102_REG_MODE_CONFIG  0x09
#define MAX30102_REG_SPO2_CONFIG  0x0A
#define MAX30102_REG_LED1_PA      0x0C
#define MAX30102_REG_LED2_PA      0x0D
#define MAX30102_REG_FIFO_DATA    0x07

/* ── LIS3DH register map ──────────────────────────────────────────── */
#define LIS3DH_ADDR          0x18
#define LIS3DH_REG_CTRL1     0x20
#define LIS3DH_REG_OUT_X_L   0x28

/* ── Persistent device handles (created once, reused forever) ─────── */
static i2c_master_dev_handle_t s_max30102_dev = NULL;
static i2c_master_dev_handle_t s_lis3dh_dev   = NULL;

/* ── Shared sensor state ──────────────────────────────────────────── */
static uint32_t s_ir_value  = 0;
static uint32_t s_red_value = 0;
static uint32_t s_hr_samples[HR_SAMPLE_COUNT];
static int      s_hr_index  = 0;

static int16_t s_accel_x = 0, s_accel_y = 0, s_accel_z = 0;
static int16_t s_base_x  = 0, s_base_y  = 0, s_base_z  = 0;

/* ══════════════════════════════════════════════════════════════════
 * I2C bus
 * ══════════════════════════════════════════════════════════════════ */

void i2c_sensors_bus_init(i2c_master_bus_handle_t *out_handle)
{
    i2c_master_bus_config_t cfg = {
        .i2c_port             = I2C_NUM_0,
        .sda_io_num           = I2C_SDA_GPIO,
        .scl_io_num           = I2C_SCL_GPIO,
        .clk_source           = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt    = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&cfg, out_handle));
    ESP_LOGI(TAG, "I2C bus initialised (SDA=%d SCL=%d)",
             I2C_SDA_GPIO, I2C_SCL_GPIO);
}

/* ══════════════════════════════════════════════════════════════════
 * MAX30102 helpers
 *
 * s_max30102_dev must be valid (created by max30102_sensor_init)
 * before either helper is called.
 * ══════════════════════════════════════════════════════════════════ */

static esp_err_t max30102_write_register(uint8_t reg, uint8_t value)
{
    uint8_t data[2] = {reg, value};
    return i2c_master_transmit(s_max30102_dev, data, sizeof(data),
                               I2C_MASTER_TIMEOUT_MS);
}

static esp_err_t max30102_read_fifo(void)
{
    uint8_t reg  = MAX30102_REG_FIFO_DATA;
    uint8_t data[6];
    esp_err_t err = i2c_master_transmit_receive(s_max30102_dev,
                                                 &reg, 1,
                                                 data, sizeof(data),
                                                 I2C_MASTER_TIMEOUT_MS);
    if (err != ESP_OK) return err;

    s_ir_value  = ((uint32_t)data[0] << 16) | ((uint32_t)data[1] << 8) | data[2];
    s_red_value = ((uint32_t)data[3] << 16) | ((uint32_t)data[4] << 8) | data[5];

    s_hr_samples[s_hr_index] = s_ir_value;
    s_hr_index = (s_hr_index + 1) % HR_SAMPLE_COUNT;
    return ESP_OK;
}

void max30102_sensor_init(i2c_master_bus_handle_t bus)
{
    /* Create the device handle once – reused by every subsequent call. */
    i2c_device_config_t dcfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = MAX30102_ADDR,
        .scl_speed_hz    = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dcfg, &s_max30102_dev));

    max30102_write_register(MAX30102_REG_MODE_CONFIG, 0x03); /* SpO2 mode */
    max30102_write_register(MAX30102_REG_SPO2_CONFIG, 0x27);
    max30102_write_register(MAX30102_REG_LED1_PA,     0x24);
    max30102_write_register(MAX30102_REG_LED2_PA,     0x24);
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_LOGI(TAG, "MAX30102 initialised");
}

/* ══════════════════════════════════════════════════════════════════
 * LIS3DH helpers
 *
 * s_lis3dh_dev is created inside lis3dh_init(), which is called
 * once from accel_task() before the read loop begins.
 * ══════════════════════════════════════════════════════════════════ */

static esp_err_t lis3dh_init(i2c_master_bus_handle_t bus)
{
    /* Create the device handle once – reused by every subsequent call. */
    i2c_device_config_t dcfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = LIS3DH_ADDR,
        .scl_speed_hz    = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dcfg, &s_lis3dh_dev));

    uint8_t data[2] = {LIS3DH_REG_CTRL1, 0x57}; /* 100 Hz, all axes */
    return i2c_master_transmit(s_lis3dh_dev, data, sizeof(data),
                               I2C_MASTER_TIMEOUT_MS);
}

static esp_err_t lis3dh_read_accel(void)
{
    uint8_t reg  = LIS3DH_REG_OUT_X_L | 0x80; /* auto-increment */
    uint8_t data[6];
    esp_err_t err = i2c_master_transmit_receive(s_lis3dh_dev,
                                                 &reg, 1,
                                                 data, sizeof(data),
                                                 I2C_MASTER_TIMEOUT_MS);
    if (err != ESP_OK) return err;

    s_accel_x = (int16_t)((data[1] << 8) | data[0]);
    s_accel_y = (int16_t)((data[3] << 8) | data[2]);
    s_accel_z = (int16_t)((data[5] << 8) | data[4]);
    return ESP_OK;
}

/* ══════════════════════════════════════════════════════════════════
 * FreeRTOS tasks
 * ══════════════════════════════════════════════════════════════════ */

void sensor_task(void *pvParameter)
{
    /* max30102_sensor_init() (and therefore s_max30102_dev) is already
     * set up by app_main before this task is created.                  */
    (void)pvParameter;
    while (1) {
        max30102_read_fifo();
        vTaskDelay(pdMS_TO_TICKS(50)); /* 20 Hz */
    }
}

void accel_task(void *pvParameter)
{
    i2c_master_bus_handle_t bus = (i2c_master_bus_handle_t)pvParameter;
    /* lis3dh_init() creates s_lis3dh_dev exactly once here.            */
    ESP_ERROR_CHECK(lis3dh_init(bus));
    vTaskDelay(pdMS_TO_TICKS(100));
    while (1) {
        lis3dh_read_accel();
        vTaskDelay(pdMS_TO_TICKS(50)); /* 20 Hz */
    }
}

/* ══════════════════════════════════════════════════════════════════
 * Public state getters
 * ══════════════════════════════════════════════════════════════════ */

uint32_t i2c_sensors_get_ir(void)  { return s_ir_value;  }
uint32_t i2c_sensors_get_red(void) { return s_red_value; }

float i2c_sensors_get_avg_ir(void)
{
    uint64_t sum = 0;
    for (int i = 0; i < HR_SAMPLE_COUNT; i++) sum += s_hr_samples[i];
    return (float)sum / HR_SAMPLE_COUNT;
}

void i2c_sensors_get_accel(int16_t *x, int16_t *y, int16_t *z)
{
    if (x) *x = s_accel_x;
    if (y) *y = s_accel_y;
    if (z) *z = s_accel_z;
}

void i2c_sensors_get_base_accel(int16_t *bx, int16_t *by, int16_t *bz)
{
    if (bx) *bx = s_base_x;
    if (by) *by = s_base_y;
    if (bz) *bz = s_base_z;
}

void i2c_sensors_calibrate_baseline(void)
{
    int32_t sx = 0, sy = 0, sz = 0;
    for (int i = 0; i < 10; i++) {
        sx += s_accel_x;
        sy += s_accel_y;
        sz += s_accel_z;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    s_base_x = (int16_t)(sx / 10);
    s_base_y = (int16_t)(sy / 10);
    s_base_z = (int16_t)(sz / 10);
    ESP_LOGI(TAG, "Accel baseline: X=%d  Y=%d  Z=%d",
             s_base_x, s_base_y, s_base_z);
}