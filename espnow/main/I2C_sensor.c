/*
 * i2c_sensors.c  –  I2C bus, MAX30102 (heart-rate proxy) and LIS3DH (accelerometer)
 *
 * All sensor state is kept as module-level statics.  Other translation units
 * access it exclusively through the getter functions declared in i2c_sensors.h.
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

/* ── Shared state ─────────────────────────────────────────────────── */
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
 * ══════════════════════════════════════════════════════════════════ */

static esp_err_t max30102_write_register(i2c_master_bus_handle_t bus,
                                          uint8_t reg, uint8_t value)
{
    i2c_master_dev_handle_t dev;
    i2c_device_config_t dcfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = MAX30102_ADDR,
        .scl_speed_hz    = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dcfg, &dev));
    uint8_t data[2] = {reg, value};
    return i2c_master_transmit(dev, data, sizeof(data), I2C_MASTER_TIMEOUT_MS);
}

static esp_err_t max30102_read_fifo(i2c_master_bus_handle_t bus)
{
    i2c_master_dev_handle_t dev;
    i2c_device_config_t dcfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = MAX30102_ADDR,
        .scl_speed_hz    = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dcfg, &dev));

    uint8_t reg  = MAX30102_REG_FIFO_DATA;
    uint8_t data[6];
    esp_err_t err = i2c_master_transmit_receive(dev, &reg, 1, data,
                                                 sizeof(data),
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
    max30102_write_register(bus, MAX30102_REG_MODE_CONFIG, 0x03); /* SpO2 mode */
    max30102_write_register(bus, MAX30102_REG_SPO2_CONFIG, 0x27);
    max30102_write_register(bus, MAX30102_REG_LED1_PA,     0x24);
    max30102_write_register(bus, MAX30102_REG_LED2_PA,     0x24);
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_LOGI(TAG, "MAX30102 initialised");
}

/* ══════════════════════════════════════════════════════════════════
 * LIS3DH helpers
 * ══════════════════════════════════════════════════════════════════ */

static esp_err_t lis3dh_init(i2c_master_bus_handle_t bus)
{
    i2c_master_dev_handle_t dev;
    i2c_device_config_t dcfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = LIS3DH_ADDR,
        .scl_speed_hz    = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dcfg, &dev));
    uint8_t data[2] = {LIS3DH_REG_CTRL1, 0x57}; /* 100 Hz, all axes */
    return i2c_master_transmit(dev, data, sizeof(data), I2C_MASTER_TIMEOUT_MS);
}

static esp_err_t lis3dh_read_accel(i2c_master_bus_handle_t bus)
{
    i2c_master_dev_handle_t dev;
    i2c_device_config_t dcfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = LIS3DH_ADDR,
        .scl_speed_hz    = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dcfg, &dev));

    uint8_t reg  = LIS3DH_REG_OUT_X_L | 0x80; /* auto-increment */
    uint8_t data[6];
    esp_err_t err = i2c_master_transmit_receive(dev, &reg, 1, data,
                                                 sizeof(data),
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
    i2c_master_bus_handle_t bus = (i2c_master_bus_handle_t)pvParameter;
    /* max30102_sensor_init() already called from main before task start */
    while (1) {
        max30102_read_fifo(bus);
        vTaskDelay(pdMS_TO_TICKS(50)); /* 20 Hz */
    }
}

void accel_task(void *pvParameter)
{
    i2c_master_bus_handle_t bus = (i2c_master_bus_handle_t)pvParameter;
    lis3dh_init(bus);
    vTaskDelay(pdMS_TO_TICKS(100));
    while (1) {
        lis3dh_read_accel(bus);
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