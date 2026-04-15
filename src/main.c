#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_log.h"

// --- Pin config (adjust to your wiring) ---
#define I2C_SDA_IO          8
#define I2C_SCL_IO          9
#define I2C_FREQ_HZ         400000

// BME280 I2C address: 0x76 (SDO->GND) or 0x77 (SDO->VCC)
#define BME280_ADDR         0x76

// BME280 registers
#define REG_CHIP_ID         0xD0
#define REG_RESET           0xE0
#define REG_CTRL_HUM        0xF2
#define REG_CTRL_MEAS       0xF4
#define REG_CONFIG          0xF5
#define REG_DATA            0xF7    // 8 bytes: press[3] temp[3] hum[2]
#define REG_CALIB_00        0x88    // 26 bytes
#define REG_CALIB_26        0xE1    // 7 bytes

#define QUEUE_LENGTH        10

static const char *TAG = "BME280";

// -------------------------------------------------------
// Types
// -------------------------------------------------------

typedef struct {
    float temperature;  // °C
    float pressure;     // hPa
    float humidity;     // %RH
} bme280_data_t;

typedef struct {
    uint16_t dig_T1;
    int16_t  dig_T2, dig_T3;
    uint16_t dig_P1;
    int16_t  dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;
    uint8_t  dig_H1, dig_H3;
    int16_t  dig_H2, dig_H4, dig_H5;
    int8_t   dig_H6;
} bme280_calib_t;

// -------------------------------------------------------
// Globals
// -------------------------------------------------------

static i2c_master_dev_handle_t s_bme280;
static bme280_calib_t          s_calib;
static QueueHandle_t           s_queue;

// -------------------------------------------------------
// I2C helpers
// -------------------------------------------------------

static esp_err_t bme280_read(uint8_t reg, uint8_t *buf, size_t len)
{
    return i2c_master_transmit_receive(s_bme280, &reg, 1, buf, len, pdMS_TO_TICKS(100));
}

static esp_err_t bme280_write(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(s_bme280, buf, 2, pdMS_TO_TICKS(100));
}

// -------------------------------------------------------
// BME280 calibration
// -------------------------------------------------------

static void bme280_load_calib(void)
{
    uint8_t c[26];
    bme280_read(REG_CALIB_00, c, 26);

    s_calib.dig_T1 = (uint16_t)(c[1]  << 8 | c[0]);
    s_calib.dig_T2 = (int16_t) (c[3]  << 8 | c[2]);
    s_calib.dig_T3 = (int16_t) (c[5]  << 8 | c[4]);
    s_calib.dig_P1 = (uint16_t)(c[7]  << 8 | c[6]);
    s_calib.dig_P2 = (int16_t) (c[9]  << 8 | c[8]);
    s_calib.dig_P3 = (int16_t) (c[11] << 8 | c[10]);
    s_calib.dig_P4 = (int16_t) (c[13] << 8 | c[12]);
    s_calib.dig_P5 = (int16_t) (c[15] << 8 | c[14]);
    s_calib.dig_P6 = (int16_t) (c[17] << 8 | c[16]);
    s_calib.dig_P7 = (int16_t) (c[19] << 8 | c[18]);
    s_calib.dig_P8 = (int16_t) (c[21] << 8 | c[20]);
    s_calib.dig_P9 = (int16_t) (c[23] << 8 | c[22]);
    s_calib.dig_H1 = c[25];

    uint8_t h[7];
    bme280_read(REG_CALIB_26, h, 7);
    s_calib.dig_H2 = (int16_t)(h[1] << 8 | h[0]);
    s_calib.dig_H3 = h[2];
    s_calib.dig_H4 = (int16_t)(h[3] << 4 | (h[4] & 0x0F));
    s_calib.dig_H5 = (int16_t)(h[5] << 4 | (h[4] >> 4));
    s_calib.dig_H6 = (int8_t)h[6];
}

// -------------------------------------------------------
// BME280 compensation (from datasheet §4.2.3)
// -------------------------------------------------------

static void bme280_compensate(const uint8_t *raw, bme280_data_t *out)
{
    int32_t adc_P = (int32_t)((raw[0] << 12) | (raw[1] << 4) | (raw[2] >> 4));
    int32_t adc_T = (int32_t)((raw[3] << 12) | (raw[4] << 4) | (raw[5] >> 4));
    int32_t adc_H = (int32_t)((raw[6] << 8)  |  raw[7]);

    // Temperature
    int32_t v1 = ((((adc_T >> 3) - ((int32_t)s_calib.dig_T1 << 1))) * s_calib.dig_T2) >> 11;
    int32_t v2 = (((((adc_T >> 4) - (int32_t)s_calib.dig_T1) *
                    ((adc_T >> 4) - (int32_t)s_calib.dig_T1)) >> 12) * s_calib.dig_T3) >> 14;
    int32_t t_fine = v1 + v2;
    out->temperature = (float)((t_fine * 5 + 128) >> 8) / 100.0f;

    // Pressure
    int64_t p1 = (int64_t)t_fine - 128000;
    int64_t p2 = p1 * p1 * (int64_t)s_calib.dig_P6;
    p2 += (p1 * (int64_t)s_calib.dig_P5) << 17;
    p2 += ((int64_t)s_calib.dig_P4) << 35;
    p1  = ((p1 * p1 * (int64_t)s_calib.dig_P3) >> 8) + ((p1 * (int64_t)s_calib.dig_P2) << 12);
    p1  = (((int64_t)1 << 47) + p1) * (int64_t)s_calib.dig_P1 >> 33;
    if (p1 == 0) {
        out->pressure = 0.0f;
    } else {
        int64_t p = 1048576 - adc_P;
        p  = (((p << 31) - p2) * 3125) / p1;
        p1 = ((int64_t)s_calib.dig_P9 * (p >> 13) * (p >> 13)) >> 25;
        p2 = ((int64_t)s_calib.dig_P8 * p) >> 19;
        p  = ((p + p1 + p2) >> 8) + ((int64_t)s_calib.dig_P7 << 4);
        out->pressure = (float)p / 25600.0f;
    }

    // Humidity
    int32_t h = t_fine - 76800;
    h  = (((adc_H << 14) - ((int32_t)s_calib.dig_H4 << 20) - ((int32_t)s_calib.dig_H5 * h)) + 16384) >> 15;
    h *= (((((h * s_calib.dig_H6) >> 10) * (((h * s_calib.dig_H3) >> 11) + 32768)) >> 10) + 2097152);
    h  = (h * s_calib.dig_H2 + 8192) >> 14;
    h -= ((((h >> 15) * (h >> 15)) >> 7) * s_calib.dig_H1) >> 4;
    h  = h < 0 ? 0 : (h > 419430400 ? 419430400 : h);
    out->humidity = (float)(h >> 12) / 1024.0f;
}

// -------------------------------------------------------
// BME280 init
// -------------------------------------------------------

static esp_err_t bme280_init(i2c_master_bus_handle_t bus)
{
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = BME280_ADDR,
        .scl_speed_hz    = I2C_FREQ_HZ,
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus, &cfg, &s_bme280), TAG, "add device");

    uint8_t chip_id;
    ESP_RETURN_ON_ERROR(bme280_read(REG_CHIP_ID, &chip_id, 1), TAG, "read chip_id");
    if (chip_id != 0x60) {
        ESP_LOGE(TAG, "Wrong chip ID 0x%02X (expected 0x60)", chip_id);
        return ESP_ERR_NOT_FOUND;
    }

    bme280_write(REG_RESET, 0xB6);         // soft reset
    vTaskDelay(pdMS_TO_TICKS(10));

    bme280_load_calib();

    bme280_write(REG_CTRL_HUM,  0x01);     // humidity oversampling x1
    bme280_write(REG_CTRL_MEAS, 0x57);     // temp x2, press x16, normal mode
    bme280_write(REG_CONFIG,    0x10);     // t_sb=62.5ms, filter coeff=4

    ESP_LOGI(TAG, "BME280 ready (chip_id=0x%02X)", chip_id);
    return ESP_OK;
}

// -------------------------------------------------------
// Tasks
// -------------------------------------------------------

static void sensor_task(void *arg)
{
    uint8_t       raw[8];
    bme280_data_t data;

    while (1) {
        if (bme280_read(REG_DATA, raw, 8) == ESP_OK) {
            bme280_compensate(raw, &data);
            if (xQueueSend(s_queue, &data, 0) != pdTRUE) {
                ESP_LOGW(TAG, "Queue full — sample dropped");
            }
        } else {
            ESP_LOGE(TAG, "I2C read failed");
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

static void print_task(void *arg)
{
    bme280_data_t data;

    while (1) {
        if (xQueueReceive(s_queue, &data, portMAX_DELAY) == pdTRUE) {
            ESP_LOGI(TAG, "Temp: %.2f °C | Press: %.2f hPa | Hum: %.2f %%",
                     data.temperature, data.pressure, data.humidity);
        }
    }
}

// -------------------------------------------------------
// Entry point
// -------------------------------------------------------

void app_main(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .clk_source               = I2C_CLK_SRC_DEFAULT,
        .i2c_port                 = I2C_NUM_0,
        .sda_io_num               = I2C_SDA_IO,
        .scl_io_num               = I2C_SCL_IO,
        .glitch_ignore_cnt        = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_master_new_bus(&bus_cfg, &bus));

    ESP_ERROR_CHECK(bme280_init(bus));

    s_queue = xQueueCreate(QUEUE_LENGTH, sizeof(bme280_data_t));
    configASSERT(s_queue);

    xTaskCreate(sensor_task, "bme280_sensor", 4096, NULL, 5, NULL);
    xTaskCreate(print_task,  "bme280_print",  4096, NULL, 4, NULL);
}
