#pragma once

#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/portmacro.h"
#include "esp_log.h"

#include <math.h>
#include <stdint.h>

// ============================================================================
// MS5611 COMMANDS
// ============================================================================
static SemaphoreHandle_t ms5611_mutex = NULL;

#define MS5611_ADDR              0x77

#define MS5611_CMD_RESET         0x1E

// OSR = 4096
#define MS5611_CMD_CONV_D1       0x48
#define MS5611_CMD_CONV_D2       0x58

#define MS5611_CMD_ADC_READ      0x00
#define MS5611_CMD_PROM_READ     0xA0

// ============================================================================
// GLOBALS
// ============================================================================

static const char *TAG_MS5611 = "MS5611";

volatile float ms5611_altitude_m = 0.0f;

portMUX_TYPE ms5611_altitude_mux = portMUX_INITIALIZER_UNLOCKED;

// ============================================================================
// DEVICE STRUCT
// ============================================================================

typedef struct
{
    i2c_master_dev_handle_t dev;

    uint16_t calib[7];

} ms5611_t;

// ============================================================================
// LOW LEVEL
// ============================================================================

static esp_err_t ms5611_write_cmd(ms5611_t *sensor, uint8_t cmd)
{
    return i2c_master_transmit(
        sensor->dev,
        &cmd,
        1,
        pdMS_TO_TICKS(100)
    );
}

// ----------------------------------------------------------------------------

static esp_err_t ms5611_read_prom(ms5611_t *sensor)
{
    for (int i = 0; i < 7; i++)
    {
        uint8_t cmd = MS5611_CMD_PROM_READ + (i * 2);

        uint8_t buf[2] = {0};

        esp_err_t ret = i2c_master_transmit_receive(
            sensor->dev,
            &cmd,
            1,
            buf,
            2,
            pdMS_TO_TICKS(100)
        );

        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG_MS5611, "PROM read failed: %s", esp_err_to_name(ret));
            return ret;
        }

        sensor->calib[i] =
            ((uint16_t)buf[0] << 8) |
             (uint16_t)buf[1];
    }

    ESP_LOGI(TAG_MS5611,
             "PROM: C1=%u C2=%u C3=%u C4=%u C5=%u C6=%u",
             sensor->calib[1],
             sensor->calib[2],
             sensor->calib[3],
             sensor->calib[4],
             sensor->calib[5],
             sensor->calib[6]);

    return ESP_OK;
}

// ----------------------------------------------------------------------------

static esp_err_t ms5611_read_adc(ms5611_t *sensor, uint32_t *adc)
{
    uint8_t cmd = MS5611_CMD_ADC_READ;

    uint8_t buf[3] = {0};

    esp_err_t ret = i2c_master_transmit_receive(
        sensor->dev,
        &cmd,
        1,
        buf,
        3,
        pdMS_TO_TICKS(100)
    );

    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG_MS5611, "ADC read failed: %s", esp_err_to_name(ret));
        return ret;
    }

    *adc =
        ((uint32_t)buf[0] << 16) |
        ((uint32_t)buf[1] << 8 ) |
         (uint32_t)buf[2];

    return ESP_OK;
}

// ============================================================================
// INIT
// ============================================================================

static esp_err_t ms5611_init(ms5611_t *sensor,
                             i2c_master_bus_handle_t bus)
{
    i2c_device_config_t dev_cfg = {};

    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address  = MS5611_ADDR;
    dev_cfg.scl_speed_hz    = 400000;

    esp_err_t ret = i2c_master_bus_add_device(
        bus,
        &dev_cfg,
        &sensor->dev
    );

    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG_MS5611,
                 "Failed adding device: %s",
                 esp_err_to_name(ret));

        return ret;
    }

    ret = ms5611_write_cmd(sensor, MS5611_CMD_RESET);

    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG_MS5611,
                 "Reset failed: %s",
                 esp_err_to_name(ret));

        return ret;
    }

    vTaskDelay(pdMS_TO_TICKS(20));

    ret = ms5611_read_prom(sensor);

    ms5611_mutex = xSemaphoreCreateMutex();
    
    ESP_LOGI(TAG_MS5611, "MS5611 initialized");
    return ESP_OK;
}

// ============================================================================
// READ SENSOR
// ============================================================================
static esp_err_t ms5611_read(ms5611_t *sensor,
                             double *pressure_hPa,
                             double *temperature_C)
{
    esp_err_t ret;
    uint32_t D1 = 0;
    uint32_t D2 = 0;

    ret = ms5611_write_cmd(sensor, MS5611_CMD_CONV_D1);
    if (ret != ESP_OK) return ret;
    vTaskDelay(pdMS_TO_TICKS(15));
    ret = ms5611_read_adc(sensor, &D1);
    if (ret != ESP_OK) return ret;

    ret = ms5611_write_cmd(sensor, MS5611_CMD_CONV_D2);
    if (ret != ESP_OK) return ret;
    vTaskDelay(pdMS_TO_TICKS(15));
    ret = ms5611_read_adc(sensor, &D2);
    if (ret != ESP_OK) return ret;

    // Primera orden
    int32_t dT =
        (int32_t)D2 - ((int32_t)sensor->calib[5] << 8);

    int32_t TEMP =
        2000 + (int32_t)(((int64_t)dT * sensor->calib[6]) >> 23);

    int64_t OFF =
        ((int64_t)sensor->calib[2] << 16) +
        (((int64_t)sensor->calib[4] * dT) >> 7);

    int64_t SENS =
        ((int64_t)sensor->calib[1] << 15) +
        (((int64_t)sensor->calib[3] * dT) >> 8);

    // Segunda orden — bug de overflow corregido con cast explícito
    int64_t T2    = 0;
    int64_t OFF2  = 0;
    int64_t SENS2 = 0;

    if (TEMP < 2000)
    {
        int64_t t1 = (int64_t)(TEMP - 2000) * (TEMP - 2000); // cast antes de multiplicar

        T2    = ((int64_t)dT * dT) >> 31;
        OFF2  = (5 * t1) >> 1;
        SENS2 = (5 * t1) >> 2;

        if (TEMP < -1500)
        {
            int64_t t2 = (int64_t)(TEMP + 1500) * (TEMP + 1500);

            OFF2  += 7 * t2;
            SENS2 += (11 * t2) >> 1;
        }

        TEMP -= (int32_t)T2;
        OFF  -= OFF2;
        SENS -= SENS2;
    }

// Reemplaza la línea de P:
int64_t P_raw = (((int64_t)D1 * SENS) >> 21) - OFF;
int32_t P     = (int32_t)(P_raw >> 15);

    *temperature_C = TEMP / 100.0;
    *pressure_hPa  = P    / 100.0;

    ESP_LOGI(TAG_MS5611,
             "Temp: %.2f C | Pressure: %.2f hPa",
             *temperature_C, *pressure_hPa);
ESP_LOGI(TAG_MS5611, "D1=%lu D2=%lu", (unsigned long)D1, (unsigned long)D2);
ESP_LOGI(TAG_MS5611, "C1=%u C2=%u C3=%u C4=%u C5=%u C6=%u",
         sensor->calib[1], sensor->calib[2], sensor->calib[3],
         sensor->calib[4], sensor->calib[5], sensor->calib[6]);
    return ESP_OK;
}

// ============================================================================
// ALTITUDE
// ============================================================================

static double ms5611_calculate_altitude(double pressure_hPa,
                                        double sea_level_hPa)
{
    return 44330.0 *
           (1.0 - pow(pressure_hPa / sea_level_hPa, 0.1903));
}

// ============================================================================
// TASK
// ============================================================================

// modifica ms5611_task para usar mutex:
static void ms5611_task(void *param)
{
    ms5611_t *sensor = (ms5611_t *)param;

    while (1)
    {
        double pressure    = 0.0;
        double temperature = 0.0;

        if (xSemaphoreTake(ms5611_mutex, pdMS_TO_TICKS(200)) == pdTRUE)
        {
            esp_err_t ret = ms5611_read(sensor, &pressure, &temperature);
            xSemaphoreGive(ms5611_mutex);

            if (ret == ESP_OK)
            {
                double altitude = ms5611_calculate_altitude(pressure, 1013.25);

                portENTER_CRITICAL(&ms5611_altitude_mux);
                ms5611_altitude_m = (float)altitude;
                portEXIT_CRITICAL(&ms5611_altitude_mux);

                ESP_LOGI(TAG_MS5611, "Altura: %.2f m | Temp: %.2f C | Pres: %.2f hPa",
                         altitude, temperature, pressure);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(500)); // cada 500ms es suficiente
    }
}
// ============================================================================
// START
// ============================================================================

static void ms5611_start_task(i2c_master_bus_handle_t bus)
{
    static ms5611_t sensor;

    esp_err_t ret = ms5611_init(&sensor, bus);

    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG_MS5611,
                 "MS5611 init failed");

        return;
    }

    xTaskCreate(
        ms5611_task,
        "ms5611_task",
        4096,
        &sensor,
        5,
        NULL
    );
}