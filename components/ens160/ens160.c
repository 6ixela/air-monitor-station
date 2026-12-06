#include <stdio.h>
#include "ens160.h"
#include "driver/i2c.h"
#include "esp_log.h"
#include "aht21.h"

#define TAG "ens160_sensor"
ens160_data_t sensor_data;
/**
 * @brief Read data from the ENS160 sensor over I2C.
 *
 * This function reads data from the ENS160 sensor at the specified register address.
 * It uses the I2C master interface to communicate with the sensor.
 *
 * @param reg_addr The register address to read from.
 * @param data Pointer to a buffer to store the read data.
 * @param len The number of bytes to read.
 * @return ESP_OK on success, otherwise an error code.
 */
esp_err_t ens160_write_data(uint8_t reg_addr, uint8_t *data, size_t len)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (EN160_I2C_ADDRESS << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg_addr, true); // Write register address
    i2c_master_write(cmd, data, len, true);     // Write data buffer
    i2c_master_stop(cmd);
    esp_err_t result = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, I2C_MASTER_TIMEOUT_MS / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);
    return result;
}

/**
 * Read data from the ENS160 sensor over I2C.
 *
 * This function reads data from the ENS160 sensor at the specified register address.
 * It uses the I2C master interface to communicate with the sensor.
 *
 * @param reg_addr The register address to read from.
 * @param data Pointer to a buffer to store the read data.
 * @param len The number of bytes to read.
 * @return ESP_OK on success, otherwise an error code.
 */
esp_err_t ens160_read_data(uint8_t reg_addr, uint8_t *data, size_t len)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (EN160_I2C_ADDRESS << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg_addr, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (EN160_I2C_ADDRESS << 1) | I2C_MASTER_READ, true);
    if (len > 1)
    {
        i2c_master_read(cmd, data, len - 1, I2C_MASTER_ACK);
    }
    i2c_master_read_byte(cmd, data + len - 1, I2C_MASTER_NACK);
    i2c_master_stop(cmd);
    esp_err_t result = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, I2C_MASTER_TIMEOUT_MS / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);
    return result;
}

void set_ens160_opmode()
{
    uint8_t data[1] = {OPMODE_MODE_STANDARD};
    if (ens160_write_data(OPMODE, data, sizeof(data)) != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to write data to ENS160 opmode");
    }
    ESP_LOGI(TAG, "Data written to ENS160");
}

uint8_t get_ens160_aqi()
{
    uint8_t data[1];
    esp_err_t res = ens160_read_data(DATA_AQI, data, sizeof(data));
    if (res != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read AQI from ENS160: %d", res);
        return 0xFF; // invalid
    }

    switch (data[0])
    {
    case 1:
        ESP_LOGI(TAG, "AQI : \033[34m[Excellent]\033[0m ");
        break;
    case 2:
        ESP_LOGI(TAG, "AQI : \033[32m[Good]\033[0m\n ");
        break;
    case 3:
        ESP_LOGI(TAG, "AQI : \033[33mModerate\033[0m");
        break;
    case 4:
        ESP_LOGI(TAG, "AQI :\033[38;5;214m Poor\033[0m");
        break;
    case 5:
        ESP_LOGI(TAG, "AQI :\033[31m[Unhealthy]\033[0m\n");
        break;
    default:
        ESP_LOGI(TAG, "AQI: Unknown status\n");
        break;
    }
    return data[0];
}

uint16_t get_ens160_tvoc()
{

    uint8_t data[2];
    if (ens160_read_data(DATA_TVOC, data, sizeof(data)) != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read TVOC from ENS160");
        return 0;
    }

    uint16_t tvoc = (data[1] << 8) | data[0];

    if (tvoc <= 600)
    {
        ESP_LOGI(TAG, "TVOC PPB Value: %d  \033[34m[Excellent]\033[0m", tvoc);
    }
    else if (tvoc <= 800)
    {
        ESP_LOGI(TAG, "TVOC PPB Value: %d  \033[32m[Good]\033[0m", tvoc);
    }
    else if (tvoc <= 1000)
    {
        ESP_LOGI(TAG, "TVOC PPB Value: %d \033[33m[Moderate]\033[0m", tvoc);
    }
    else if (tvoc <= 1500)
    {
        ESP_LOGI(TAG, "TVOC PPB Value: %d  \033[38;5;214m[Poor]\033[0m", tvoc);
    }
    else
    {
        ESP_LOGI(TAG, "TVOC PPB Value: %d  \033[31m[Unhealthy]\033[0m", tvoc);
    }

    return tvoc;
}

uint16_t get_ens160_eco2()
{
    uint8_t data[2];
    if (ens160_read_data(DATA_ECO2, data, sizeof(data)) != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read eCO2 from ENS160");
        return 0;
    }

    uint16_t eco2 = (data[1] << 8) | data[0];
    ESP_LOGI(TAG, "eCO2 PPM Value: %d", eco2);
    return eco2;
}

/**
 * @brief Get the validity status of the ENS160 sensor.
 *
 * This function reads the status register of the ENS160 sensor and extracts the validity field (bits 2-3).
 * It logs the status to the ESP_LOG system and returns the validity value.
 *
 * @return uint8_t The validity value, which can be one of the following:
 *         - 0: Normal operation
 *         - 1: Warm-Up phase
 *         - 2: Initial Start-Up phase
 *         - 3: Invalid output
 *         - Any other value: Unknown status
 */
uint8_t get_ens160_status()
{
    uint8_t data[1];
    if (ens160_read_data(DATA_STATUS, data, sizeof(data)) != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read data from ENS160");
        return 4; // Return an error code for failed read
    }

    uint8_t validity = (data[0] & 0x0C) >> 2;

    // Interpret the validity field
    switch (validity)
    {
    case 0:
        ESP_LOGI(TAG, "VALIDITY: Normal operation\n");
        break;
    case 1:
        ESP_LOGI(TAG, "VALIDITY: Warm-Up phase\n");
        break;
    case 2:
        ESP_LOGI(TAG, "VALIDITY: Initial Start-Up phase\n");
        break;
    case 3:
        ESP_LOGI(TAG, "VALIDITY: Invalid output\n");
        break;
    default:
        ESP_LOGI(TAG, "VALIDITY: Unknown status\n");
        break;
    }
    return validity;
}
/**
 * @brief Compensate temperature and humidity data for the ENS160 sensor.
 *
 * This function reads the temperature and humidity data from the AHT21 sensor, converts the temperature
 * to the format expected by the ENS160 sensor, and writes the data to the ENS160 sensor.
 */
void compensate_temp_hum(void)
{
    aht21_data_t aht21_data = aht21_get_temp_hum();
    if (aht21_data.status != AHT21_OK)
    {
        ESP_LOGE(TAG, "Cannot compensate ENS160: invalid AHT21 reading");
        return;
    }
    float temp_k = aht21_data.temperature + 273.15f; // convert to Kelvin
    int32_t temp_fixed = (int32_t)(temp_k * 64.0f);
    if (temp_fixed < 0)
    {
        temp_fixed = 0;
    }
    if (temp_fixed > 0xFFFF)
    {
        temp_fixed = 0xFFFF;
    }
    uint8_t temp_data[2] = {(uint8_t)(temp_fixed & 0xFF), (uint8_t)((temp_fixed >> 8) & 0xFF)};
    if (ens160_write_data(TEMP_COMP, temp_data, sizeof(temp_data)) != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to write compensated temperature to ENS160");
        return;
    }

    int32_t humidity_fixed = (int32_t)(aht21_data.humidity * 512.0f);
    if (humidity_fixed < 0)
    {
        humidity_fixed = 0;
    }
    if (humidity_fixed > 0xFFFF)
    {
        humidity_fixed = 0xFFFF;
    }

    uint8_t hum_data[2] = {(uint8_t)(humidity_fixed & 0xFF), (uint8_t)((humidity_fixed >> 8) & 0xFF)};
    if (ens160_write_data(RH_COMP, hum_data, sizeof(hum_data)) != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to write compensated humidity to ENS160");
    }
}

/**
 * @brief Get sensor data from the ENS160 and AHT21 sensors.
 *
 * This function reads the temperature, humidity, air quality index (AQI), total volatile organic compounds (TVOC),
 * and equivalent carbon dioxide (ECO2) from the ENS160 sensor, as well as the temperature and humidity from the
 * AHT21 sensor. The sensor data is stored in the `sensor_data` struct and returned.
 *
 * @return ens160_data_t The sensor data.
 */
ens160_data_t *get_sensor_data(void)
{
    aht21_data_t aht21_data = aht21_get_temp_hum();
    sensor_data.temp = aht21_data.temperature;
    sensor_data.hum = aht21_data.humidity;
    sensor_data.aqi = get_ens160_aqi();
    sensor_data.tvoc = get_ens160_tvoc();
    sensor_data.eco2 = get_ens160_eco2();
    sensor_data.status = get_ens160_status();
    return &sensor_data;
}