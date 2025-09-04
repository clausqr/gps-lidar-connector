/**
 * @file lidar_uart.c
 * @brief LiDAR UART Communication Module
 * 
 * Implements UART communication interface for LiDAR sensor on ESP32.
 * Provides initialization, read/write operations, and cleanup functions
 * with proper error handling and logging.
 * 
 * @author claus
 * @date 2025
 */

#include "gps_lidar_connector.h"
#include "esp_log.h"

static const char* TAG = "LIDAR_UART";

/**
 * @brief Initialize LiDAR UART interface
 * 
 * Configures and initializes UART2 for LiDAR communication with proper
 * error handling and logging.
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t lidar_uart_init(void)
{
    esp_err_t ret = ESP_OK;
    
    uart_config_t config = {
        .baud_rate = UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    
    ret = uart_param_config(LIDAR_UART_NUM, &config);
    if (ret != ESP_OK)
    {
        //ESP_LOGE(TAG, "LiDAR UART config failed: %s", esp_err_to_name(ret));
        return ret;
    }
    
    ret = uart_driver_install(LIDAR_UART_NUM, UART_RX_BUF_SIZE, UART_TX_BUF_SIZE, 
                             UART_QUEUE_SIZE, NULL, 0);
    if (ret != ESP_OK)
    {
        //ESP_LOGE(TAG, "LiDAR UART driver install failed: %s", esp_err_to_name(ret));
        return ret;
    }
    
    ret = uart_set_pin(LIDAR_UART_NUM, LIDAR_UART_TX_PIN, LIDAR_UART_RX_PIN, 
                      UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (ret != ESP_OK)
    {
        //ESP_LOGE(TAG, "LiDAR UART pin config failed: %s", esp_err_to_name(ret));
        uart_driver_delete(LIDAR_UART_NUM);
        return ret;
    }
    
    //ESP_LOGI(TAG, "LiDAR UART initialized successfully on port %d", LIDAR_UART_NUM);
    return ESP_OK;
}

/**
 * @brief Read data from LiDAR UART
 * 
 * Reads available data from LiDAR UART buffer. Non-blocking operation.
 * 
 * @param[out] data Buffer to store received data
 * @param[in] max_len Maximum number of bytes to read
 * @param[out] bytes_read Number of bytes actually read
 * @return ESP_OK on success, error code on failure
 */
esp_err_t lidar_uart_read(uint8_t* data, size_t max_len, size_t* bytes_read)
{
    if (data == NULL || bytes_read == NULL)
    {
        //ESP_LOGE(TAG, "Invalid parameters for LiDAR UART read");
        return ESP_ERR_INVALID_ARG;
    }
    
    int len = uart_read_bytes(LIDAR_UART_NUM, data, max_len, 0);
    if (len < 0)
    {
        //ESP_LOGE(TAG, "LiDAR UART read failed");
        return ESP_FAIL;
    }
    
    *bytes_read = (size_t)len;
    return ESP_OK;
}

/**
 * @brief Write data to LiDAR UART
 * 
 * Sends data to LiDAR device via UART. Blocking operation.
 * 
 * @param[in] data Data to send
 * @param[in] len Number of bytes to send
 * @return ESP_OK on success, error code on failure
 */
esp_err_t lidar_uart_write(const uint8_t* data, size_t len)
{
    if (data == NULL)
    {
        //ESP_LOGE(TAG, "Invalid parameters for LiDAR UART write");
        return ESP_ERR_INVALID_ARG;
    }
    
    int ret = uart_write_bytes(LIDAR_UART_NUM, data, len);
    if (ret < 0)
    {
        //ESP_LOGE(TAG, "LiDAR UART write failed");
        return ESP_FAIL;
    }
    
    return ESP_OK;
}

/**
 * @brief Deinitialize LiDAR UART interface
 * 
 * Properly shuts down LiDAR UART driver and frees resources.
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t lidar_uart_deinit(void)
{
    esp_err_t ret = uart_driver_delete(LIDAR_UART_NUM);
    if (ret != ESP_OK)
    {
        //ESP_LOGE(TAG, "LiDAR UART deinit failed: %s", esp_err_to_name(ret));
        return ret;
    }
    
    //ESP_LOGI(TAG, "LiDAR UART deinitialized successfully");
    return ESP_OK;
}
