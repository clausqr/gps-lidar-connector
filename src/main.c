/**
 * @file main.c
 * @brief GPS-LiDAR Connector Main Application
 * 
 * Main application entry point for GPS-LiDAR connector on ESP32.
 * Initializes UART interfaces and manages communication between
 * GPS and LiDAR sensors.
 * 
 * @author claus
 * @date 2025
 */

#include "gps_lidar_connector.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char* TAG = "GPS_LIDAR_CONNECTOR";

/**
 * @brief Main application entry point
 * 
 * Initializes GPS and LiDAR UART interfaces and enters main application loop.
 * Implements proper error handling and graceful shutdown on failure.
 */
void app_main(void)
{
    esp_err_t ret = ESP_OK;
    
    ESP_LOGI(TAG, "GPS-LiDAR Connector starting...");
    
    // Initialize GPS UART
    ret = gps_uart_init();
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize GPS UART, aborting");
        return;
    }
    
    // Initialize LiDAR UART
    ret = lidar_uart_init();
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize LiDAR UART, cleaning up GPS");
        gps_uart_deinit();
        return;
    }
    
    ESP_LOGI(TAG, "GPS-LiDAR Connector initialized successfully");
    
    // Main application loop
    while (1)
    {
        // TODO: Implement main application logic here
        // - Read from GPS and LiDAR
        // - Process data
        // - Handle communication between devices
        
        vTaskDelay(pdMS_TO_TICKS(100)); // 100ms delay
    }
}