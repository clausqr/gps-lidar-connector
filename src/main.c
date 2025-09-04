/**
 * @file main.c
 * @brief GPS-LiDAR Connector Main Application
 * 
 * Main application entry point for GPS-LiDAR connector on ESP32.
 * Implements PPS-triggered timing protocol for GPS message capture
 * and LiDAR communication with precise timing windows.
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
 * Initializes GPS and LiDAR UART interfaces, PPS GPIO interrupt,
 * and starts the timing protocol tasks.
 * 
 * @return ESP_OK on success, error code on failure
 */
void app_main(void)
{
    esp_err_t ret = ESP_OK;
    
    //ESP_LOGI(TAG, "GPS-LiDAR Connector starting...");
    
    // Initialize GPS UART
    ret = gps_uart_init();
    if (ret != ESP_OK)
    {
        //ESP_LOGE(TAG, "Failed to initialize GPS UART, aborting");
        return;
    }
    
    // Initialize LiDAR UART
    ret = lidar_uart_init();
    if (ret != ESP_OK)
    {
        //ESP_LOGE(TAG, "Failed to initialize LiDAR UART, cleaning up GPS");
        gps_uart_deinit();
        return;
    }
    
    // Initialize PPS GPIO interrupt and timing tasks
    ret = pps_gpio_init();
    if (ret != ESP_OK)
    {
        //ESP_LOGE(TAG, "Failed to initialize PPS GPIO, cleaning up UARTs");
        lidar_uart_deinit();
        gps_uart_deinit();
        return;
    }
    
    // Initialize PPS filtered output GPIO
    ret = pps_filtered_gpio_init();
    if (ret != ESP_OK)
    {
        //ESP_LOGE(TAG, "Failed to initialize PPS filtered output GPIO, cleaning up");
        pps_gpio_deinit();
        lidar_uart_deinit();
        gps_uart_deinit();
        return;
    }
    
    // Create GPS capture task (high priority)
    BaseType_t task_ret = xTaskCreate(gps_capture_task, "gps_capture", PPS_TASK_STACK_SIZE, NULL, GPS_TASK_PRIORITY, NULL);
    if (task_ret != pdPASS)
    {
        //ESP_LOGE(TAG, "Failed to create GPS capture task");
        pps_filtered_gpio_deinit();
        pps_gpio_deinit();
        lidar_uart_deinit();
        gps_uart_deinit();
        return;
    }
    
    // Create LiDAR communication task (medium priority)
    task_ret = xTaskCreate(lidar_comm_task, "lidar_comm", PPS_TASK_STACK_SIZE, NULL, LIDAR_TASK_PRIORITY, NULL);
    if (task_ret != pdPASS)
    {
        //ESP_LOGE(TAG, "Failed to create LiDAR communication task");
        pps_filtered_gpio_deinit();
        pps_gpio_deinit();
        lidar_uart_deinit();
        gps_uart_deinit();
        return;
    }
    
    //ESP_LOGI(TAG, "GPS-LiDAR Connector initialized successfully");
    //ESP_LOGI(TAG, "Timing protocol: GPS capture 0-150ms, LiDAR comm 150-650ms");
    
    // Main application loop - tasks handle the timing protocol
    while (1)
    {
        // Tasks handle all the work, main loop just monitors
        vTaskDelay(pdMS_TO_TICKS(1000)); // 1 second delay
        
        // Log system status periodically
        //ESP_LOGI(TAG, "System running - PPS timing protocol active");
    }
}