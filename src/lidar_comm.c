/**
 * @file lidar_comm.c
 * @brief LiDAR Communication Module
 * 
 * Implements LiDAR communication during PPS-triggered timing windows.
 * Handles GPRMC message forwarding to LiDAR during the 150-650ms window
 * after PPS rising edge for precise timing synchronization.
 * 
 * @author claus
 * @date 2025
 */

#include "gps_lidar_connector.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

//static const char* TAG = "LIDAR_COMM";

/**
 * @brief LiDAR communication task
 * 
 * FreeRTOS task that handles LiDAR communication during the 150-650ms
 * window after PPS rising edge. Forwards GPRMC messages to LiDAR.
 * 
 * @param[in] pvParameters Task parameters (unused)
 */
void lidar_comm_task(void* pvParameters)
{
    // Use static message structure to reduce stack usage
    static gps_message_t gps_msg;
    uint32_t start_time = 0;
    bool window_opened = false;
    
    //ESP_LOGI(TAG, "LiDAR communication task started");
    
    while (1)
    {
        // Check if LiDAR communication window is active
        if (lidar_comm_active && !window_opened)
        {
            start_time = get_system_time_ms();
            window_opened = true;
            
            //ESP_LOGI(TAG, "LiDAR communication window opened at %lu ms", start_time);
            
            // Check queue status
            UBaseType_t queue_items = uxQueueMessagesWaiting(gprmc_queue);
            //ESP_LOGI(TAG, "GPRMC queue has %u messages available", (unsigned int)queue_items);
            
            // Check for available GPRMC messages
            if (xQueueReceive(gprmc_queue, &gps_msg, 0) == pdTRUE)
            {
                //ESP_LOGI(TAG, "Forwarding GPRMC to LiDAR: %s", gps_msg.message);
                
                // Send GPRMC message to LiDAR
                esp_err_t ret = lidar_uart_write((const uint8_t*)gps_msg.message, gps_msg.length);
                if (ret == ESP_OK)
                {
                    //ESP_LOGI(TAG, "GPRMC message sent to LiDAR successfully");
                }
                else
                {
                    //ESP_LOGE(TAG, "Failed to send GPRMC message to LiDAR: %s", esp_err_to_name(ret));
                }
            }
            else
            {
                //ESP_LOGW(TAG, "No GPRMC message available for LiDAR communication");
            }
        }
        else if (!lidar_comm_active && window_opened)
        {
            // Window was closed
            //ESP_LOGI(TAG, "LiDAR communication window closed after %lu ms", 
            //         get_system_time_ms() - start_time);
            
            window_opened = false;
        }
        else if (!lidar_comm_active && !window_opened)
        {
            // Debug: Show that we're waiting for LiDAR window
            static uint32_t last_debug_time = 0;
            uint32_t current_time = get_system_time_ms();
            if (current_time - last_debug_time > 5000) // Every 5 seconds
            {
                //ESP_LOGI(TAG, "Waiting for LiDAR communication window... (lidar_comm_active=%d)", lidar_comm_active);
                last_debug_time = current_time;
            }
        }
        
        // Wait for next check
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
