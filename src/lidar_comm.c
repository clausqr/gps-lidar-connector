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

static const char* TAG = "LIDAR_COMM";

// External references to timing control variables
extern volatile bool lidar_comm_active;
extern QueueHandle_t gprmc_queue;

// GPS message structure
typedef struct {
    char message[GPS_MSG_MAX_LENGTH + 1];
    uint32_t timestamp;
    size_t length;
} gps_message_t;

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
    gps_message_t gps_msg;
    uint32_t start_time = 0;
    
    ESP_LOGI(TAG, "LiDAR communication task started");
    
    while (1)
    {
        // Wait for LiDAR communication window to be active
        if (lidar_comm_active)
        {
            start_time = get_system_time_ms();
            
            ESP_LOGI(TAG, "LiDAR communication window opened at %lu ms", start_time);
            
            // Check for available GPRMC messages
            if (xQueueReceive(gprmc_queue, &gps_msg, 0) == pdTRUE)
            {
                ESP_LOGI(TAG, "Forwarding GPRMC to LiDAR: %s", gps_msg.message);
                
                // Send GPRMC message to LiDAR
                esp_err_t ret = lidar_uart_write((const uint8_t*)gps_msg.message, gps_msg.length);
                if (ret == ESP_OK)
                {
                    ESP_LOGI(TAG, "GPRMC message sent to LiDAR successfully");
                }
                else
                {
                    ESP_LOGE(TAG, "Failed to send GPRMC message to LiDAR: %s", esp_err_to_name(ret));
                }
            }
            else
            {
                ESP_LOGW(TAG, "No GPRMC message available for LiDAR communication");
            }
            
            // Wait for communication window to close
            while (lidar_comm_active && 
                   (get_system_time_ms() - start_time) < LIDAR_COMM_WINDOW_MS)
            {
                vTaskDelay(pdMS_TO_TICKS(10));
            }
            
            ESP_LOGI(TAG, "LiDAR communication window closed after %lu ms", 
                     get_system_time_ms() - start_time);
        }
        
        // Wait for next communication window
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
