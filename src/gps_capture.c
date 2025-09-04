/**
 * @file gps_capture.c
 * @brief GPS Message Capture Module
 * 
 * Implements GPS message capture during PPS-triggered timing windows.
 * Captures and filters GPRMC messages during the 0-150ms window after
 * PPS rising edge for precise timing synchronization.
 * 
 * @author claus
 * @date 2025
 */

#include "gps_lidar_connector.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "string.h"

//static const char* TAG = "GPS_CAPTURE";

/**
 * @brief GPS message capture task
 * 
 * FreeRTOS task that captures GPS messages during the 0-150ms window
 * after PPS rising edge. Filters and buffers GPRMC messages.
 * 
 * @param[in] pvParameters Task parameters (unused)
 */
void gps_capture_task(void* pvParameters)
{
    // Use static buffers to reduce stack usage
    static uint8_t rx_buffer[GPS_MSG_BUFFER_SIZE];
    static char message_buffer[GPS_MSG_MAX_LENGTH + 1];
    size_t bytes_read = 0;
    size_t message_pos = 0;
    uint32_t start_time = 0;
    
    //ESP_LOGI(TAG, "GPS capture task started");
    
    while (1)
    {
        // Wait for GPS capture window to be active
        if (gps_capture_active)
        {
            start_time = get_system_time_ms();
            message_pos = 0;
            
            //ESP_LOGI(TAG, "GPS capture window opened at %lu ms", start_time);
            
            // Capture GPS messages for 150ms window
            while (gps_capture_active && 
                   (get_system_time_ms() - start_time) < GPS_CAPTURE_WINDOW_MS)
            {
                // Read available GPS data
                esp_err_t ret = gps_uart_read(rx_buffer, sizeof(rx_buffer), &bytes_read);
                if (ret == ESP_OK && bytes_read > 0)
                {
                    // Process received bytes
                    for (size_t i = 0; i < bytes_read; i++)
                    {
                        char c = (char)rx_buffer[i];
                        
                        // Handle message termination
                        if (c == '\n' || c == '\r')
                        {
                            if (message_pos > 0)
                            {
                                // Add NMEA standard termination (CRLF)
                                if (message_pos < GPS_MSG_MAX_LENGTH - 2)
                                {
                                    message_buffer[message_pos] = '\r';
                                    message_buffer[message_pos + 1] = '\n';
                                    message_pos += 2;
                                }
                                message_buffer[message_pos] = '\0';
                                
                                // Check if it's a GPRMC message
                                if (is_gprmc_message(message_buffer, message_pos - 2)) // -2 to exclude CRLF
                                {
                                    // Create GPS message structure
                                    gps_message_t gps_msg = {0};
                                    strncpy(gps_msg.message, message_buffer, 
                                           (message_pos < GPS_MSG_MAX_LENGTH) ? message_pos : GPS_MSG_MAX_LENGTH);
                                    gps_msg.timestamp = get_system_time_ms();
                                    gps_msg.length = message_pos;
                                    
                                    // Send to GPRMC queue
                                    if (xQueueSend(gprmc_queue, &gps_msg, 0) == pdTRUE)
                                    {
                                        //ESP_LOGI(TAG, "GPRMC message captured and queued: %s", gps_msg.message);
                                        //UBaseType_t queue_items = uxQueueMessagesWaiting(gprmc_queue);
                                        //ESP_LOGI(TAG, "GPRMC queue now has %u messages", (unsigned int)queue_items);
                                    }
                                    else
                                    {
                                        //ESP_LOGW(TAG, "GPRMC queue full, message dropped");
                                    }
                                }
                                
                                message_pos = 0;
                            }
                        }
                        else if (message_pos < GPS_MSG_MAX_LENGTH)
                        {
                            message_buffer[message_pos++] = c;
                        }
                    }
                }
                
                // Small delay to prevent busy waiting
                vTaskDelay(pdMS_TO_TICKS(1));
            }
            
            //ESP_LOGI(TAG, "GPS capture window closed after %lu ms", 
            //         get_system_time_ms() - start_time);
        }
        
        // Wait for next capture window
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
