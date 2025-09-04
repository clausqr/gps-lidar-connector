/**
 * @file utils.c
 * @brief Utility functions for GPS-LiDAR Connector
 * 
 * Contains utility functions used across different modules
 * of the GPS-LiDAR connector system.
 * 
 * @author claus
 * @date 2025
 */

#include "gps_lidar_connector.h"
#include "esp_timer.h"
#include "string.h"

/**
 * @brief Get current system time in milliseconds
 * 
 * Returns current system time in milliseconds for timing calculations.
 * 
 * @return Current time in milliseconds
 */
uint32_t get_system_time_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/**
 * @brief Check if GPS message is GPRMC type
 * 
 * Validates if the received GPS message is a valid GPRMC message.
 * 
 * @param[in] message GPS message to validate
 * @param[in] length Message length
 * @return true if valid GPRMC message, false otherwise
 */
bool is_gprmc_message(const char* message, size_t length)
{
    if (message == NULL || length < strlen(GPRMC_MSG_PREFIX))
    {
        return false;
    }
    
    return (strncmp(message, GPRMC_MSG_PREFIX, strlen(GPRMC_MSG_PREFIX)) == 0);
}
