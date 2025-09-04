/**
 * @file shared_data.c
 * @brief Shared data and variables for GPS-LiDAR Connector
 * 
 * Contains global variables and data structures shared between
 * different modules of the GPS-LiDAR connector system.
 * 
 * @author claus
 * @date 2025
 */

#include "gps_lidar_connector.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

// PPS interrupt queue handle
QueueHandle_t pps_queue = NULL;

// GPS message queue for GPRMC messages
QueueHandle_t gprmc_queue = NULL;

// Timing control variables
volatile bool gps_capture_active = false;
volatile bool lidar_comm_active = false;
volatile uint32_t pps_timestamp = 0;
