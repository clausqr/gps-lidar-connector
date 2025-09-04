/**
 * @file gps_lidar_connector.h
 * @brief GPS-LiDAR Connector Module Header
 * 
 * This module provides UART communication interfaces for GPS and LiDAR sensors
 * on ESP32 platform. Implements modular, deterministic design with proper
 * error handling and logging.
 * 
 * @author Embedded Developer
 * @date 2024
 */

#ifndef GPS_LIDAR_CONNECTOR_H
#define GPS_LIDAR_CONNECTOR_H

#include "esp_err.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

/**
 * @brief UART port assignments
 */
#define GPS_UART_NUM    0   ///< GPS sensor UART port
#define LIDAR_UART_NUM  2   ///< LiDAR sensor UART port

/**
 * @brief GPS UART pin definitions
 */
#define GPS_UART_TX_PIN  17  ///< GPS UART transmit pin
#define GPS_UART_RX_PIN  18  ///< GPS UART receive pin

/**
 * @brief LiDAR UART pin definitions
 */
#define LIDAR_UART_TX_PIN  19  ///< LiDAR UART transmit pin
#define LIDAR_UART_RX_PIN  20  ///< LiDAR UART receive pin

/**
 * @brief PPS (Pulse Per Second) GPIO pin definitions
 */
#define PPS_PIN            21  ///< PPS signal input pin (rising edge interrupt)
#define PPS_FILTERED_PIN   22  ///< PPS filtered output pin (1Hz output)

/**
 * @brief UART buffer sizes
 */
#define UART_RX_BUF_SIZE  256  ///< UART receive buffer size
#define UART_TX_BUF_SIZE  256  ///< UART transmit buffer size
#define UART_QUEUE_SIZE   100  ///< UART queue size

/**
 * @brief UART baud rate configuration
 */
#define UART_BAUD_RATE    9600  ///< Standard baud rate for GPS/LiDAR

/**
 * @brief PPS interrupt queue configuration
 */
#define PPS_QUEUE_SIZE    10    ///< PPS interrupt queue size

/**
 * @brief PPS filtering configuration
 */
#define PPS_SKIP_COUNT    4     ///< Number of PPS pulses to skip (5Hz -> 1Hz)
#define PPS_FILTERED_PULSE_DURATION_US  100000  ///< PPS filtered pulse duration in microseconds (100ms)

/**
 * @brief Task configuration
 */
#define PPS_TASK_STACK_SIZE    4096  ///< Stack size for PPS timing tasks
#define PPS_TASK_PRIORITY      6     ///< Priority for PPS interrupt task (highest)
#define PPS_TIMER_TASK_PRIORITY 4    ///< Priority for PPS timer task
#define GPS_TASK_PRIORITY      5     ///< Priority for GPS capture task
#define LIDAR_TASK_PRIORITY    4     ///< Priority for LiDAR communication task

/**
 * @brief Queue configuration
 */
#define GPRMC_QUEUE_SIZE       5     ///< Size of GPRMC message queue
#define GPIO_ISR_SERVICE_FLAGS 0     ///< Flags for GPIO ISR service installation

/**
 * @brief Timing protocol configuration
 */
#define GPS_CAPTURE_WINDOW_MS    500  ///< GPS message capture window (ms) - extended
#define LIDAR_COMM_WINDOW_MS     500  ///< LiDAR communication window (ms)
#define LIDAR_COMM_START_MS      150  ///< LiDAR communication start delay (ms)
#define LIDAR_COMM_END_MS        650  ///< LiDAR communication end delay (ms)

/**
 * @brief PPS filtering configuration
 */
#define PPS_SKIP_COUNT           4    ///< Skip 4, process 1 (5Hz -> 1Hz)
#define PPS_FILTERED_PULSE_DURATION_US  100000  ///< PPS filtered pulse duration (100ms in microseconds)

/**
 * @brief Task configuration
 */
#define PPS_TASK_STACK_SIZE      4096 ///< Stack size for PPS tasks
#define PPS_TASK_PRIORITY        6    ///< Priority for PPS interrupt task
#define PPS_TIMER_TASK_PRIORITY  4    ///< Priority for PPS timer task

/**
 * @brief GPS message configuration
 */
#define GPS_MSG_BUFFER_SIZE      256  ///< GPS message buffer size
#define GPRMC_MSG_PREFIX        "$GPRMC"  ///< GPRMC message prefix
#define GPS_MSG_MAX_LENGTH      82    ///< Maximum GPS message length (NMEA standard)
#define NMEA_TERMINATOR_CRLF    "\r\n"  ///< NMEA standard termination (CRLF)

/**
 * @brief Initialize GPS UART interface
 * 
 * Configures and initializes UART0 for GPS communication with 9600 baud,
 * 8 data bits, no parity, 1 stop bit. Enables both RX and TX buffers.
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t gps_uart_init(void);

/**
 * @brief Initialize LiDAR UART interface
 * 
 * Configures and initializes UART2 for LiDAR communication with 9600 baud,
 * 8 data bits, no parity, 1 stop bit. Enables both RX and TX buffers.
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t lidar_uart_init(void);

/**
 * @brief Read data from GPS UART
 * 
 * Reads available data from GPS UART buffer. Non-blocking operation.
 * 
 * @param[out] data Buffer to store received data
 * @param[in] max_len Maximum number of bytes to read
 * @param[out] bytes_read Number of bytes actually read
 * @return ESP_OK on success, error code on failure
 */
esp_err_t gps_uart_read(uint8_t* data, size_t max_len, size_t* bytes_read);

/**
 * @brief Write data to GPS UART
 * 
 * Sends data to GPS device via UART. Blocking operation.
 * 
 * @param[in] data Data to send
 * @param[in] len Number of bytes to send
 * @return ESP_OK on success, error code on failure
 */
esp_err_t gps_uart_write(const uint8_t* data, size_t len);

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
esp_err_t lidar_uart_read(uint8_t* data, size_t max_len, size_t* bytes_read);

/**
 * @brief Write data to LiDAR UART
 * 
 * Sends data to LiDAR device via UART. Blocking operation.
 * 
 * @param[in] data Data to send
 * @param[in] len Number of bytes to send
 * @return ESP_OK on success, error code on failure
 */
esp_err_t lidar_uart_write(const uint8_t* data, size_t len);

/**
 * @brief Deinitialize GPS UART interface
 * 
 * Properly shuts down GPS UART driver and frees resources.
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t gps_uart_deinit(void);

/**
 * @brief Deinitialize LiDAR UART interface
 * 
 * Properly shuts down LiDAR UART driver and frees resources.
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t lidar_uart_deinit(void);

/**
 * @brief Initialize PPS GPIO interrupt
 * 
 * Configures GPIO pin for PPS signal with rising edge interrupt.
 * Sets up interrupt queue and handler for precise timing synchronization.
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t pps_gpio_init(void);

/**
 * @brief Deinitialize PPS GPIO interrupt
 * 
 * Properly shuts down PPS GPIO interrupt and frees resources.
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t pps_gpio_deinit(void);

/**
 * @brief Initialize PPS filtered output GPIO
 * 
 * Configures GPIO pin for PPS filtered output (1Hz signal).
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t pps_filtered_gpio_init(void);

/**
 * @brief Deinitialize PPS filtered output GPIO
 * 
 * Cleans up PPS filtered output GPIO resources.
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t pps_filtered_gpio_deinit(void);

/**
 * @brief PPS interrupt handler task
 * 
 * FreeRTOS task that processes PPS interrupt events from the queue.
 * This task runs at high priority to ensure precise timing handling.
 * 
 * @param[in] pvParameters Task parameters (unused)
 */
void pps_interrupt_task(void* pvParameters);

/**
 * @brief GPS message capture task
 * 
 * FreeRTOS task that captures GPS messages during the 0-150ms window
 * after PPS rising edge. Filters and buffers GPRMC messages.
 * 
 * @param[in] pvParameters Task parameters (unused)
 */
void gps_capture_task(void* pvParameters);

/**
 * @brief LiDAR communication task
 * 
 * FreeRTOS task that handles LiDAR communication during the 150-650ms
 * window after PPS rising edge. Forwards GPRMC messages to LiDAR.
 * 
 * @param[in] pvParameters Task parameters (unused)
 */
void lidar_comm_task(void* pvParameters);

/**
 * @brief Check if GPS message is GPRMC type
 * 
 * Validates if the received GPS message is a valid GPRMC message.
 * 
 * @param[in] message GPS message to validate
 * @param[in] length Message length
 * @return true if valid GPRMC message, false otherwise
 */
bool is_gprmc_message(const char* message, size_t length);

/**
 * @brief Get current system time in milliseconds
 * 
 * Returns current system time in milliseconds for timing calculations.
 * 
 * @return Current time in milliseconds
 */
uint32_t get_system_time_ms(void);

/**
 * @brief PPS timer task
 * 
 * FreeRTOS task that handles timing windows for GPS capture and LiDAR communication.
 * This task manages the 150ms delay and window timing.
 * 
 * @param[in] pvParameters Task parameters (unused)
 */
void pps_timer_task(void* pvParameters);

/**
 * @brief PPS pulse end task
 * 
 * FreeRTOS task that handles the end of PPS filtered pulse.
 * This task waits 100ms and then sets the PPS filtered pin to LOW.
 * 
 * @param[in] pvParameters Task parameters (unused)
 */
void pps_pulse_end_task(void* pvParameters);

/**
 * @brief GPS message structure
 */
typedef struct {
    char message[GPS_MSG_MAX_LENGTH + 1];
    uint32_t timestamp;
    size_t length;
} gps_message_t;

// Global shared variables (defined in shared_data.c)
extern QueueHandle_t pps_queue;
extern QueueHandle_t gprmc_queue;
extern volatile bool gps_capture_active;
extern volatile bool lidar_comm_active;
extern volatile uint32_t pps_timestamp;

#endif // GPS_LIDAR_CONNECTOR_H
