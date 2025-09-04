/**
 * @file pps_timing.c
 * @brief PPS Timing Protocol Module
 * 
 * Implements PPS (Pulse Per Second) timing protocol for GPS-LiDAR synchronization.
 * Provides GPIO interrupt handling, timing windows, and task coordination
 * for precise GPS message capture and LiDAR communication.
 * 
 * @author claus
 * @date 2025
 */

#include "gps_lidar_connector.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "string.h"

static const char* TAG = "PPS_TIMING";

// PPS interrupt queue handle
static QueueHandle_t pps_queue = NULL;

// GPS message queue for GPRMC messages
static QueueHandle_t gprmc_queue = NULL;

// Timing control variables
static volatile bool gps_capture_active = false;
static volatile bool lidar_comm_active = false;
static volatile uint32_t pps_timestamp = 0;

// GPS message structure
typedef struct {
    char message[GPS_MSG_MAX_LENGTH + 1];
    uint32_t timestamp;
    size_t length;
} gps_message_t;

/**
 * @brief PPS GPIO interrupt handler
 * 
 * ISR function called on PPS signal rising edge. Sends interrupt event
 * to the PPS processing task via queue for precise timing handling.
 * 
 * @param[in] arg GPIO number (unused)
 */
static void IRAM_ATTR pps_gpio_isr_handler(void* arg)
{
    uint32_t gpio_num = (uint32_t) arg;
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    
    // Send interrupt event to queue
    xQueueSendFromISR(pps_queue, &gpio_num, &xHigherPriorityTaskWoken);
    
    // Yield if higher priority task was woken
    if (xHigherPriorityTaskWoken)
    {
        portYIELD_FROM_ISR();
    }
}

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

/**
 * @brief PPS interrupt handler task
 * 
 * FreeRTOS task that processes PPS interrupt events from the queue.
 * This task runs at high priority to ensure precise timing handling.
 * 
 * @param[in] pvParameters Task parameters (unused)
 */
void pps_interrupt_task(void* pvParameters)
{
    uint32_t gpio_num;
    uint32_t pps_count = 0;
    uint32_t last_pps_time = 0;
    
    ESP_LOGI(TAG, "PPS interrupt task started");
    
    while (1)
    {
        // Wait for PPS interrupt event
        if (xQueueReceive(pps_queue, &gpio_num, portMAX_DELAY))
        {
            uint32_t current_time = get_system_time_ms();
            pps_timestamp = current_time;
            pps_count++;
            
            // Calculate time since last PPS
            uint32_t time_diff = (last_pps_time > 0) ? (current_time - last_pps_time) : 0;
            last_pps_time = current_time;
            
            ESP_LOGI(TAG, "PPS #%lu received on GPIO %lu, time since last: %lu ms", 
                     pps_count, gpio_num, time_diff);
            
            // Start GPS capture window (0-150ms)
            gps_capture_active = true;
            
            // Schedule LiDAR communication window (150-650ms)
            // Create a timer task to handle the timing
            xTaskCreate(pps_timer_task, "pps_timer", 2048, NULL, 4, NULL);
        }
    }
}

/**
 * @brief PPS timer task
 * 
 * FreeRTOS task that handles timing windows for GPS capture and LiDAR communication.
 * This task manages the 150ms delay and window timing.
 * 
 * @param[in] pvParameters Task parameters (unused)
 */
void pps_timer_task(void* pvParameters)
{
    // Wait for GPS capture window to complete
    vTaskDelay(pdMS_TO_TICKS(LIDAR_COMM_START_MS));
    
    // Start LiDAR communication window
    lidar_comm_active = true;
    
    // Wait for LiDAR communication window to complete
    vTaskDelay(pdMS_TO_TICKS(LIDAR_COMM_WINDOW_MS));
    
    // Close LiDAR communication window
    lidar_comm_active = false;
    
    // Close GPS capture window
    gps_capture_active = false;
    
    ESP_LOGI(TAG, "PPS cycle completed");
    
    // Delete this temporary task
    vTaskDelete(NULL);
}

/**
 * @brief Initialize PPS GPIO interrupt
 * 
 * Configures GPIO pin for PPS signal with rising edge interrupt.
 * Sets up interrupt queue and handler for precise timing synchronization.
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t pps_gpio_init(void)
{
    esp_err_t ret = ESP_OK;
    
    // Create PPS interrupt queue
    pps_queue = xQueueCreate(PPS_QUEUE_SIZE, sizeof(uint32_t));
    if (pps_queue == NULL)
    {
        ESP_LOGE(TAG, "Failed to create PPS interrupt queue");
        return ESP_ERR_NO_MEM;
    }
    
    // Create GPRMC message queue
    gprmc_queue = xQueueCreate(5, sizeof(gps_message_t));
    if (gprmc_queue == NULL)
    {
        ESP_LOGE(TAG, "Failed to create GPRMC message queue");
        vQueueDelete(pps_queue);
        pps_queue = NULL;
        return ESP_ERR_NO_MEM;
    }
    
    // Configure GPIO pin for input with pull-down
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_POSEDGE,    // Rising edge interrupt
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << PPS_PIN),
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
    };
    
    ret = gpio_config(&io_conf);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "PPS GPIO config failed: %s", esp_err_to_name(ret));
        vQueueDelete(pps_queue);
        vQueueDelete(gprmc_queue);
        pps_queue = NULL;
        gprmc_queue = NULL;
        return ret;
    }
    
    // Install GPIO ISR service
    ret = gpio_install_isr_service(0);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE)
    {
        ESP_LOGE(TAG, "GPIO ISR service install failed: %s", esp_err_to_name(ret));
        vQueueDelete(pps_queue);
        vQueueDelete(gprmc_queue);
        pps_queue = NULL;
        gprmc_queue = NULL;
        return ret;
    }
    
    // Add ISR handler for PPS pin
    ret = gpio_isr_handler_add(PPS_PIN, pps_gpio_isr_handler, (void*) PPS_PIN);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "PPS GPIO ISR handler add failed: %s", esp_err_to_name(ret));
        vQueueDelete(pps_queue);
        vQueueDelete(gprmc_queue);
        pps_queue = NULL;
        gprmc_queue = NULL;
        return ret;
    }
    
    // Create PPS interrupt processing task (highest priority)
    BaseType_t task_ret = xTaskCreate(pps_interrupt_task, "pps_task", 2048, NULL, 6, NULL);
    if (task_ret != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create PPS interrupt task");
        gpio_isr_handler_remove(PPS_PIN);
        vQueueDelete(pps_queue);
        vQueueDelete(gprmc_queue);
        pps_queue = NULL;
        gprmc_queue = NULL;
        return ESP_ERR_NO_MEM;
    }
    
    ESP_LOGI(TAG, "PPS GPIO interrupt initialized successfully on pin %d", PPS_PIN);
    return ESP_OK;
}

/**
 * @brief Deinitialize PPS GPIO interrupt
 * 
 * Properly shuts down PPS GPIO interrupt and frees resources.
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t pps_gpio_deinit(void)
{
    esp_err_t ret = ESP_OK;
    
    // Remove ISR handler
    ret = gpio_isr_handler_remove(PPS_PIN);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "PPS GPIO ISR handler remove failed: %s", esp_err_to_name(ret));
    }
    
    // Delete queues
    if (pps_queue != NULL)
    {
        vQueueDelete(pps_queue);
        pps_queue = NULL;
    }
    
    if (gprmc_queue != NULL)
    {
        vQueueDelete(gprmc_queue);
        gprmc_queue = NULL;
    }
    
    ESP_LOGI(TAG, "PPS GPIO interrupt deinitialized successfully");
    return ESP_OK;
}
