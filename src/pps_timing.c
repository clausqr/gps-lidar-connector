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
#include "soc/gpio_struct.h"
#include "string.h"

//static const char* TAG = "PPS_TIMING";

// PPS filtering: process 1 out of every 5 PPS pulses (5Hz -> 1Hz)
static volatile uint32_t pps_counter = 0;

// Hardware timer for precise PPS pulse timing
static esp_timer_handle_t pps_pulse_timer = NULL;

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
    
    // Increment PPS counter and check if we should process this pulse
    pps_counter++;
    
    // Only process every 5th PPS pulse (5Hz -> 1Hz)
    if (pps_counter > PPS_SKIP_COUNT)
    {

        
        // Generate synchronized pulse on filtered PPS output pin
        // Use direct register access for minimum delay
        GPIO.out_w1ts = (1ULL << PPS_FILTERED_PIN);
        pps_counter = 0;  // Reset counter       
        // Start hardware timer for precise pulse duration
        esp_timer_start_once(pps_pulse_timer, PPS_FILTERED_PULSE_DURATION_US);
    }
    
    // Send interrupt event to queue
    xQueueSendFromISR(pps_queue, &gpio_num, &xHigherPriorityTaskWoken);
    
    // Yield if higher priority task was woken
    if (xHigherPriorityTaskWoken)
    {
        portYIELD_FROM_ISR();
    }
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
    
    //ESP_LOGI(TAG, "PPS interrupt task started");
    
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
            
            //ESP_LOGI(TAG, "PPS #%lu received on GPIO %lu, time since last: %lu ms", 
                     //pps_count, gpio_num, time_diff);
            
            // Check if this PPS was processed (pulse generated in ISR)
            // The ISR already handled the filtering and pulse generation
            if (pps_counter == 0)  // Counter was reset in ISR, meaning this pulse was processed
            {
                //ESP_LOGI(TAG, "Processing PPS pulse (1Hz rate)");
                
                // Start GPS capture window (0-150ms)
                gps_capture_active = true;
                
                // Schedule LiDAR communication window (150-650ms)
                // Create a timer task to handle the timing
                xTaskCreate(pps_timer_task, "pps_timer", PPS_TASK_STACK_SIZE, NULL, PPS_TIMER_TASK_PRIORITY, NULL);
            }
            else
            {
                //ESP_LOGI(TAG, "Skipping PPS pulse (%lu/%u)", pps_counter, (unsigned int)(PPS_SKIP_COUNT + 1));
            }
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
    // Wait for LiDAR communication start time (150ms)
    vTaskDelay(pdMS_TO_TICKS(LIDAR_COMM_START_MS));
    
    // Start LiDAR communication window (can start transmitting from 150ms onwards)
    lidar_comm_active = true;
    //ESP_LOGI(TAG, "LiDAR communication window opened at %lu ms", get_system_time_ms());
    
    // Continue GPS capture for extended window (up to 500ms total)
    // GPS capture continues until the full window is complete
    uint32_t remaining_gps_time = GPS_CAPTURE_WINDOW_MS - LIDAR_COMM_START_MS;
    if (remaining_gps_time > 0)
    {
        vTaskDelay(pdMS_TO_TICKS(remaining_gps_time));
    }
    
    // Close GPS capture window (after 500ms total)
    gps_capture_active = false;
    //ESP_LOGI(TAG, "GPS capture window closed at %lu ms", get_system_time_ms());
    
    // Continue LiDAR communication until end of window (650ms total)
    uint32_t remaining_lidar_time = LIDAR_COMM_END_MS - GPS_CAPTURE_WINDOW_MS;
    if (remaining_lidar_time > 0)
    {
        vTaskDelay(pdMS_TO_TICKS(remaining_lidar_time));
    }
    
    // Close LiDAR communication window
    lidar_comm_active = false;
    //ESP_LOGI(TAG, "LiDAR communication window closed at %lu ms", get_system_time_ms());
    
    //ESP_LOGI(TAG, "PPS cycle completed");
    
    // Delete this temporary task
    vTaskDelete(NULL);
}

/**
 * @brief PPS pulse end timer callback
 * 
 * Hardware timer callback that handles the end of PPS filtered pulse.
 * This callback is called with microsecond precision after exactly PPS_FILTERED_PULSE_DURATION_US.
 * 
 * @param[in] arg Timer argument (unused)
 */
static void pps_pulse_end_callback(void* arg)
{
    // Set PPS filtered pin to LOW using direct register access
    GPIO.out_w1tc = (1ULL << PPS_FILTERED_PIN);
    
    //ESP_LOGD(TAG, "PPS filtered pulse ended (%u us)", (unsigned int)PPS_FILTERED_PULSE_DURATION_US);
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
        //ESP_LOGE(TAG, "Failed to create PPS interrupt queue");
        return ESP_ERR_NO_MEM;
    }
    
    // Create GPRMC message queue
    gprmc_queue = xQueueCreate(GPRMC_QUEUE_SIZE, sizeof(gps_message_t));
    if (gprmc_queue == NULL)
    {
        //ESP_LOGE(TAG, "Failed to create GPRMC message queue");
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
        //ESP_LOGE(TAG, "PPS GPIO config failed: %s", esp_err_to_name(ret));
        vQueueDelete(pps_queue);
        vQueueDelete(gprmc_queue);
        pps_queue = NULL;
        gprmc_queue = NULL;
        return ret;
    }
    
    // Install GPIO ISR service
    ret = gpio_install_isr_service(GPIO_ISR_SERVICE_FLAGS);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE)
    {
        //ESP_LOGE(TAG, "GPIO ISR service install failed: %s", esp_err_to_name(ret));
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
        //ESP_LOGE(TAG, "PPS GPIO ISR handler add failed: %s", esp_err_to_name(ret));
        vQueueDelete(pps_queue);
        vQueueDelete(gprmc_queue);
        pps_queue = NULL;
        gprmc_queue = NULL;
        return ret;
    }
    
    // Create hardware timer for precise PPS pulse timing
    const esp_timer_create_args_t timer_args = {
        .callback = &pps_pulse_end_callback,
        .arg = NULL,
        .name = "pps_pulse_timer"
    };
    
    ret = esp_timer_create(&timer_args, &pps_pulse_timer);
    if (ret != ESP_OK)
    {
        //ESP_LOGE(TAG, "Failed to create PPS pulse timer: %s", esp_err_to_name(ret));
        gpio_isr_handler_remove(PPS_PIN);
        vQueueDelete(pps_queue);
        vQueueDelete(gprmc_queue);
        pps_queue = NULL;
        gprmc_queue = NULL;
        return ret;
    }
    
    // Create PPS interrupt processing task (highest priority)
    BaseType_t task_ret = xTaskCreate(pps_interrupt_task, "pps_task", PPS_TASK_STACK_SIZE, NULL, PPS_TASK_PRIORITY, NULL);
    if (task_ret != pdPASS)
    {
        //ESP_LOGE(TAG, "Failed to create PPS interrupt task");
        esp_timer_delete(pps_pulse_timer);
        pps_pulse_timer = NULL;
        gpio_isr_handler_remove(PPS_PIN);
        vQueueDelete(pps_queue);
        vQueueDelete(gprmc_queue);
        pps_queue = NULL;
        gprmc_queue = NULL;
        return ESP_ERR_NO_MEM;
    }
    
    //ESP_LOGI(TAG, "PPS GPIO interrupt initialized successfully on pin %d", PPS_PIN);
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
    
    // Stop and delete hardware timer
    if (pps_pulse_timer != NULL)
    {
        esp_timer_stop(pps_pulse_timer);
        esp_timer_delete(pps_pulse_timer);
        pps_pulse_timer = NULL;
    }
    
    // Remove ISR handler
    ret = gpio_isr_handler_remove(PPS_PIN);
    if (ret != ESP_OK)
    {
        //ESP_LOGE(TAG, "PPS GPIO ISR handler remove failed: %s", esp_err_to_name(ret));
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
    
    //ESP_LOGI(TAG, "PPS GPIO interrupt deinitialized successfully");
    return ESP_OK;
}

/**
 * @brief Initialize PPS filtered output GPIO
 * 
 * Configures GPIO pin for PPS filtered output (1Hz signal).
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t pps_filtered_gpio_init(void)
{
    // Configure PPS filtered output pin
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << PPS_FILTERED_PIN),
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
    };
    
    esp_err_t ret = gpio_config(&io_conf);
    if (ret != ESP_OK)
    {
        //ESP_LOGE(TAG, "Failed to configure PPS filtered output GPIO: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Set initial state to LOW using direct register access
    GPIO.out_w1tc = (1ULL << PPS_FILTERED_PIN);
    
    //ESP_LOGI(TAG, "PPS filtered output GPIO initialized on pin %d", PPS_FILTERED_PIN);
    return ESP_OK;
}

/**
 * @brief Deinitialize PPS filtered output GPIO
 * 
 * Cleans up PPS filtered output GPIO resources.
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t pps_filtered_gpio_deinit(void)
{
    // Set pin to LOW before deinitializing using direct register access
    GPIO.out_w1tc = (1ULL << PPS_FILTERED_PIN);
    
    // Reset pin configuration
    gpio_reset_pin(PPS_FILTERED_PIN);
    
    //ESP_LOGI(TAG, "PPS filtered output GPIO deinitialized");
    return ESP_OK;
}
