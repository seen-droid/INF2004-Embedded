#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "motor_pid_driver.h"
#include "line_barcode.h"

/* Distance limit */
#define STOP_DISTANCE_CM        (50)

static void build_code39_widths(uint32_t *w, uint16_t pattern)
{
    for (uint8_t i = 0U; i < 9U; i++)
    {
        w[i] = (pattern & (1U << (8U - i))) ? 3000U : 1000U;
    }
}

/* Global handles */
QueueHandle_t g_motor_queue = NULL;
TaskHandle_t xTaskMotor = NULL;
TaskHandle_t xTaskLine = NULL;
TaskHandle_t xTaskTest = NULL;

void barcode_test_task(void *p_params)
{
    (void)p_params;

    printf("\n============================================================\n");
    printf(" BARCODE DEBUG TEST (50CM LIMIT, DEFAULT SPEED)\n");
    printf("============================================================\n");

    /* Wait for systems to initialize */
    vTaskDelay(pdMS_TO_TICKS(1000U));
    
    /* Reset wheel encoders to 0 for accurate distance tracking */
    motor_reset_ticks();
    
    /* Wake up the motor PID driver task which is waiting on ulTaskNotifyTake */
    xTaskNotifyGive(xTaskMotor);
    vTaskDelay(pdMS_TO_TICKS(100U));
    
    /* Send continuous forward command at the default cruise speed.
     * A payload of 0U tells the driver to move indefinitely at DEFAULT_CRUISE_PWM.
     */
    uint16_t fwd_cmd = PACK_MOTOR_CMD(MOT_CMD_FORWARD, 0U);
    printf("[TEST] Sending continuous forward command at default speed...\n");
    
    if (g_motor_queue != NULL)
    {
        xQueueSend(g_motor_queue, &fwd_cmd, portMAX_DELAY);
    }

    /* Track initial sensor state and counts */
    bool last_bc_state  = (gpio_get(IR_BARCODE_D0_PIN) == D0_BLACK_LEVEL);
    char last_read_char = '\0';
    int  edge_count     = 0;
    int  barcode_count  = 0;

    for (;;)
    {
        /* 1. DEBUG IR SENSOR STATE CHANGE (EDGE COUNTER) */
        bool current_bc_state = (gpio_get(IR_BARCODE_D0_PIN) == D0_BLACK_LEVEL);
        if (current_bc_state != last_bc_state)
        {
            edge_count++;
            int32_t current_ticks = motor_get_average_ticks();
            printf("[%d] [DEBUG] IR Barcode Sensor changed to: %-5s at tick: %ld\n", 
                   edge_count,
                   current_bc_state ? "BLACK" : "WHITE", 
                   (long)current_ticks);
            last_bc_state = current_bc_state;
        }

        /* 2. CHECK MAX DISTANCE LIMIT */
        int32_t ticks_travelled = motor_get_average_ticks();
        int32_t limit_ticks = STOP_DISTANCE_CM * TICKS_PER_CM;

        if (ticks_travelled >= limit_ticks)
        {
            printf("\n[TEST] Reached limit (%ld ticks). Stopping motors...\n", (long)ticks_travelled);
            uint16_t stop_cmd = PACK_MOTOR_CMD(MOT_CMD_STOP, 0U);
            xQueueSend(g_motor_queue, &stop_cmd, portMAX_DELAY);
            
            printf("============================================================\n");
            vTaskSuspend(NULL);
        }

        /* 3. CHECK FOR SUCCESSFUL BARCODE DECODE (ANY CHARACTER) */
        char current_char = line_get_last_barcode_char();
        
        if (current_char != '\0' && current_char != last_read_char)
        {
            barcode_count++;
            last_read_char = current_char;
            
            printf("\n[TEST] *** BARCODE #%d SUCCESSFULLY DECODED! ***\n", barcode_count);
            printf("[TEST] Character Read: '%c'\n", current_char);
            
            barcode_cmd_t cmd = line_get_last_barcode();
            switch (cmd)
            {
                case BARCODE_CMD_LEFT:     printf("[TEST] Command: Turn Left\n"); break;
                case BARCODE_CMD_RIGHT:    printf("[TEST] Command: Turn Right\n"); break;
                case BARCODE_CMD_STRAIGHT: printf("[TEST] Command: Go Straight\n"); break;
                case BARCODE_CMD_UTURN:    printf("[TEST] Command: U-Turn\n"); break;
                default:                   printf("[TEST] Command: None (or Unknown)\n"); break;
            }

            /* Notice there is NO stop command here. The car will continue moving 
             * so it finishes physically crossing the barcode paper. */
            printf("[TEST] Car is continuing to drive to the %d cm limit...\n", STOP_DISTANCE_CM);
        }

        /* Fast 10ms loop to catch IR sensor changes accurately */
        vTaskDelay(pdMS_TO_TICKS(10U));
    }
}

int main(void)
{
    stdio_init_all();
    
    /* Block execution until the USB serial terminal is connected */
    while (!stdio_usb_connected()) {
        sleep_ms(100);
    }

    g_motor_queue = xQueueCreate(16U, sizeof(uint16_t));

    xTaskCreate(vMotionControlTask,
                "MotionPID",
                1024U,
                NULL,
                tskIDLE_PRIORITY + 2UL,
                &xTaskMotor);

    xTaskCreate(vLineBarcodeTask,
                "LineBarcode",
                1024U,
                NULL,
                tskIDLE_PRIORITY + 2UL,
                &xTaskLine);

    xTaskCreate(barcode_test_task,
                "BarcodeTest",
                1024U,
                NULL,
                tskIDLE_PRIORITY + 1UL,
                &xTaskTest);

    vTaskStartScheduler();

    for (;;)
    {
    }

    return 0;
}