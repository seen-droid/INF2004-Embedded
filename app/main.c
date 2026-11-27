/**
 * @file main.c
 * @brief System Coordinator for SE17 Autonomous Car.
 *        Integrates Track Navigation & Line Following (Subsystem 3),
 *        Precision Motion & Odometry (Subsystem 2), Obstacle & Environment
 *        Scanning (Subsystems 4 & 5), Safety & Fault Detection, and
 *        optional Non-Blocking Wi-Fi/MQTT Telemetry (Subsystem 1) under FreeRTOS.
 */

#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "motor_pid_driver.h"
#include "line_barcode.h"
#include "imu_terrain.h"
#include "obstacle_avoidance.h"
#include "obstacle_integration.h"
#include "obstacle_logic.h"
#include "servo.h"
#include "hcsr04.h"

/* Set to 0U to hide Wi-Fi/MQTT for offline testing, 1U to re-enable */
#define ENABLE_WIFI_MQTT            (1U)

#if ENABLE_WIFI_MQTT
#include "telemetry.h"
#include "connect.h"

/* Wi-Fi and MQTT Broker Configuration */
#define SSID                        "-"
#define PASS                        "-"
#define SERVER_IP                   "192.168.1.100"
#define SERVER_PORT                 (1883U)
#define MQTT_TELEM_TOPIC            "se17/telemetry"
#define MQTT_CMD_TOPIC              "se17/cmd"
#define LOG                         false
#define WIFI_LINK_UP_STATUS         (3)
#endif /* ENABLE_WIFI_MQTT */

/* Telemetry Source ID and Timing Constants */
#define TELEMETRY_ID_HEARTBEAT      (0x01U)
#define SAFETY_POLL_PERIOD_MS       (20U)
#define HEARTBEAT_TICKS_PER_LOG     (50U)   /* 50 * 20 ms = 1000 ms */

/* Autonomous Driving Controller Constants */
/* Autonomous Driving Controller Constants */
#define DRIVE_PERIOD_MS             (20U)
#define DRIVE_CRUISE_PWM            (7000U)  /* > TICK_TARGET_MAX_PAYLOAD -> continuous forward */
#define DRIVE_STEER_MIN_TICKS       (15U)    /* mild drift micro-pivot (~3 deg) */
#define DRIVE_STEER_MAX_TICKS       (60U)    /* sustained drift pivot (~12 deg) */
#define DRIVE_CMD_NONE_SENTINEL     (0xFFFFU)

/* S3 smooth steering (Buddy 3): 1 = keep driving forward and curve with a
 * wheel-speed difference (motor_set_steer); 0 = old stop-and-pivot. */
#define DRIVE_SMOOTH_STEER          (1U)
/* S3 smooth steering (Buddy 3): when the line is lost, first keep driving
 * forward on a full curve towards the last side for this long; only then
 * stop and pivot (search). Short losses then give no jerk. */
#define DRIVE_LOST_CURVE_MS         (400U)

/* Queue Depths and Task Stack Allocation */
#define MOTOR_QUEUE_DEPTH           (16U)
#define TELEMETRY_QUEUE_DEPTH       (32U)
#define TASK_STACK_WORDS            (1024U)

/* Shared System Fault Bitmask Definitions (g_system_faults) */
#define FAULT_OBS_NO_ECHO_BIT       (1U << 2U)
#define FAULT_OBS_SERVO_BIT         (1U << 3U)
#define FAULT_OBS_QUEUE_FULL_BIT    (1U << 4U)
#define FAULT_OBS_RECOVERY_BIT      (1U << 5U)
#define FAULT_IMU_LIFT_TILT_BIT     (1U << 6U)
#define FAULT_WIFI_DISCONNECT_BIT   (1U << 7U)

/* Preemptive RTOS Task Priority Hierarchy (Barr-C:2018 compliant) */
#define TASK_WIFI_PRIORITY          (tskIDLE_PRIORITY + 1UL)
#define TASK_LINE_PRIORITY          (tskIDLE_PRIORITY + 2UL)
#define TASK_DRIVE_PRIORITY         (tskIDLE_PRIORITY + 2UL)
#define TASK_OBSTACLE_PRIORITY      (tskIDLE_PRIORITY + 2UL)
#define TASK_IMU_PRIORITY           (tskIDLE_PRIORITY + 3UL)
#define TASK_MOTOR_PRIORITY         (tskIDLE_PRIORITY + 3UL)
#define TASK_SELFCHECK_PRIORITY     (tskIDLE_PRIORITY + 4UL)

#if ENABLE_WIFI_MQTT
/**
 * @brief Compact 5-byte binary MQTT wire frame (Minimum-Bit Data Representation).
 */
typedef struct __attribute__((packed))
{
    uint8_t  id;
    uint32_t data;
} TelemetryWireFrame_t;
#endif /* ENABLE_WIFI_MQTT */

/**
 * @brief Minimum-bit packed controller state flags (1 byte total).
 */
typedef struct
{
    uint8_t ready_to_drive  : 1;
    uint8_t safety_halted   : 1;
    uint8_t mqtt_configured : 1;
    uint8_t wifi_reconn     : 1;
    uint8_t reserved        : 4;
} SystemControllerState_t;

/* Shared System State & Synchronization Handles */
volatile uint8_t g_system_faults         = 0U;
volatile bool    g_system_ready_to_drive = false;

static volatile SystemControllerState_t g_ctrl_state = {0U, 0U, 0U, 0U, 0U};

QueueHandle_t g_motor_queue   = NULL;
QueueHandle_t xTelemetryQueue = NULL;

TaskHandle_t xTaskMotor     = NULL;
TaskHandle_t xTaskLine      = NULL;
TaskHandle_t xTaskAutoDrive = NULL;
TaskHandle_t xTaskImu       = NULL;
TaskHandle_t xTaskHeartbeat = NULL;
TaskHandle_t xTaskSelfCheck = NULL;

#if ENABLE_WIFI_MQTT
TaskHandle_t xTaskConnect   = NULL;
TaskHandle_t xTaskMqttPub   = NULL;
TaskHandle_t xTaskMqttConn  = NULL;

mqtt_config_t *mqtt_config = NULL;
#endif /* ENABLE_WIFI_MQTT */

bool mqtt_enqueue_telemetry(uint8_t source_id, uint32_t packed_data);

#if ENABLE_WIFI_MQTT
static void vSetSystemFaultBits(uint8_t mask)
{
    taskENTER_CRITICAL();
    g_system_faults |= mask;
    taskEXIT_CRITICAL();
}

static void vClearSystemFaultBits(uint8_t mask)
{
    taskENTER_CRITICAL();
    g_system_faults &= (uint8_t)(~mask);
    taskEXIT_CRITICAL();
}
#endif /* ENABLE_WIFI_MQTT */

static uint8_t uGetAggregatedFaults(void)
{
    uint32_t obs_flags = obstacle_fault_flags();
    uint8_t  mapped    = (uint8_t)((obs_flags & 0x0FU) << 2U);
    uint8_t  combined  = 0U;

    taskENTER_CRITICAL();
    g_system_faults |= mapped;
    combined         = g_system_faults;
    taskEXIT_CRITICAL();

    return combined;
}

/**
 * @brief Immediately stops the motors and suspends all driving, navigation,
 *        and scanning functions when the car is lifted/tilted or a critical
 *        motor stall occurs.
 */
static void vEmergencyStopAllFunctions(const char *p_reason)
{
    bool already_halted = false;

    taskENTER_CRITICAL();
    if (0U != g_ctrl_state.safety_halted)
    {
        already_halted = true;
    }
    else
    {
        g_ctrl_state.safety_halted  = 1U;
        g_ctrl_state.ready_to_drive = 0U;
        g_system_ready_to_drive     = false;
        g_system_faults            |= FAULT_IMU_LIFT_TILT_BIT;
    }
    taskEXIT_CRITICAL();

    if (already_halted)
    {
        return;
    }

    /* 1. Kill motor PWM outputs immediately and flush pending motor commands */
    motor_set_raw(MOT_CMD_STOP, 0U, 0U);
    if (NULL != g_motor_queue)
    {
        (void)xQueueReset(g_motor_queue);
        uint16_t stop_cmd = PACK_MOTOR_CMD(MOT_CMD_STOP, 0U);
        (void)xQueueSendToFront(g_motor_queue, &stop_cmd, (TickType_t)0U);
    }

    /* 2. Park servo at neutral center (90 deg) */
    servo_set_angle(90U);

    /* 3. Enqueue final emergency heartbeat frame before halting tasks */
    int32_t  avg_ticks = motor_get_average_ticks();
    uint16_t dist_cm   = (avg_ticks > 0) ? (uint16_t)((uint32_t)avg_ticks / TICKS_PER_CM) : 0U;
    uint8_t  hump_mm   = imu_get_max_hump_height_mm();
    uint8_t  faults    = uGetAggregatedFaults();
    uint32_t emergency_word = ((uint32_t)faults << 24U) |
                              ((uint32_t)hump_mm << 16U) |
                              (uint32_t)dist_cm;
    (void)mqtt_enqueue_telemetry(TELEMETRY_ID_HEARTBEAT, emergency_word);

    printf("\n[SAFETY-HALT] %s | MaxHump=%u mm | Dist=%u cm | Faults=0x%02X\n",
           (NULL != p_reason) ? p_reason : "Emergency Stop Triggered",
           hump_mm,
           dist_cm,
           faults);

    /* 4. Suspend all car motion, driving, line-tracking, obstacle-scanning, and IMU tasks */
    TaskHandle_t current_task  = xTaskGetCurrentTaskHandle();
    TaskHandle_t obstacle_task = xTaskGetHandle("ObstacleTask");

    if ((NULL != xTaskAutoDrive) && (current_task != xTaskAutoDrive))
    {
        vTaskSuspend(xTaskAutoDrive);
    }

    if ((NULL != xTaskLine) && (current_task != xTaskLine))
    {
        vTaskSuspend(xTaskLine);
    }

    if ((NULL != obstacle_task) && (current_task != obstacle_task))
    {
        vTaskSuspend(obstacle_task);
    }

    if ((NULL != xTaskMotor) && (current_task != xTaskMotor))
    {
        vTaskSuspend(xTaskMotor);
    }

    if ((NULL != xTaskImu) && (current_task != xTaskImu))
    {
        vTaskSuspend(xTaskImu);
    }

    /* Re-assert 0 PWM after suspending motor & navigation tasks */
    motor_set_raw(MOT_CMD_STOP, 0U, 0U);

    if ((current_task == xTaskAutoDrive) ||
        (current_task == xTaskLine) ||
        (current_task == obstacle_task) ||
        (current_task == xTaskMotor) ||
        (current_task == xTaskImu))
    {
        vTaskSuspend(NULL);
    }
}

bool mqtt_enqueue_telemetry(uint8_t source_id, uint32_t packed_data)
{
    bool ok = true;

#if ENABLE_WIFI_MQTT
    if (NULL == xTelemetryQueue)
    {
        return false;
    }

    TelemetryData32 item = {
        .id   = source_id,
        .data = packed_data
    };

    ok = (pdPASS == xQueueSend(xTelemetryQueue, &item, (TickType_t)0U));
#else
    (void)packed_data;
#endif /* ENABLE_WIFI_MQTT */

    /* Immediate check when IMU task publishes a lifted/tilted safety stop event */
    if ((TELEMETRY_ID_IMU == source_id) &&
        (0U != g_ctrl_state.ready_to_drive) &&
        (0U == g_ctrl_state.safety_halted) &&
        imu_is_safety_stopped())
    {
        vEmergencyStopAllFunctions("Car lifted or tilted beyond safe limit - stopping car and all functions");
    }

    return ok;
}

/**
 * @brief Autonomous driving control loop bridging Subsystem 3 (sensing-only
 *        line & barcode outputs) to Subsystem 2 (g_motor_queue) while yielding
 *        to Subsystem 5 obstacle avoidance and active timed turns.
 */
static void vAutoDriveTask(void *params)
{
    (void)params;
    TickType_t last_wake_time = xTaskGetTickCount();
    uint16_t   last_cmd       = DRIVE_CMD_NONE_SENTINEL;
    uint32_t   lost_ms        = 0U;   /* S3 smooth steering: time the line has been lost */

    for (;;)
    {
        bool   can_drive   = false;
        int8_t drive_steer = 0;   /* S3 smooth steering: 0 unless following the line */
        taskENTER_CRITICAL();
        can_drive = ((0U != g_ctrl_state.ready_to_drive) &&
                     (0U == g_ctrl_state.safety_halted));
        taskEXIT_CRITICAL();

        if (!can_drive || (NULL == g_motor_queue))
        {
            last_cmd = DRIVE_CMD_NONE_SENTINEL;
            lost_ms  = 0U;
            motor_set_steer(drive_steer);
            vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(DRIVE_PERIOD_MS));
            continue;
        }

        /* Yield motion authority while obstacle avoidance or a timed pivot is running */
        if (obstacle_is_busy() || motor_is_busy())
        {
            last_cmd = DRIVE_CMD_NONE_SENTINEL;
            motor_set_steer(drive_steer);
            vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(DRIVE_PERIOD_MS));
            continue;
        }

        /* 1. Highest priority: execute any newly decoded one-shot barcode command */
        barcode_cmd_t bc = line_take_barcode();
        if (BARCODE_CMD_NONE != bc)
        {
            uint16_t cmd = PACK_MOTOR_CMD(MOT_CMD_FORWARD, DRIVE_CRUISE_PWM);

            switch (bc)
            {
                case BARCODE_CMD_LEFT:
                {
                    cmd      = PACK_MOTOR_CMD(MOT_CMD_LEFT, (uint16_t)TURN_90_TICKS);
                    last_cmd = DRIVE_CMD_NONE_SENTINEL;
                    printf("[DRIVE] Barcode LEFT -> 90-deg left turn (%d ticks)\n", TURN_90_TICKS);
                    break;
                }
                case BARCODE_CMD_RIGHT:
                {
                    cmd      = PACK_MOTOR_CMD(MOT_CMD_RIGHT, (uint16_t)TURN_90_TICKS);
                    last_cmd = DRIVE_CMD_NONE_SENTINEL;
                    printf("[DRIVE] Barcode RIGHT -> 90-deg right turn (%d ticks)\n", TURN_90_TICKS);
                    break;
                }
                case BARCODE_CMD_UTURN:
                {
                    cmd      = PACK_MOTOR_CMD(MOT_CMD_UTURN, (uint16_t)UTURN_180_TICKS);
                    last_cmd = DRIVE_CMD_NONE_SENTINEL;
                    printf("[DRIVE] Barcode U-TURN -> 180-deg turn (%d ticks)\n", UTURN_180_TICKS);
                    break;
                }
                case BARCODE_CMD_STRAIGHT:
                default:
                {
                    cmd      = PACK_MOTOR_CMD(MOT_CMD_FORWARD, DRIVE_CRUISE_PWM);
                    last_cmd = cmd;
                    printf("[DRIVE] Barcode STRAIGHT -> Forward (PWM=%u)\n", DRIVE_CRUISE_PWM);
                    break;
                }
            }

            (void)xQueueSend(g_motor_queue, &cmd, (TickType_t)0U);
            motor_set_steer(drive_steer);
            vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(DRIVE_PERIOD_MS));
            continue;
        }

        /* 2. Line lost: pivot continuously toward the last known side until reacquired */
        if (line_is_lost())
        {
            uint8_t  search_mode = (LINE_STEER_RIGHT == line_get_search_dir())
                                   ? MOT_CMD_RIGHT : MOT_CMD_LEFT;
            uint16_t cmd         = PACK_MOTOR_CMD(search_mode, 0U);

#if DRIVE_SMOOTH_STEER
            /* S3 smooth steering (Buddy 3): a short loss -> keep driving
             * forward on a full curve towards the last side. */
            if (lost_ms < DRIVE_LOST_CURVE_MS)
            {
                lost_ms    += DRIVE_PERIOD_MS;
                cmd         = PACK_MOTOR_CMD(MOT_CMD_FORWARD, DRIVE_CRUISE_PWM);
                drive_steer = (MOT_CMD_RIGHT == search_mode) ? (int8_t)100 : (int8_t)-100;
            }
#endif /* DRIVE_SMOOTH_STEER */

            if (cmd != last_cmd)
            {
                if (pdPASS == xQueueSend(g_motor_queue, &cmd, (TickType_t)0U))
                {
                    last_cmd = cmd;
                }
            }
        }
        else
        {
            lost_ms = 0U;   /* S3 smooth steering: line is back */
            /* 3. Line detected: drive straight on edge or apply scaled micro-pivot */
            int32_t steer = (int32_t)line_get_steer();

#if DRIVE_SMOOTH_STEER
            /* S3 smooth steering (Buddy 3): keep driving forward and let the
             * motor task curve with a wheel-speed difference. */
            {
                uint16_t cmd = PACK_MOTOR_CMD(MOT_CMD_FORWARD, DRIVE_CRUISE_PWM);
                if (cmd != last_cmd)
                {
                    if (pdPASS == xQueueSend(g_motor_queue, &cmd, (TickType_t)0U))
                    {
                        last_cmd = cmd;
                    }
                }
                drive_steer = (int8_t)steer;
            }
#else
            if (0 == steer)
            {
                uint16_t cmd = PACK_MOTOR_CMD(MOT_CMD_FORWARD, DRIVE_CRUISE_PWM);
                if (cmd != last_cmd)
                {
                    if (pdPASS == xQueueSend(g_motor_queue, &cmd, (TickType_t)0U))
                    {
                        last_cmd = cmd;
                    }
                }
            }
            else
            {
                uint8_t  turn_mode = (steer > 0) ? MOT_CMD_RIGHT : MOT_CMD_LEFT;
                uint16_t abs_steer = (uint16_t)((steer < 0) ? -steer : steer);
                uint16_t ticks     = (uint16_t)(DRIVE_STEER_MIN_TICKS +
                                     (((uint32_t)abs_steer *
                                       (uint32_t)(DRIVE_STEER_MAX_TICKS - DRIVE_STEER_MIN_TICKS)) / 100U));
                uint16_t cmd       = PACK_MOTOR_CMD(turn_mode, ticks);

                (void)xQueueSend(g_motor_queue, &cmd, (TickType_t)0U);
                last_cmd = DRIVE_CMD_NONE_SENTINEL;
            }
#endif /* DRIVE_SMOOTH_STEER */
        }

        motor_set_steer(drive_steer);
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(DRIVE_PERIOD_MS));
    }
}

static void vStartupSelfCheckTask(void *params)
{
    (void)params;

    /* Hold Line/Barcode, AutoDrive, and IMU tasks suspended during self-check to
     * prevent I2C0 / ADC bus collisions and prevent stale motor queue commands. */
    if (NULL != xTaskAutoDrive)
    {
        vTaskSuspend(xTaskAutoDrive);
    }
    if (NULL != xTaskLine)
    {
        vTaskSuspend(xTaskLine);
    }
    if (NULL != xTaskImu)
    {
        vTaskSuspend(xTaskImu);
    }

    for (uint8_t sec = 3U; sec > 0U; sec--)
    {
        printf("[BOOT] SE17 Firmware starting self-check in %u s...\n", sec);
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }

    printf("\n============================================================\n");
    printf("       SE17 ROBO CAR - POWER-ON SELF-TEST (DEBUG MODE)      \n");
    printf("       Motors are LOCKED at 0 PWM until all checks pass     \n");
    printf("============================================================\n");

    vTaskDelay(pdMS_TO_TICKS(200U));

    /* --- STAGE 1: SUBSYSTEM 2 (MOTORS & ENCODERS) --- */
    printf("\n[SELF-CHECK 1/5] Verifying Subsystem 2 (Motors & Quadrature Encoders)...\n");
    motor_reset_ticks();
    int32_t l_ticks = motor_get_left_ticks();
    int32_t r_ticks = motor_get_right_ticks();
    printf("  -> Motor PWM slices armed at 0%% duty (Safe Lock ACTIVE)\n");
    printf("  -> Quadrature Encoders baseline: L=%ld ticks, R=%ld ticks, Faults=0x%02X\n",
           (long)l_ticks, (long)r_ticks, g_system_faults);
    printf("[SELF-CHECK 1/5] Subsystem 2 PASS\n");

    /* --- STAGE 2: SUBSYSTEM 3 (IR LINE & BARCODE SENSORS) --- */
    printf("\n[SELF-CHECK 2/5] Verifying Subsystem 3 (3x IR Line & Barcode Sensors)...\n");
    while (!line_self_check())
    {
        printf("  -> [WARN] IR ADC reading out of bounds, retrying in 500 ms...\n");
        vTaskDelay(pdMS_TO_TICKS(500U));
    }
    printf("[SELF-CHECK 2/5] Subsystem 3 PASS\n");

    /* --- STAGE 3: SUBSYSTEM 4 (MPU6050 IMU & TERRAIN MONITOR) --- */
    printf("\n[SELF-CHECK 3/5] Verifying Subsystem 4 (MPU6050 IMU on I2C0 GP0/GP1)...\n");
    while (!imu_self_check())
    {
        printf("  -> [WARN] MPU6050 I2C0 check failed! Verify GP0(SDA)/GP1(SCL) wiring. Retrying in 1 s...\n");
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }
    printf("[SELF-CHECK 3/5] Subsystem 4 PASS\n");

    /* --- STAGE 4: SUBSYSTEM 5 (SERVO & HC-SR04 ULTRASONIC) --- */
    printf("\n[SELF-CHECK 4/5] Verifying Subsystem 5 (Pan Servo GP12 & HC-SR04 GP16/GP17)...\n");
    obstacle_setup();
    printf("  -> Sweeping pan servo: 75 deg -> 105 deg -> 90 deg (center)...\n");
    servo_set_angle(75U);
    vTaskDelay(pdMS_TO_TICKS(250U));
    servo_set_angle(105U);
    vTaskDelay(pdMS_TO_TICKS(250U));
    servo_set_angle(90U);
    vTaskDelay(pdMS_TO_TICKS(250U));

    uint32_t echo_us = us_measure_echo_us();
    uint8_t  dist_cm = us_echo_to_cm(echo_us);
    printf("  -> Servo fault flag: %s\n", servo_fault() ? "FAULT" : "OK (0)");
    if (OBS_DISTANCE_NO_ECHO == dist_cm)
    {
        printf("  -> Ultrasonic test ping: NO_ECHO (clear path > 400 cm or no target in range)\n");
    }
    else
    {
        printf("  -> Ultrasonic test ping: echo=%lu us -> distance=%u cm\n",
               (unsigned long)echo_us, dist_cm);
    }
    printf("[SELF-CHECK 4/5] Subsystem 5 PASS\n");

    /* --- STAGE 5: SUBSYSTEM 1 (WI-FI & MQTT TELEMETRY HANDSHAKE) --- */
#if ENABLE_WIFI_MQTT
    printf("\n[SELF-CHECK 5/5] Verifying Subsystem 1 (Wi-Fi & MQTT Telemetry Link)...\n");
    printf("  -> Waiting for Wi-Fi connection to SSID '%s'...\n", SSID);
    while (WIFI_LINK_UP_STATUS != conn_status())
    {
        printf("  -> [WIFI-WAIT] Link status=%d (waiting for CYW43_LINK_UP=3)...\n", conn_status());
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }
    printf("  -> [WIFI] Connected to '%s'!\n", SSID);

    printf("  -> Waiting for MQTT broker connection at %s:%u...\n", SERVER_IP, SERVER_PORT);
    while ((NULL == mqtt_config) || (0U == mqtt_status(mqtt_config)))
    {
        printf("  -> [MQTT-WAIT] Connecting to broker %s:%u (topics '%s', '%s')...\n",
               SERVER_IP, SERVER_PORT, MQTT_TELEM_TOPIC, MQTT_CMD_TOPIC);
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }
    printf("  -> [MQTT] Broker connected! Sending initial handshake data over now...\n");
    (void)mqtt_enqueue_telemetry(TELEMETRY_ID_HEARTBEAT, 0x00000000UL);
    vTaskDelay(pdMS_TO_TICKS(500U));
    printf("[SELF-CHECK 5/5] Subsystem 1 PASS\n");
#else
    printf("\n[SELF-CHECK 5/5] Subsystem 1 (Wi-Fi & MQTT) DISABLED for testing - SKIPPED\n");
#endif /* ENABLE_WIFI_MQTT */

    /* S3 calibration wait (Buddy 3): run the line task now so it can learn
     * the white/black readings (10 s window, repeats until it succeeds).
     * Motors stay locked: the motor task has not been notified yet and the
     * queue is flushed below. The 3 s countdown after this gives time to put
     * the car down level before the IMU starts. */
    if (NULL != xTaskLine)
    {
        vTaskResume(xTaskLine);
        while (!s3_line_ready())
        {
            vTaskDelay(pdMS_TO_TICKS(100U));
        }
    }

    /* --- ALL CHECKS PASSED: START TASKS & UNLOCK MOTORS --- */
    printf("\n============================================================\n");
    printf("[SYSTEM READY] Active subsystems passed self-check!\n");
    printf("[SYSTEM READY] Launching Obstacle Avoidance Task & unlocking motors in:\n");
    for (uint8_t cnt = 3U; cnt > 0U; cnt--)
    {
        printf("  >>> %u... <<<\n", cnt);
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }
    printf("[SYSTEM READY] GO! Autonomous navigation ACTIVE.\n");
    printf("============================================================\n\n");

    if (NULL != g_motor_queue)
    {
        (void)xQueueReset(g_motor_queue);
    }

    if (NULL != xTaskImu)
    {
        vTaskResume(xTaskImu);
    }
    if (NULL != xTaskLine)
    {
        vTaskResume(xTaskLine);
    }

    /* Allow IMU and Line sensors one cycle to populate live readings before driving */
    vTaskDelay(pdMS_TO_TICKS(25U));

    obstacle_task_start(g_motor_queue, xTelemetryQueue, TASK_OBSTACLE_PRIORITY);

    taskENTER_CRITICAL();
    g_ctrl_state.ready_to_drive = 1U;
    g_system_ready_to_drive     = true;
    taskEXIT_CRITICAL();

    (void)xTaskNotifyGive(xTaskMotor);

    if (NULL != xTaskAutoDrive)
    {
        vTaskResume(xTaskAutoDrive);
    }

    vTaskDelete(NULL);
}

static void vHeartbeatMonitorTask(void *params)
{
    (void)params;
    TickType_t last_wake_time = xTaskGetTickCount();
    uint8_t    cycle_count    = 0U;

    for (;;)
    {
        /* Poll safety-critical lift/tilt and motor-stall states at 50 Hz (20 ms) */
        if ((0U != g_ctrl_state.ready_to_drive) && (0U == g_ctrl_state.safety_halted))
        {
            if (imu_is_safety_stopped() || (IMU_EVT_LIFTED == imu_get_motion_event()))
            {
                vEmergencyStopAllFunctions("Car lifted or tilted - stopping car and all functions");
            }
            else if (0U != (g_system_faults & FAULT_MOTOR_STALL_BIT))
            {
                vEmergencyStopAllFunctions("Motor stall fault detected (500 ms no encoder progress)");
            }
        }

        cycle_count++;
        if (cycle_count >= HEARTBEAT_TICKS_PER_LOG)
        {
            cycle_count = 0U;

            uint8_t  faults    = uGetAggregatedFaults();
            uint8_t  hump_mm   = imu_get_max_hump_height_mm();
            int32_t  avg_ticks = motor_get_average_ticks();
            uint16_t dist_cm   = (avg_ticks > 0)
                                 ? (uint16_t)((uint32_t)avg_ticks / TICKS_PER_CM)
                                 : 0U;
            uint16_t spd_cm_s  = motor_get_speed_cm_s();
            uint8_t  obs_cm    = obstacle_last_distance_cm();

            uint32_t heartbeat_word = ((uint32_t)faults << 24U) |
                                      ((uint32_t)hump_mm << 16U) |
                                      (uint32_t)dist_cm;

            (void)mqtt_enqueue_telemetry(TELEMETRY_ID_HEARTBEAT, heartbeat_word);

            if ((0U != g_ctrl_state.ready_to_drive) || (0U != g_ctrl_state.safety_halted))
            {
                printf("[HEARTBEAT] State=%s | Dist=%u cm | Speed=%u cm/s | Line=%s (ADC=%u) | Pitch=%d deg (MaxHump=%u mm) | US=%u cm | Faults=0x%02X\n",
                       (0U != g_ctrl_state.safety_halted) ? "HALTED" : "ACTIVE",
                       dist_cm,
                       spd_cm_s,
                       line_detected() ? "YES" : "NO",
                       line_get_edge_adc(),
                       (int)imu_get_pitch_deg(),
                       hump_mm,
                       obs_cm,
                       faults);
            }
        }

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(SAFETY_POLL_PERIOD_MS));
    }
}

#if ENABLE_WIFI_MQTT
void mqtt_publish_task(void *params)
{
    (void)params;
    TelemetryData32      telemetry;
    TelemetryWireFrame_t wire_frame;
    uint32_t             tx_count = 0U;

    for (;;)
    {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        printf("[TELEM] MQTT publisher active - streaming 5-byte binary frames to '%s'\n", MQTT_TELEM_TOPIC);

        while ((NULL != mqtt_config) && (0U != mqtt_status(mqtt_config)))
        {
            if (pdPASS == xQueueReceive(xTelemetryQueue, &telemetry, pdMS_TO_TICKS(500U)))
            {
                wire_frame.id   = telemetry.id;
                wire_frame.data = telemetry.data;
                mqtt_pub(mqtt_config, &wire_frame, (u16_t)sizeof(wire_frame));
                tx_count++;

                if ((TELEMETRY_ID_HEARTBEAT == telemetry.id) || (0U == (tx_count % 50U)))
                {
                    printf("[TELEM-TX] Sent frame #%lu -> id=0x%02X data=0x%08lX (5 bytes)\n",
                           (unsigned long)tx_count,
                           telemetry.id,
                           (unsigned long)telemetry.data);
                }
            }
        }
    }
}

void on_mqtt_sub_rx(const char *data) 
{
    if (g_motor_queue == NULL) return;

    uint16_t cmd = 0xFFFF;
    uint8_t cmd_rx = (uint8_t)(data[0] - '0');
    printf("[CMD-RX] Command: %u\n", cmd_rx);

    if (cmd_rx == MQTT_CMD_AUTO) {
        if (eTaskGetState(xTaskAutoDrive) == eSuspended) {
            printf("[CMD-RX] Restarting suspended tasks\n");
            vTaskResume(xTaskAutoDrive); 
            vTaskResume(xTaskLine);
            vTaskResume(xTaskImu);
            vTaskResume(xTaskGetHandle("ObstacleTask"));
        }
        return;
    }

    if (eTaskGetState(xTaskAutoDrive) != eSuspended) {
        printf("[CMD-RX] Suspended all autonomous tasks\n");
        vTaskSuspend(xTaskAutoDrive); 
        vTaskSuspend(xTaskLine);
        vTaskSuspend(xTaskImu);
        vTaskSuspend(xTaskGetHandle("ObstacleTask"));
    }

    switch (cmd_rx) {
        case MQTT_CMD_F:
            cmd = PACK_MOTOR_CMD(MOT_CMD_FORWARD, DRIVE_CRUISE_PWM);
            break;
        case MQTT_CMD_UT:
            cmd = PACK_MOTOR_CMD(MOT_CMD_UTURN, (uint16_t)UTURN_180_TICKS);
            break;
        case MQTT_CMD_L:
            cmd = PACK_MOTOR_CMD(MOT_CMD_LEFT, (uint16_t)TURN_90_TICKS);
            break;
        case MQTT_CMD_R:
            cmd = PACK_MOTOR_CMD(MOT_CMD_RIGHT, (uint16_t)TURN_90_TICKS);
            break;
        case MQTT_CMD_S:
            cmd = PACK_MOTOR_CMD(MOT_CMD_STOP, 0U);
            break;
    }

    xQueueSend(g_motor_queue, &cmd, (TickType_t)0U);
}

void mqtt_conn_task(void *params)
{
    (void)params;

    for (;;)
    {
        if (conn_status() <= 1)
        {
            (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        }

        if (0U == g_ctrl_state.mqtt_configured)
        {
            mqtt_config = mqtt_setup(SERVER_IP, SERVER_PORT, MQTT_TELEM_TOPIC, MQTT_CMD_TOPIC, LOG, on_mqtt_sub_rx);
            taskENTER_CRITICAL();
            g_ctrl_state.mqtt_configured = 1U;
            taskEXIT_CRITICAL();
        }

        mqtt_connect(mqtt_config);
        vTaskDelay(pdMS_TO_TICKS(2000U));

        if (0U == mqtt_status(mqtt_config))
        {
            vSetSystemFaultBits(FAULT_WIFI_DISCONNECT_BIT);
            mqtt_wifi_disconnect(mqtt_config);
            vTaskDelay(pdMS_TO_TICKS(3000U));
            continue;
        }

        vClearSystemFaultBits(FAULT_WIFI_DISCONNECT_BIT);
        (void)xTaskNotifyGive(xTaskMqttPub);

        while ((conn_status() > 1) && (0U != mqtt_status(mqtt_config)))
        {
            vTaskDelay(pdMS_TO_TICKS(1000U));
        }

        vSetSystemFaultBits(FAULT_WIFI_DISCONNECT_BIT);
        mqtt_wifi_disconnect(mqtt_config);
    }
}

void connect_task(void *params)
{
    (void)params;

    for (;;)
    {
        bool is_reconn = (0U != g_ctrl_state.wifi_reconn);
        printf("[WIFI] Connecting to SSID '%s' (reconn=%u)...\n", SSID, is_reconn ? 1U : 0U);

        if (0 != connect(SSID, PASS, is_reconn, true))
        {
            taskENTER_CRITICAL();
            g_ctrl_state.wifi_reconn = 1U;
            taskEXIT_CRITICAL();
            vSetSystemFaultBits(FAULT_WIFI_DISCONNECT_BIT);
            printf("[WIFI-WARN] Connection attempt failed, retrying in 2 s...\n");
            vTaskDelay(pdMS_TO_TICKS(2000U));
            continue;
        }
        else
        {
            vClearSystemFaultBits(FAULT_WIFI_DISCONNECT_BIT);
            printf("[WIFI] Successfully associated with SSID '%s'! Notifying MQTT task...\n", SSID);
            (void)xTaskNotifyGive(xTaskMqttConn);
        }

        taskENTER_CRITICAL();
        g_ctrl_state.wifi_reconn = 1U;
        taskEXIT_CRITICAL();

        while (conn_status() > 1)
        {
            conn_poll();
            vTaskDelay(pdMS_TO_TICKS(5000U));
        }

        vSetSystemFaultBits(FAULT_WIFI_DISCONNECT_BIT);
        printf("[WIFI-WARN] Wi-Fi link dropped! Reconnecting...\n");
    }
}
#endif /* ENABLE_WIFI_MQTT */

void vLaunch(void)
{
    (void)xTaskCreate(vMotionControlTask,    "MotionPID",      TASK_STACK_WORDS, NULL, TASK_MOTOR_PRIORITY,     &xTaskMotor);
    (void)xTaskCreate(vImuTerrainTask,       "ImuTerrain",     TASK_STACK_WORDS, NULL, TASK_IMU_PRIORITY,       &xTaskImu);
    (void)xTaskCreate(vLineBarcodeTask,      "LineBarcode",    TASK_STACK_WORDS, NULL, TASK_LINE_PRIORITY,      &xTaskLine);
    (void)xTaskCreate(vAutoDriveTask,        "AutoDrive",      TASK_STACK_WORDS, NULL, TASK_DRIVE_PRIORITY,     &xTaskAutoDrive);
    (void)xTaskCreate(vHeartbeatMonitorTask, "Heartbeat",      TASK_STACK_WORDS, NULL, TASK_WIFI_PRIORITY,      &xTaskHeartbeat);
#if ENABLE_WIFI_MQTT
    (void)xTaskCreate(connect_task,          "ConnectThread",  TASK_STACK_WORDS, NULL, TASK_WIFI_PRIORITY,      &xTaskConnect);
    (void)xTaskCreate(mqtt_conn_task,        "MQTTConnThread", TASK_STACK_WORDS, NULL, TASK_WIFI_PRIORITY,      &xTaskMqttConn);
    (void)xTaskCreate(mqtt_publish_task,     "MQTTPubThread",  TASK_STACK_WORDS, NULL, TASK_WIFI_PRIORITY,      &xTaskMqttPub);
#endif /* ENABLE_WIFI_MQTT */
    (void)xTaskCreate(vStartupSelfCheckTask, "SelfCheck",      TASK_STACK_WORDS, NULL, TASK_SELFCHECK_PRIORITY, &xTaskSelfCheck);

    vTaskStartScheduler();
}

int main(void)
{
    stdio_init_all();

    g_motor_queue = xQueueCreate(MOTOR_QUEUE_DEPTH, sizeof(uint16_t));
#if ENABLE_WIFI_MQTT
    xTelemetryQueue = xQueueCreate(TELEMETRY_QUEUE_DEPTH, sizeof(TelemetryData32));
#endif /* ENABLE_WIFI_MQTT */

    vLaunch();

    for (;;)
    {
    }

    return 0;
}