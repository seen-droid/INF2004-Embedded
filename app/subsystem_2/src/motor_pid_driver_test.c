/**
 * @file motor_pid_driver_test.c
 * @brief Standalone Subsystem 2 (Motor & PID Driver 2) verification matching
 *        TEST_LOG.md (S2-U01 .. S2-U05) and FreeRTOS parameters from main.c.
 *        Student ID: 2502399
 */

#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include "pico/stdlib.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "motor_pid_driver.h"

/* Exact Timing & Driving Constants from main.c */
#define SAFETY_POLL_PERIOD_MS       (20U)
#define DRIVE_PERIOD_MS             (20U)
#define DRIVE_CRUISE_PWM            (7000U)
#define DRIVE_STEER_MIN_TICKS       (15U)
#define DRIVE_STEER_MAX_TICKS       (60U)
#define DRIVE_CMD_NONE_SENTINEL     (0xFFFFU)
#define DRIVE_SMOOTH_STEER          (1U)
#define DRIVE_LOST_CURVE_MS         (400U)

/* Exact Queue, Stack & Priority Hierarchy from main.c */
#define MOTOR_QUEUE_DEPTH           (16U)
#define TASK_STACK_WORDS            (1024U)

#define TASK_HEARTBEAT_PRIORITY     (tskIDLE_PRIORITY + 1UL)
#define TASK_DRIVE_PRIORITY         (tskIDLE_PRIORITY + 2UL)
#define TASK_MOTOR_PRIORITY         (tskIDLE_PRIORITY + 3UL)
#define TASK_SELFCHECK_PRIORITY     (tskIDLE_PRIORITY + 4UL)

/* Test Step Durations */
#define TEST_CRUISE_MS              (2000U)
#define TEST_PIVOT_SEARCH_MS        (800U)
#define TEST_SETTLE_PAUSE_MS        (1000U)
#define TEST_TURN_TIMEOUT_MS        (5000U)
#define TEST_ESTOP_RUN_MS           (600U)

typedef struct
{
    uint8_t ready_to_drive : 1;
    uint8_t safety_halted  : 1;
    uint8_t reserved       : 6;
} TestControllerState_t;

/* Shared System State Symbols Expected by motor_pid_driver.c */
volatile uint8_t g_system_faults         = 0U;
volatile bool    g_system_ready_to_drive = false;

static volatile TestControllerState_t g_ctrl_state = {0U, 0U, 0U};

static uint8_t g_tests_passed = 0U;
static uint8_t g_tests_failed = 0U;

QueueHandle_t g_motor_queue   = NULL;
QueueHandle_t xTelemetryQueue = NULL;

TaskHandle_t xTaskMotor     = NULL;
TaskHandle_t xTaskDriveTest = NULL;
TaskHandle_t xTaskHeartbeat = NULL;
TaskHandle_t xTaskSelfCheck = NULL;

/* Stub for main.c telemetry hook so motor_pid_driver.c links standalone */
bool mqtt_enqueue_telemetry(uint8_t source_id, uint32_t packed_data)
{
    (void)source_id;
    (void)packed_data;
    return true;
}

static void vRecordTestCheck(const char *test_id,
                             bool        cond,
                             const char *pass_msg,
                             const char *fail_msg)
{
    if (cond)
    {
        printf("%s\n", pass_msg);
        printf("[TEST] %s PASS\n", test_id);
        g_tests_passed++;
    }
    else
    {
        printf("%s\n", fail_msg);
        printf("[TEST] %s FAIL\n", test_id);
        g_tests_failed++;
    }
}

#ifndef TEST_CHECK
#define TEST_CHECK(test_id, cond, pass_msg, fail_msg) \
    vRecordTestCheck((test_id), (cond), (pass_msg), (fail_msg))
#endif

static bool bIsHalted(void)
{
    bool halted = false;
    taskENTER_CRITICAL();
    halted = (0U != g_ctrl_state.safety_halted);
    taskEXIT_CRITICAL();
    return halted;
}

static bool bHasStallFault(void)
{
    return (0U != (g_system_faults & FAULT_MOTOR_STALL_BIT));
}

static void vPrintSnapshot(const char *tag)
{
    int32_t  l_ticks   = motor_get_left_ticks();
    int32_t  r_ticks   = motor_get_right_ticks();
    int32_t  avg_ticks = motor_get_average_ticks();
    uint16_t dist_cm   = (avg_ticks > 0)
                         ? (uint16_t)((uint32_t)avg_ticks / TICKS_PER_CM)
                         : 0U;
    uint16_t spd_cm_s  = motor_get_speed_cm_s();

    printf("  [%s] L=%ld | R=%ld | Avg=%ld (%u cm) | Speed=%u cm/s | Busy=%u | Faults=0x%02X\n",
           tag,
           (long)l_ticks,
           (long)r_ticks,
           (long)avg_ticks,
           dist_cm,
           spd_cm_s,
           motor_is_busy() ? 1U : 0U,
           g_system_faults);
}

/**
 * @brief Mirrors vEmergencyStopAllFunctions() motor shutdown path from main.c.
 */
static void vEmergencyStopMotors(const char *p_reason)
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
    }
    taskEXIT_CRITICAL();

    if (already_halted)
    {
        return;
    }

    motor_set_raw(MOT_CMD_STOP, 0U, 0U);
    if (NULL != g_motor_queue)
    {
        (void)xQueueReset(g_motor_queue);
        uint16_t stop_cmd = PACK_MOTOR_CMD(MOT_CMD_STOP, 0U);
        (void)xQueueSendToFront(g_motor_queue, &stop_cmd, (TickType_t)0U);
    }

    printf("\n[SAFETY-HALT] %s | Faults=0x%02X\n",
           (NULL != p_reason) ? p_reason : "Motor Emergency Stop",
           g_system_faults);

    TaskHandle_t current_task = xTaskGetCurrentTaskHandle();

    if ((NULL != xTaskDriveTest) && (current_task != xTaskDriveTest))
    {
        vTaskSuspend(xTaskDriveTest);
    }
    if ((NULL != xTaskMotor) && (current_task != xTaskMotor))
    {
        vTaskSuspend(xTaskMotor);
    }

    motor_set_raw(MOT_CMD_STOP, 0U, 0U);
}

/**
 * @brief Sends a command only on change and updates steer every DRIVE_PERIOD_MS,
 *        matching vAutoDriveTask() in main.c.
 */
static void vRunDriveWindow(TickType_t *p_last_wake,
                            uint16_t   *p_last_cmd,
                            uint16_t    cmd,
                            int8_t      steer,
                            uint32_t    duration_ms)
{
    uint32_t elapsed_ms = 0U;

    while ((elapsed_ms < duration_ms) && !bIsHalted())
    {
        if (cmd != *p_last_cmd)
        {
            if (pdPASS == xQueueSend(g_motor_queue, &cmd, (TickType_t)0U))
            {
                *p_last_cmd = cmd;
            }
        }

        motor_set_steer(steer);
        vTaskDelayUntil(p_last_wake, pdMS_TO_TICKS(DRIVE_PERIOD_MS));
        elapsed_ms += DRIVE_PERIOD_MS;
    }
}

static void vStopAndPause(TickType_t *p_last_wake,
                          uint16_t   *p_last_cmd,
                          uint32_t    pause_ms)
{
    uint16_t stop_cmd = PACK_MOTOR_CMD(MOT_CMD_STOP, 0U);
    vRunDriveWindow(p_last_wake, p_last_cmd, stop_cmd, 0, pause_ms);
}

/**
 * @brief Queues a tick-target turn and polls motor_is_busy() at DRIVE_PERIOD_MS
 *        just like vAutoDriveTask().
 */
static bool bRunTimedTurn(TickType_t *p_last_wake,
                          uint16_t   *p_last_cmd,
                          uint8_t     mode,
                          uint16_t    ticks,
                          uint32_t    timeout_ms)
{
    uint16_t cmd        = PACK_MOTOR_CMD(mode, ticks);
    uint32_t elapsed_ms = 0U;

    motor_set_steer(0);
    (void)xQueueSend(g_motor_queue, &cmd, (TickType_t)0U);
    *p_last_cmd = DRIVE_CMD_NONE_SENTINEL;

    /* Give vMotionControlTask 2 drive cycles (40 ms) to latch busy state */
    for (uint8_t i = 0U; i < 2U; i++)
    {
        vTaskDelayUntil(p_last_wake, pdMS_TO_TICKS(DRIVE_PERIOD_MS));
        elapsed_ms += DRIVE_PERIOD_MS;
    }

    while (motor_is_busy() && (elapsed_ms < timeout_ms) && !bIsHalted())
    {
        *p_last_cmd = DRIVE_CMD_NONE_SENTINEL;
        motor_set_steer(0);
        vTaskDelayUntil(p_last_wake, pdMS_TO_TICKS(DRIVE_PERIOD_MS));
        elapsed_ms += DRIVE_PERIOD_MS;
    }

    return (!motor_is_busy() && !bIsHalted() && !bHasStallFault());
}

/**
 * @brief Mirrors vHeartbeatMonitorTask() 50 Hz stall check from main.c.
 */
static void vHeartbeatMonitorTask(void *params)
{
    (void)params;
    TickType_t last_wake_time = xTaskGetTickCount();

    for (;;)
    {
        if ((0U != g_ctrl_state.ready_to_drive) && (0U == g_ctrl_state.safety_halted))
        {
            if (bHasStallFault())
            {
                vEmergencyStopMotors("Motor stall fault detected (500 ms no encoder progress)");
            }
        }

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(SAFETY_POLL_PERIOD_MS));
    }
}

/**
 * @brief Mirrors vStartupSelfCheckTask() Stage 1 + motor unlock sequence.
 */
static void vStartupSelfCheckTask(void *params)
{
    (void)params;

    if (NULL != xTaskDriveTest)
    {
        vTaskSuspend(xTaskDriveTest);
    }

    for (uint8_t sec = 3U; sec > 0U; sec--)
    {
        printf("[BOOT] Subsystem 2 Motor Test starting in %u s (lift wheels or clear floor)...\n", sec);
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }

    printf("\n[SELF-CHECK] Verifying Subsystem 2 baseline (0 PWM lock active)...\n");
    motor_reset_ticks();
    int32_t l_ticks = motor_get_left_ticks();
    int32_t r_ticks = motor_get_right_ticks();
    printf("  -> Baseline ticks: L=%ld, R=%ld, Faults=0x%02X\n",
           (long)l_ticks, (long)r_ticks, g_system_faults);

    if (NULL != g_motor_queue)
    {
        (void)xQueueReset(g_motor_queue);
    }

    vTaskDelay(pdMS_TO_TICKS(25U));

    taskENTER_CRITICAL();
    g_ctrl_state.ready_to_drive = 1U;
    g_system_ready_to_drive     = true;
    taskEXIT_CRITICAL();

    (void)xTaskNotifyGive(xTaskMotor);

    if (NULL != xTaskDriveTest)
    {
        vTaskResume(xTaskDriveTest);
    }

    vTaskDelete(NULL);
}

static void vMotorDriveTestTask(void *params)
{
    (void)params;
    TickType_t last_wake_time = xTaskGetTickCount();
    uint16_t   last_cmd       = DRIVE_CMD_NONE_SENTINEL;

    g_tests_passed = 0U;
    g_tests_failed = 0U;

    printf("\n================ SUBSYSTEM 2: MOTOR & PID DRIVER 2 (ID: 2502399) ================\n");

    /* --- S2-U01 / TEST 1: Forward Straight Cruise (DRIVE_CRUISE_PWM = 7000U) --- */
    printf("\n[S2-U01 | TEST 1/5] Forward Cruise (MOT_CMD_FORWARD, PWM=%u, steer=0, %u ms)\n",
           DRIVE_CRUISE_PWM, TEST_CRUISE_MS);
    motor_reset_ticks();
    vRunDriveWindow(&last_wake_time, &last_cmd,
                    PACK_MOTOR_CMD(MOT_CMD_FORWARD, DRIVE_CRUISE_PWM),
                    0, TEST_CRUISE_MS);
    int32_t fwd_l = motor_get_left_ticks();
    int32_t fwd_r = motor_get_right_ticks();
    vPrintSnapshot("FWD-7000");
    vStopAndPause(&last_wake_time, &last_cmd, TEST_SETTLE_PAUSE_MS);

    TEST_CHECK("S2-U01",
               !bIsHalted() && !bHasStallFault() && (fwd_l > 0) && (fwd_r > 0),
               "[PASS] TEST 1: Both motors moved forward at DRIVE_CRUISE_PWM.",
               "[FAIL] TEST 1: Expected positive L and R ticks with no stall.");

    /* --- S2-U02 / TEST 2: Smooth Steer Differential (+/-100) & Search Pivots --- */
#if DRIVE_SMOOTH_STEER
    printf("\n[S2-U02 | TEST 2/5] Smooth Lost-Line Curve (%u ms) -> Continuous Pivot (%u ms)\n",
           DRIVE_LOST_CURVE_MS, TEST_PIVOT_SEARCH_MS);

    /* Left curve (-100) then left pivot (payload=0) */
    motor_reset_ticks();
    vRunDriveWindow(&last_wake_time, &last_cmd,
                    PACK_MOTOR_CMD(MOT_CMD_FORWARD, DRIVE_CRUISE_PWM),
                    (int8_t)-100, DRIVE_LOST_CURVE_MS);
    int32_t curve_l_left  = motor_get_left_ticks();
    int32_t curve_l_right = motor_get_right_ticks();
    vPrintSnapshot("CURVE-L");

    vRunDriveWindow(&last_wake_time, &last_cmd,
                    PACK_MOTOR_CMD(MOT_CMD_LEFT, 0U),
                    0, TEST_PIVOT_SEARCH_MS);
    vPrintSnapshot("SEARCH-L");
    vStopAndPause(&last_wake_time, &last_cmd, TEST_SETTLE_PAUSE_MS);

    /* Right curve (+100) then right pivot (payload=0) */
    motor_reset_ticks();
    vRunDriveWindow(&last_wake_time, &last_cmd,
                    PACK_MOTOR_CMD(MOT_CMD_FORWARD, DRIVE_CRUISE_PWM),
                    (int8_t)100, DRIVE_LOST_CURVE_MS);
    int32_t curve_r_left  = motor_get_left_ticks();
    int32_t curve_r_right = motor_get_right_ticks();
    vPrintSnapshot("CURVE-R");

    vRunDriveWindow(&last_wake_time, &last_cmd,
                    PACK_MOTOR_CMD(MOT_CMD_RIGHT, 0U),
                    0, TEST_PIVOT_SEARCH_MS);
    vPrintSnapshot("SEARCH-R");
    vStopAndPause(&last_wake_time, &last_cmd, TEST_SETTLE_PAUSE_MS);

    TEST_CHECK("S2-U02",
               !bIsHalted() && !bHasStallFault() &&
               (curve_l_right > curve_l_left) &&
               (curve_r_left > curve_r_right),
               "[PASS] TEST 2: Smooth steer differential and search pivots OK.",
               "[FAIL] TEST 2: Smooth steer did not produce expected L/R split.");
#else
    printf("\n[S2-U02 | TEST 2/5] Micro-Pivots (MIN=%u ticks, MAX=%u ticks)\n",
           DRIVE_STEER_MIN_TICKS, DRIVE_STEER_MAX_TICKS);
    bool min_ok = bRunTimedTurn(&last_wake_time, &last_cmd,
                                MOT_CMD_LEFT, DRIVE_STEER_MIN_TICKS, TEST_TURN_TIMEOUT_MS);
    vPrintSnapshot("MICRO-L-MIN");
    vStopAndPause(&last_wake_time, &last_cmd, TEST_SETTLE_PAUSE_MS);

    bool max_ok = bRunTimedTurn(&last_wake_time, &last_cmd,
                                MOT_CMD_RIGHT, DRIVE_STEER_MAX_TICKS, TEST_TURN_TIMEOUT_MS);
    vPrintSnapshot("MICRO-R-MAX");
    vStopAndPause(&last_wake_time, &last_cmd, TEST_SETTLE_PAUSE_MS);

    TEST_CHECK("S2-U02",
               min_ok && max_ok,
               "[PASS] TEST 2: Micro-pivots completed.",
               "[FAIL] TEST 2: Micro-pivot timed out or stalled.");
#endif /* DRIVE_SMOOTH_STEER */

    /* --- S2-U03 / TEST 3: Closed-Loop 90-deg Left & Right Turns (TURN_90_TICKS) --- */
    printf("\n[S2-U03 | TEST 3/5] 90-deg Left & Right Turns (TURN_90_TICKS=%d)\n", TURN_90_TICKS);
    motor_reset_ticks();
    bool turn_l_ok = bRunTimedTurn(&last_wake_time, &last_cmd,
                                   MOT_CMD_LEFT, (uint16_t)TURN_90_TICKS, TEST_TURN_TIMEOUT_MS);
    vPrintSnapshot("TURN-90-L");
    vStopAndPause(&last_wake_time, &last_cmd, TEST_SETTLE_PAUSE_MS);

    motor_reset_ticks();
    bool turn_r_ok = bRunTimedTurn(&last_wake_time, &last_cmd,
                                   MOT_CMD_RIGHT, (uint16_t)TURN_90_TICKS, TEST_TURN_TIMEOUT_MS);
    vPrintSnapshot("TURN-90-R");
    vStopAndPause(&last_wake_time, &last_cmd, TEST_SETTLE_PAUSE_MS);

    printf("  [TURN-90-STATUS] L=%u | R=%u\n", turn_l_ok ? 1U : 0U, turn_r_ok ? 1U : 0U);
    TEST_CHECK("S2-U03",
               turn_l_ok && turn_r_ok,
               "[PASS] TEST 3: Both 90-deg turns finished cleanly.",
               "[FAIL] TEST 3: 90-deg turn failed.");

    /* --- S2-U04 / TEST 4: Closed-Loop 180-deg U-Turn (UTURN_180_TICKS) --- */
    printf("\n[S2-U04 | TEST 4/5] 180-deg U-Turn (UTURN_180_TICKS=%d)\n", UTURN_180_TICKS);
    motor_reset_ticks();
    bool uturn_ok = bRunTimedTurn(&last_wake_time, &last_cmd,
                                  MOT_CMD_UTURN, (uint16_t)UTURN_180_TICKS, TEST_TURN_TIMEOUT_MS);
    vPrintSnapshot("UTURN-180");
    vStopAndPause(&last_wake_time, &last_cmd, TEST_SETTLE_PAUSE_MS);

    TEST_CHECK("S2-U04",
               uturn_ok,
               "[PASS] TEST 4: 180-deg U-turn finished cleanly.",
               "[FAIL] TEST 4: 180-deg U-turn timed out or stalled.");

    /* --- S2-U05 / TEST 5: Emergency Stop (0 PWM, Queue Reset, Hold Stationary) --- */
    printf("\n[S2-U05 | TEST 5/5] Emergency Stop from DRIVE_CRUISE_PWM (%u)\n", DRIVE_CRUISE_PWM);
    vRunDriveWindow(&last_wake_time, &last_cmd,
                    PACK_MOTOR_CMD(MOT_CMD_FORWARD, DRIVE_CRUISE_PWM),
                    0, TEST_ESTOP_RUN_MS);

    vEmergencyStopMotors("Test 5 planned emergency stop");
    UBaseType_t queue_depth_after_estop = (NULL != g_motor_queue)
                                          ? uxQueueMessagesWaiting(g_motor_queue)
                                          : 0U;
    vTaskDelay(pdMS_TO_TICKS(400U));
    int32_t l_after   = motor_get_left_ticks();
    int32_t r_after   = motor_get_right_ticks();
    vTaskDelay(pdMS_TO_TICKS(400U));
    int32_t l_settled = motor_get_left_ticks();
    int32_t r_settled = motor_get_right_ticks();
    vPrintSnapshot("ESTOP-SETTLED");

    TEST_CHECK("S2-U05",
               bIsHalted() &&
               (queue_depth_after_estop <= 1U) &&
               (l_after == l_settled) &&
               (r_after == r_settled),
               "[PASS] TEST 5: Motors stopped and held 0 PWM.",
               "[FAIL] TEST 5: Wheels still moved or halt state not latched after emergency stop.");

    printf("\n================ SUMMARY: %u PASS / %u FAIL ================\n",
           g_tests_passed, g_tests_failed);

    vTaskSuspend(NULL);
}

int main(void)
{
    stdio_init_all();

    g_motor_queue = xQueueCreate(MOTOR_QUEUE_DEPTH, sizeof(uint16_t));

    (void)xTaskCreate(vMotionControlTask,    "MotionPID", TASK_STACK_WORDS, NULL, TASK_MOTOR_PRIORITY,     &xTaskMotor);
    (void)xTaskCreate(vMotorDriveTestTask,   "AutoDrive", TASK_STACK_WORDS, NULL, TASK_DRIVE_PRIORITY,     &xTaskDriveTest);
    (void)xTaskCreate(vHeartbeatMonitorTask, "Heartbeat", TASK_STACK_WORDS, NULL, TASK_HEARTBEAT_PRIORITY, &xTaskHeartbeat);
    (void)xTaskCreate(vStartupSelfCheckTask, "SelfCheck", TASK_STACK_WORDS, NULL, TASK_SELFCHECK_PRIORITY, &xTaskSelfCheck);

    vTaskStartScheduler();

    for (;;)
    {
    }

    return 0;
}