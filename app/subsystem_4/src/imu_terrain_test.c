/*
 * IMU Terrain Monitor (Subsystem 4) - bench test.
 *
 * Runs the REAL production task (vImuTerrainTask) on the board, started the
 * same way main.c does it: imu_self_check() first (setup + calibration), then
 * the task. There is no second copy of the lift / overturn / hump logic here,
 * so what this prints is what the car would do.
 *
 * The test observes the task through telemetry. imu_terrain.c only ships a weak
 * mqtt_enqueue_telemetry() stub, so the strong definition below replaces it,
 * captures the packed 32-bit word the task publishes every cycle, and the
 * status loop decodes it for printing.
 *
 * Bench notes:
 *   - Keep the car LEVEL and STILL at power-up (accelerometer calibration).
 *   - Wheel-encoder ticks only count once the motion task has run motor_setup(),
 *     and this test does not start it. So hump height from PITCH stays at 0 mm
 *     here (the pitch accumulator is covered by unit check S4-U15 instead), the
 *     ACCELERATING event cannot appear, and hump height from ROLL does work.
 *   - Lift / overturn is latched by the production task until the board is reset.
 */

#include <stdio.h>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "hardware/gpio.h"
#include "FreeRTOS.h"
#include "task.h"
#include "motor_pid_driver.h"   /* master_gpio_callback: the real GPIO IRQ handler */
#include "imu_terrain.h"

#define IMU_TEST_STATUS_PERIOD_MS   (200U)
#define IMU_TEST_RETRY_PERIOD_MS    (1000U)
#define IMU_TEST_STACK_WORDS        (1024U)               /* same as main.c */
#define IMU_TEST_PRIORITY           (tskIDLE_PRIORITY + 4UL)  /* self-check priority in main.c */
#define IMU_TASK_PRIORITY           (tskIDLE_PRIORITY + 3UL)  /* TASK_IMU_PRIORITY in main.c */

/* Latest telemetry word published by the production IMU task. */
static volatile uint32_t s_telem_word  = 0U;
static volatile bool     s_telem_valid = false;

/*
 * Strong override of the weak stub in imu_terrain.c. Called from the IMU task
 * every 20 ms, so it only stores the word - printing happens in the test task.
 */
bool mqtt_enqueue_telemetry(uint8_t source_id, uint32_t packed_data)
{
    if (TELEMETRY_ID_IMU == source_id)
    {
        s_telem_word  = packed_data;
        s_telem_valid = true;
    }
    return true;
}

static const char *event_name(uint8_t evt)
{
    static const char *const names[] = {
        "STATIONARY", "ACCELERATING", "TURNING_LEFT", "CLIMBING_HUMP",
        "DESCENDING_HUMP", "LIFTED", "TURNING_RIGHT"
    };
    return (evt < (sizeof(names) / sizeof(names[0]))) ? names[evt] : "?";
}

static const char *hump_name(uint8_t hump)
{
    static const char *const names[] = {"NONE", "INCLINE", "LEVEL", "DECLINE"};
    return (hump < (sizeof(names) / sizeof(names[0]))) ? names[hump] : "?";
}

/*
 * Pure-math checks (no hardware): these call the production helpers directly.
 */
static void run_unit_checks(void)
{
    /* ---- S4-U01..U03: pure-math checks ---- */
    uint16_t h_trig = imu_estimate_hump_height_trig_mm(100U, 6);
    const char *s1  = ((h_trig >= 9U) && (h_trig <= 11U)) ? "PASS" : "FAIL";
    printf("[TEST] S4-U01 %s (h_trig=%u mm)\n", s1, h_trig);

    uint16_t h_imp = imu_estimate_hump_height_impulse_mm(443U);
    const char *s2 = ((h_imp >= 9U) && (h_imp <= 11U)) ? "PASS" : "FAIL";
    printf("[TEST] S4-U02 %s (h_imp=%u mm)\n", s2, h_imp);

    /* 3rd bool argument is the safety_stop flag (packs into bit5). */
    uint32_t packed = imu_pack_telemetry(
        IMU_EVT_CLIMBING_HUMP, HUMP_INCLINE, false, 12, 32U, 45U);
    bool ok_pack = (((packed >> 16U) & 0xFFU) == (uint32_t)(12 + 90)) &&
                   (((packed >> 8U)  & 0xFFU) == 32U) &&
                   ((packed & 0xFFU) == 45U);
    printf("[TEST] S4-U03 %s\n", ok_pack ? "PASS" : "FAIL");

    /* ---- S4-U05..U07: lift/overturn detection (pure helper, cal_mag=16384) ---- */
    bool ov = imu_detect_lift_overturn(0, 0, -10000, 0, 0, CAL_DEFAULT_MAG);
    printf("[TEST] S4-U05 %s (overturn)\n", ov ? "PASS" : "FAIL");

    bool lift = imu_detect_lift_overturn(1000, 1000, 1000, 0, 0, CAL_DEFAULT_MAG);
    printf("[TEST] S4-U06 %s (lift low-mag)\n", lift ? "PASS" : "FAIL");

    bool upright = imu_detect_lift_overturn(0, 0, 16384, 0, 0, CAL_DEFAULT_MAG);
    printf("[TEST] S4-U07 %s (normal upright)\n", !upright ? "PASS" : "FAIL");

    /* S4-U14: extreme tilt (50 deg) with 1g magnitude still flags lifted. */
    bool tilt = imu_detect_lift_overturn(12000, 0, 11000, 50, 0, CAL_DEFAULT_MAG);
    printf("[TEST] S4-U14 %s (extreme tilt)\n", tilt ? "PASS" : "FAIL");

    /*
     * S4-U15: incline accumulator used by the task for two-wheel hump height.
     * Covers what the bench cannot (no encoder ticks in this test build).
     */
    uint32_t acc_um = 0U;
    for (uint8_t i = 0U; i < 10U; i++)
    {
        acc_um = imu_accumulate_incline_um(acc_um, 10U, 6);   /* 10 x 10 mm at 6 deg */
    }
    bool ok_sum = ((acc_um / 1000U) >= 9U) && ((acc_um / 1000U) <= 11U);

    uint32_t small_um = 0U;
    for (uint8_t i = 0U; i < 20U; i++)
    {
        small_um = imu_accumulate_incline_um(small_um, 1U, 6); /* 20 x 1 mm: must not truncate to 0 */
    }
    bool ok_small = (2U == (small_um / 1000U));

    bool ok_zero = (5000U == imu_accumulate_incline_um(5000U, 0U, 6));
    bool ok_flat = (5000U == imu_accumulate_incline_um(5000U, 10U, 0)) &&
                   (5000U == imu_accumulate_incline_um(5000U, 10U, -6));
    printf("[TEST] S4-U15 %s (accumulate=%lu um, small=%lu um)\n",
           (ok_sum && ok_small && ok_zero && ok_flat) ? "PASS" : "FAIL",
           (unsigned long)acc_um, (unsigned long)small_um);

    /*
     * S4-U16: low-pass filter. A constant input converges to within
     * IMU_FILTER_DIV counts, and a one-sample spike only moves the output by
     * 1/IMU_FILTER_DIV of the jump.
     */
    int32_t filt = 0;
    for (uint8_t i = 0U; i < 200U; i++)
    {
        filt = imu_lowpass_step(filt, 16384);
    }
    bool ok_conv = (filt > (16384 - IMU_FILTER_DIV)) && (filt <= 16384);

    int32_t spiked = imu_lowpass_step(16384, (int16_t)(16384 + 8000));
    bool ok_spike = ((spiked - 16384) == (8000 / IMU_FILTER_DIV));
    printf("[TEST] S4-U16 %s (settled=%ld, spike step=%ld)\n",
           (ok_conv && ok_spike) ? "PASS" : "FAIL",
           (long)filt, (long)(spiked - 16384));

    /*
     * S4-U17: hump debounce. The state must not change until
     * HUMP_DEBOUNCE_SAMPLES consecutive samples agree, and a sample matching the
     * current state restarts the count.
     */
    imu_hump_debounce_t db = {HUMP_NONE, HUMP_NONE, 0U};
    hump_state_t st = HUMP_NONE;
    for (uint8_t i = 0U; i < (HUMP_DEBOUNCE_SAMPLES - 1U); i++)
    {
        st = imu_hump_debounce(&db, HUMP_INCLINE);
    }
    bool ok_hold = (HUMP_NONE == st);                      /* one short of the limit */
    st = imu_hump_debounce(&db, HUMP_INCLINE);
    bool ok_flip = (HUMP_INCLINE == st);                   /* limit reached */

    st = imu_hump_debounce(&db, HUMP_NONE);                /* interrupts a run */
    for (uint8_t i = 0U; i < (HUMP_DEBOUNCE_SAMPLES - 1U); i++)
    {
        st = imu_hump_debounce(&db, HUMP_DECLINE);
    }
    bool ok_still_incline = (HUMP_INCLINE == st);          /* NONE, then 4 x DECLINE */
    st = imu_hump_debounce(&db, HUMP_INCLINE);             /* back to stable: resets */
    for (uint8_t i = 0U; i < HUMP_DEBOUNCE_SAMPLES; i++)
    {
        st = imu_hump_debounce(&db, HUMP_NONE);
    }
    bool ok_clear = (HUMP_NONE == st);                     /* 5 x NONE clears it */
    printf("[TEST] S4-U17 %s (hold=%d flip=%d interrupted=%d clear=%d)\n",
           (ok_hold && ok_flip && ok_still_incline && ok_clear) ? "PASS" : "FAIL",
           (int)ok_hold, (int)ok_flip, (int)ok_still_incline, (int)ok_clear);
}

/*
 * Mirrors main.c's startup order: self-check + calibration, then start the real
 * IMU task. After that, print the decoded telemetry word every 200 ms.
 */
static void vImuTestTask(void *p_params)
{
    (void)p_params;

    /*
     * imu_terrain_setup() arms the GP22 interrupt, and the SDK asserts (Debug
     * builds) that a GPIO IRQ handler is already registered. In the car, the
     * motion task's motor_setup() registers master_gpio_callback first. This
     * test does not run the motion task, so register the same callback here.
     */
    gpio_set_irq_enabled_with_callback(PIN_IMU_INT_GPIO, GPIO_IRQ_EDGE_FALL, true,
                                       &master_gpio_callback);

    printf("\n[S4] Keep the car LEVEL and STILL - calibrating the accelerometer...\n");
    while (!imu_self_check())
    {
        printf("[S4] MPU6050 I2C0 check failed - verify GP0(SDA)/GP1(SCL). Retrying in 1 s...\n");
        vTaskDelay(pdMS_TO_TICKS(IMU_TEST_RETRY_PERIOD_MS));
    }

    printf("[S4] Self-check passed. Starting the production IMU task (vImuTerrainTask).\n");
    printf("[S4] Pitch hump height needs encoder ticks and reads 0 mm here; roll hump height works.\n");
    printf("[S4] A lift / overturn latches until the board is reset.\n\n");

    (void)xTaskCreate(vImuTerrainTask, "ImuTerrain", IMU_TEST_STACK_WORDS,
                      NULL, IMU_TASK_PRIORITY, NULL);

    bool latch_reported = false;

    for (;;)
    {
        vTaskDelay(pdMS_TO_TICKS(IMU_TEST_STATUS_PERIOD_MS));

        if (!s_telem_valid)
        {
            printf("[S4] waiting for the first telemetry word from the IMU task...\n");
            continue;
        }

        uint32_t word   = s_telem_word;
        uint8_t  flags  = (uint8_t)(word >> 24U);
        uint8_t  evt    = (uint8_t)(flags & 0x07U);
        uint8_t  hump   = (uint8_t)((flags >> 3U) & 0x03U);
        bool     safety = (0U != (flags & 0x20U));
        int      pitch  = (int)((word >> 16U) & 0xFFU) - 90;
        unsigned max_mm = (unsigned)((word >> 8U) & 0xFFU);
        unsigned yaw    = (unsigned)(word & 0xFFU);
        int      roll   = (int)imu_get_roll_deg();   /* not in the telemetry word */

        if (safety && !latch_reported)
        {
            latch_reported = true;
            printf("[S4] LIFT / OVERTURN LATCHED - reset the board to clear.\n");
        }

        printf("[S4] event=%-15s hump=%-7s pitch=%3d roll=%3d deg | maxHump=%3u mm | yaw=%3u dps | lifted=%s\n",
               event_name(evt), hump_name(hump), pitch, roll, max_mm, yaw,
               safety ? "YES" : "NO");
    }
}

int main(void)
{
    stdio_init_all();

    /* Wait for the serial monitor, so none of the startup output is lost. */
    while (!stdio_usb_connected())
    {
        sleep_ms(100U);
    }
    sleep_ms(500U);

    run_unit_checks();

    (void)xTaskCreate(vImuTestTask, "ImuTest", IMU_TEST_STACK_WORDS,
                      NULL, IMU_TEST_PRIORITY, NULL);
    vTaskStartScheduler();

    for (;;)
    {
    }

    return 0;
}
