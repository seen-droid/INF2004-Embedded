/*
 * IMU Terrain Monitor (Buddy 4 / Subsystem 4) - implementation.
 *
 * Reads the MPU6050 over I2C0 at 50 Hz and derives pitch, a hump state machine,
 * an estimated hump height, a latched lift/overturn safety stop, and a coarse
 * motion event.
 * The results are cached in module-static state (exposed via getters) and also
 * bit-packed into a single telemetry word published over MQTT each cycle.
 */

#include "imu_terrain.h"
#include "motor_pid_driver.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include "hardware/i2c.h"
#include "hardware/gpio.h"
#include "task.h"

#define GRAVITY_MM_S2           (9810U)   /* g in mm/s^2, used by impulse model */
#define GYRO_LSB_PER_DPS        (131)     /* MPU6050 sensitivity at +/-250 dps  */
#define TURN_RATE_THRESH_DPS    (25U)     /* yaw rate above this -> "turning"   */
#define IMU_I2C_TIMEOUT_US      (5000U)   /* every I2C call bails if bus is dead */
#define WHEEL_TRACK_WIDTH_MM    (100U)    /* Distance between left and right wheels in mm */

/*
 * Weak stubs for cross-subsystem dependencies. The real versions are provided
 * by Subsystem 2 (odometry) and main.c (telemetry). Declaring them weak lets
 * imu_terrain.c link and run on its own in the standalone test build.
 */
__attribute__((weak)) int32_t motor_get_average_ticks(void)
{
    return 0;
}

__attribute__((weak)) uint16_t motor_get_speed_cm_s(void)
{
    return 0U;
}

__attribute__((weak)) bool mqtt_enqueue_telemetry(
    uint8_t source_id, uint32_t packed_data)
{
    (void)source_id;
    (void)packed_data;
    return true;
}

/*
 * Latest derived state, written by the task and read by the getters. Marked
 * volatile as it is shared across the IMU task and other-task getters.
 */
static volatile hump_state_t       g_hump_state    = HUMP_NONE;
static volatile imu_motion_event_t g_motion_event  = IMU_EVT_STATIONARY;
static volatile int8_t             g_pitch_deg     = 0;      /* filtered pitch */
static volatile int8_t             g_roll_deg      = 0;      /* filtered roll */
static volatile uint8_t            g_max_hump_mm    = 0U;    /* peak hump height seen */
static volatile bool               g_safety_stopped = false; /* latched true once lift/overturn detected; cleared only by power-cycle */

/*
 * Startup accel calibration: resting X/Y bias (removes mounting tilt offset)
 * and the measured 1g magnitude (used as the lift reference). Set once by
 * imu_calibrate(); defaults keep behaviour sane if calibration is rejected.
 */
static volatile int16_t            g_cal_ax  = 0;
static volatile int16_t            g_cal_ay  = 0;
static volatile int32_t            g_cal_mag = CAL_DEFAULT_MAG;

/*
 * Set once calibration has run (accepted or rejected), so it is never repeated
 * while the car may already be moving.
 */
static volatile bool               g_cal_done = false;

/*
 * Small-angle sine lookup scaled by 1000 (sin(deg) * 1000), used instead of a
 * floating-point sinf() in the hot path. Clamped to 45 deg since humps are
 * gentle; above that the linear approximation would drift.
 */
static uint16_t sin_deg_scaled_1000(uint8_t deg)
{
    if (deg > 45U)
    {
        deg = 45U;
    }
    return (uint16_t)(((uint32_t)deg * 1745U) / 100U);
}

/*
 * Pitch from accelerometer: with the car level, gravity sits on Z; as it tilts,
 * it shifts onto X. atan2(ax, az) recovers the tilt angle in degrees. Returns 0
 * when both axes are zero (no reading) and clamps to +/-90 deg.
 * Pure function: callers (the task) store the result in g_pitch_deg.
 */
int8_t imu_compute_pitch_deg(int16_t ax_raw, int16_t az_raw)
{
    if ((0 == ax_raw) && (0 == az_raw))
    {
        return 0;
    }
    float angle = atan2f((float)ax_raw, (float)az_raw) * 57.29578f; /* rad -> deg */
    if (angle > 90.0f)  { angle = 90.0f; }    /* beyond +/-90 the car has flipped */
    if (angle < -90.0f) { angle = -90.0f; }
    return (int8_t)angle;
}

/*
 * Roll from accelerometer: with the car level, gravity sits on Z; when one side
 * lifts (e.g. only the right wheels climb a hump), it shifts onto Y.
 * atan2(ay, az) recovers the side-tilt angle. Same zero-guard and +/-90 clamp
 * as the pitch helper.
 */
int8_t imu_compute_roll_deg(int16_t ay_raw, int16_t az_raw)
{
    if ((0 == ay_raw) && (0 == az_raw))
    {
        return 0;
    }
    float angle = atan2f((float)ay_raw, (float)az_raw) * 57.29578f; /* rad -> deg */
    if (angle > 90.0f)  { angle = 90.0f; }
    if (angle < -90.0f) { angle = -90.0f; }
    return (int8_t)angle;
}

/*
 * Trig height model: for a known distance travelled along the slope and the
 * measured pitch, the vertical rise is slope_dist * sin(pitch). Returns 0 for a
 * flat or downhill reading.
 */
uint16_t imu_estimate_hump_height_trig_mm(
    uint16_t slope_dist_mm, int8_t pitch_deg)
{
    if (pitch_deg <= 0)
    {
        return 0U;
    }
    uint16_t sin_scaled = sin_deg_scaled_1000((uint8_t)pitch_deg);
    uint32_t h = ((uint32_t)slope_dist_mm * (uint32_t)sin_scaled) / 1000U;
    return (uint16_t)h;
}

/*
 * Impulse height model: from a measured change in vertical velocity, the drop
 * height follows h = v^2 / (2g).
 */
uint16_t imu_estimate_hump_height_impulse_mm(uint16_t delta_vz_mm_s)
{
    uint32_t v_sq = (uint32_t)delta_vz_mm_s * (uint32_t)delta_vz_mm_s;
    return (uint16_t)(v_sq / (2U * GRAVITY_MM_S2));
}

/*
 * Incline accumulator step: adds one cycle's vertical rise, in micrometres, to
 * the running total: step_dist_mm * sin(pitch). Working in micrometres (and
 * dividing by 1000 only when reporting mm) keeps small 20 ms steps from
 * truncating to 0. A flat or downhill pitch (<= 0) adds nothing.
 * Pure function: the task owns the running total and the level-ground reset.
 */
uint32_t imu_accumulate_incline_um(uint32_t current_um, uint16_t step_dist_mm,
                                   int8_t pitch_deg)
{
    if (pitch_deg <= 0)
    {
        return current_um;
    }
    uint16_t sin_scaled = sin_deg_scaled_1000((uint8_t)pitch_deg);
    return current_um + ((uint32_t)step_dist_mm * (uint32_t)sin_scaled);
}

/*
 * Low-pass (exponential moving average) step. Pushing or turning the car adds
 * its own acceleration on top of gravity, which accel-only pitch/roll reads as
 * a false tilt. Averaging over ~160 ms (at 50 Hz) suppresses those short bursts
 * while a real, sustained slope still comes through. Integer division truncates
 * toward zero, so the output settles within IMU_FILTER_DIV - 1 counts of a
 * constant input.
 */
int32_t imu_lowpass_step(int32_t filtered, int16_t sample)
{
    return filtered + (((int32_t)sample - filtered) / (int32_t)IMU_FILTER_DIV);
}

/*
 * Hump-state debouncer. The stable state changes only after
 * HUMP_DEBOUNCE_SAMPLES consecutive raw samples agree on a different state; any
 * sample that matches the current stable state restarts the count.
 */
hump_state_t imu_hump_debounce(imu_hump_debounce_t *p_db, hump_state_t raw)
{
    if (raw == p_db->stable)
    {
        p_db->candidate = raw;
        p_db->count     = 0U;
    }
    else
    {
        if (raw == p_db->candidate)
        {
            p_db->count++;
        }
        else
        {
            p_db->candidate = raw;
            p_db->count     = 1U;
        }

        if (p_db->count >= HUMP_DEBOUNCE_SAMPLES)
        {
            p_db->stable = raw;
            p_db->count  = 0U;
        }
    }
    return p_db->stable;
}

/*
 * Detects if the robot has been picked up (freefall/low gravity magnitude)
 * or has flipped over (negative Z-axis gravity).
 */

/*
 * Pure single-sample lift/overturn test (no debounce, no globals). True if:
 *   - overturned: az below OVERTURN_AZ_LSB (gravity points up through chip), or
 *   - low-g: total accel below LIFT_LOWG_PCT of the calibrated 1g (cal_mag), or
 *   - extreme tilt: |pitch| or |roll| >= LIFT_TILT_DEG.
 * Squared magnitude kept in int32_t to avoid overflow and sqrtf in the hot path.
 */
bool imu_detect_lift_overturn(int16_t ax, int16_t ay, int16_t az,
                              int8_t pitch, int8_t roll, int32_t cal_mag)
{
    int32_t mag_sq = ((int32_t)ax * (int32_t)ax) +
                     ((int32_t)ay * (int32_t)ay) +
                     ((int32_t)az * (int32_t)az);

    /* Low-g threshold as a fraction of the calibrated 1g magnitude. */
    int32_t lowg     = (cal_mag * (int32_t)LIFT_LOWG_PCT) / 100;
    int32_t lowg_sq  = lowg * lowg;

    int8_t  abs_pitch = (pitch < 0) ? (int8_t)(-pitch) : pitch;
    int8_t  abs_roll  = (roll  < 0) ? (int8_t)(-roll)  : roll;

    return (az < OVERTURN_AZ_LSB) ||
           (mag_sq < lowg_sq) ||
           (abs_pitch >= LIFT_TILT_DEG) ||
           (abs_roll  >= LIFT_TILT_DEG);
}

/*
 * Bit-pack the terrain/motion state into one 32-bit telemetry word:
 *   bits [31:24] flags  - motion event (3 bits), hump state (2 bits), bit5 =
 *                         safety stop (lifted/overturned)
 *   bits [23:16] pitch  - biased by +90 so it fits an unsigned byte (-90..90)
 *   bits [15:8]  max hump height (mm)
 *   bits [7:0]   yaw rate (deg/s)
 */
uint32_t imu_pack_telemetry(imu_motion_event_t evt, hump_state_t hump,
                            bool safety_stop, int8_t pitch_deg,
                            uint8_t max_hump_mm, uint8_t yaw_rate_dps)
{
    uint8_t flags = (uint8_t)(((uint8_t)evt & 0x07U) |
                              (((uint8_t)hump & 0x03U) << 3U) |
                              (safety_stop ? 0x20U : 0x00U));
    uint8_t biased_pitch = (uint8_t)((int16_t)pitch_deg + 90);

    return ((uint32_t)flags << 24U) |
           ((uint32_t)biased_pitch << 16U) |
           ((uint32_t)max_hump_mm << 8U) |
           (uint32_t)yaw_rate_dps;
}

/*
 * No-op. Retained so Subsystem 2's master_gpio_callback (which calls this on the
 * GP22 IMU INT edge) still links. Unused in the lift/overturn design; may be
 * implemented later to do real work on the INT line.
 */
void imu_shock_isr_handler(void)
{
}

/*
 * One-time hardware bring-up: start I2C0 at 400 kHz on GP0/GP1, wake the
 * MPU6050 out of sleep, then configure the INT line on GP22 as a pulled-up
 * falling-edge input. The wake-up write is timeout-guarded so a stuck or
 * missing sensor cannot block setup forever.
 */
void imu_terrain_setup(void)
{
    i2c_init(i2c0, 400000U);
    gpio_set_function(PIN_I2C0_SDA, GPIO_FUNC_I2C);
    gpio_set_function(PIN_I2C0_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(PIN_I2C0_SDA);
    gpio_pull_up(PIN_I2C0_SCL);

    /* Clear REG_PWR_MGMT_1 to take the device out of its default sleep state. */
    const uint8_t wake_cmd[2] = {REG_PWR_MGMT_1, 0x00U};
    (void)i2c_write_timeout_us(
        i2c0, MPU6050_I2C_ADDR, wake_cmd, 2U, false, IMU_I2C_TIMEOUT_US);

    gpio_init(PIN_IMU_INT_GPIO);
    gpio_set_dir(PIN_IMU_INT_GPIO, GPIO_IN);
    gpio_pull_up(PIN_IMU_INT_GPIO);
    gpio_set_irq_enabled(PIN_IMU_INT_GPIO, GPIO_IRQ_EDGE_FALL, true);
}

/* ----- Cross-subsystem getters: return the latest cached state ----- */

hump_state_t terrain_hump_state(void)
{
    return g_hump_state;
}

uint8_t imu_get_max_hump_height_mm(void)
{
    return g_max_hump_mm;
}

int8_t imu_get_pitch_deg(void)
{
    return g_pitch_deg;
}

int8_t imu_get_roll_deg(void)
{
    return g_roll_deg;
}

imu_motion_event_t imu_get_motion_event(void)
{
    return g_motion_event;
}

bool imu_is_safety_stopped(void)
{
    return g_safety_stopped;
}

/*
 * Startup calibration. With the car level and still, average CAL_SAMPLES accel
 * readings to capture the resting X/Y bias (so flat ground reads ~0 deg) and
 * the 1g magnitude (lift reference). If the averages are not sane (car lifted
 * or tilted at boot), reject and fall back to zero offsets / CAL_DEFAULT_MAG.
 *
 * Returns true if the calibration was accepted, false if it was rejected and
 * the defaults were used. g_cal_done is set on every path.
 * Must be called from a task with the scheduler running (it uses vTaskDelay),
 * with the car level and still.
 */
static bool imu_calibrate(void)
{
    uint8_t reg_addr    = REG_ACCEL_XOUT_H;
    uint8_t raw_buf[6]  = {0};
    int32_t sum_ax = 0, sum_ay = 0, sum_az = 0;
    uint32_t good = 0U;

    for (uint32_t i = 0U; i < CAL_SAMPLES; i++)
    {
        int wr = i2c_write_timeout_us(
            i2c0, MPU6050_I2C_ADDR, &reg_addr, 1U, true, IMU_I2C_TIMEOUT_US);
        int rd = i2c_read_timeout_us(
            i2c0, MPU6050_I2C_ADDR, raw_buf, 6U, false, IMU_I2C_TIMEOUT_US);

        if ((wr >= 0) && (rd >= 0))
        {
            sum_ax += (int16_t)((raw_buf[0] << 8U) | raw_buf[1]);
            sum_ay += (int16_t)((raw_buf[2] << 8U) | raw_buf[3]);
            sum_az += (int16_t)((raw_buf[4] << 8U) | raw_buf[5]);
            good++;
        }
        vTaskDelay(pdMS_TO_TICKS(IMU_PERIOD_MS));
    }

    if (0U == good)
    {
        g_cal_ax = 0; g_cal_ay = 0; g_cal_mag = CAL_DEFAULT_MAG;
        g_cal_done = true;
        return false;
    }

    int32_t avg_ax = sum_ax / (int32_t)good;
    int32_t avg_ay = sum_ay / (int32_t)good;
    int32_t avg_az = sum_az / (int32_t)good;

    int32_t abs_ax = (avg_ax < 0) ? -avg_ax : avg_ax;
    int32_t abs_ay = (avg_ay < 0) ? -avg_ay : avg_ay;

    /* Sanity window: Z near 1g, X/Y small -> the car really was level and still. */
    if ((avg_az >= CAL_AZ_MIN) && (avg_az <= CAL_AZ_MAX) &&
        (abs_ax < CAL_XY_MAX) && (abs_ay < CAL_XY_MAX))
    {
        g_cal_ax  = (int16_t)avg_ax;
        g_cal_ay  = (int16_t)avg_ay;
        g_cal_mag = avg_az;   /* resting Z ~= 1g reference */
        g_cal_done = true;
        return true;
    }

    g_cal_ax = 0; g_cal_ay = 0; g_cal_mag = CAL_DEFAULT_MAG;
    g_cal_done = true;
    return false;
}

/*
 * Main terrain task. Each 20 ms cycle it:
 *   1. burst-reads 14 bytes of accel/temp/gyro from the MPU6050,
 *   2. computes raw pitch/roll for the lift/overturn check (unfiltered, so a
 *      real pickup is caught quickly) and the yaw rate,
 *   3. low-pass filters the accel axes, derives filtered pitch/roll, runs the
 *      debounced hump state machine, and accumulates hump height from the
 *      distance travelled (via motor odometry ticks) while on an incline,
 *   4. classifies the motion event by priority (lifted > hump > turn > move),
 *   5. publishes a packed telemetry word.
 * If the I2C read fails, the cycle is skipped so stale bytes are never
 * reported as a fresh reading.
 */
void vImuTerrainTask(void *p_params)
{
    (void)p_params;

    imu_terrain_setup();

    /*
     * Calibration normally already ran in imu_self_check() while the car was
     * parked. This fallback only runs if the task is used without the self-check
     * (vTaskDelay inside imu_calibrate is fine here, we are in a task).
     */
    if (!g_cal_done)
    {
        (void)imu_calibrate();
    }

    TickType_t last_wake_time  = xTaskGetTickCount();
    uint8_t    reg_addr        = REG_ACCEL_XOUT_H;
    uint8_t    raw_buf[14]     = {0};
    int32_t    prev_ticks      = motor_get_average_ticks();
    uint32_t   current_hump_um = 0U;  /* running incline rise in micrometres */
    uint8_t    lift_count      = 0U;  /* consecutive low-magnitude samples */

    /* Low-pass filter state for hump angles (seeded from the first good sample). */
    int32_t    f_ax            = 0;
    int32_t    f_ay            = 0;
    int32_t    f_az            = 0;
    bool       filt_ready      = false;

    /* Debounced hump state, so one noisy sample cannot flip INCLINE/DECLINE. */
    imu_hump_debounce_t hump_db = {HUMP_NONE, HUMP_NONE, 0U};

    for (;;)
    {
        /* Point at the accel data register, then read the 14-byte block. */
        int wr = i2c_write_timeout_us(
            i2c0, MPU6050_I2C_ADDR, &reg_addr, 1U, true, IMU_I2C_TIMEOUT_US);
        int rd = i2c_read_timeout_us(
            i2c0, MPU6050_I2C_ADDR, raw_buf, 14U, false, IMU_I2C_TIMEOUT_US);

        if ((wr < 0) || (rd < 0))
        {
            /* Bus error or timeout: skip this cycle, keep the last good state. */
            vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(IMU_PERIOD_MS));
            continue;
        }

        /* Reassemble big-endian 16-bit samples. */
        int16_t ax = (int16_t)((raw_buf[0] << 8U) | raw_buf[1]);
        int16_t ay = (int16_t)((raw_buf[2] << 8U) | raw_buf[3]);
        int16_t az = (int16_t)((raw_buf[4] << 8U) | raw_buf[5]);
        int16_t gz = (int16_t)((raw_buf[12] << 8U) | raw_buf[13]); /* yaw gyro */

        /* Remove the calibrated resting X/Y bias before computing angles. */
        int16_t cx = (int16_t)(ax - g_cal_ax);
        int16_t cy = (int16_t)(ay - g_cal_ay);

        /*
         * Raw angles: used only by the lift / overturn check below, which must
         * react to a real pickup quickly and so is deliberately not filtered.
         * Roll (Y/Z) catches a one-wheel hump that barely changes pitch.
         */
        int8_t pitch = imu_compute_pitch_deg(cx, az);
        int8_t roll  = imu_compute_roll_deg(cy, az);

        /*
         * Filtered angles: used for the hump state, hump height, the published
         * pitch/roll and the telemetry word. Smoothing the accel axes removes
         * the short push/turn acceleration bursts that read as false tilt.
         */
        if (!filt_ready)
        {
            f_ax       = ax;
            f_ay       = ay;
            f_az       = az;
            filt_ready = true;
        }
        else
        {
            f_ax = imu_lowpass_step(f_ax, ax);
            f_ay = imu_lowpass_step(f_ay, ay);
            f_az = imu_lowpass_step(f_az, az);
        }

        int8_t fpitch = imu_compute_pitch_deg((int16_t)(f_ax - g_cal_ax), (int16_t)f_az);
        int8_t froll  = imu_compute_roll_deg((int16_t)(f_ay - g_cal_ay), (int16_t)f_az);
        int8_t abs_froll = (froll < 0) ? (int8_t)(-froll) : froll;
        g_pitch_deg   = fpitch;
        g_roll_deg    = froll;

        /* Convert gyro Z counts to deg/s and clamp to one telemetry byte. */
        uint16_t yaw_dps = (uint16_t)(abs(gz) / GYRO_LSB_PER_DPS);
        if (yaw_dps > 255U)
        {
            yaw_dps = 255U;
        }

        /* Signed yaw rate: positive = counter-clockwise from above = turning left. */
        int16_t yaw_signed = (int16_t)(gz / GYRO_LSB_PER_DPS);

        /*
         * Lift / overturn safety stop, using the calibrated 1g reference.
         * imu_detect_lift_overturn() folds overturn, low-g, and extreme tilt
         * into one decision; LIFT_SAMPLES consecutive hits debounce transient
         * noise. On the triggering edge, re-assert STOP every cycle while latched.
         */
        bool lift_now = imu_detect_lift_overturn(ax, ay, az, pitch, roll, g_cal_mag);
        lift_count    = lift_now ? (uint8_t)(lift_count + 1U) : 0U;
        bool trigger  = (lift_count >= LIFT_SAMPLES);

        if (!g_safety_stopped && trigger)
        {
            g_safety_stopped = true;
        }

        if (g_safety_stopped)
        {
            uint16_t stop_cmd = PACK_MOTOR_CMD(MOT_CMD_STOP, 0U);
            if (NULL != g_motor_queue)
            {
                (void)xQueueSendToFront(g_motor_queue, &stop_cmd, (TickType_t)0U);
            }
        }

        /* Distance travelled since last cycle, from motor encoder ticks. */
        int32_t curr_ticks  = motor_get_average_ticks();
        int32_t delta_ticks = abs(curr_ticks - prev_ticks);
        prev_ticks          = curr_ticks;
        uint16_t step_dist_mm = (uint16_t)(
            ((uint32_t)delta_ticks * 10U) / (uint32_t)TICKS_PER_CM);

        /*
         * Hump state machine, driven by the filtered pitch/roll and debounced
         * (ignored while lifted/stopped).
         */
        hump_state_t raw_hump = HUMP_NONE;

        if (!lift_now && !g_safety_stopped)
        {
            if ((fpitch >= HUMP_INCLINE_DEG) || (abs_froll >= HUMP_INCLINE_DEG))
            {
                raw_hump = HUMP_INCLINE;
            }
            else if (fpitch <= HUMP_DECLINE_DEG)
            {
                raw_hump = HUMP_DECLINE;
            }
            g_hump_state = imu_hump_debounce(&hump_db, raw_hump);
        }
        else
        {
            /* Lifted/stopped: no hump, and restart the debouncer from level. */
            hump_db.stable    = HUMP_NONE;
            hump_db.candidate = HUMP_NONE;
            hump_db.count     = 0U;
            g_hump_state      = HUMP_NONE;
        }

        if ((HUMP_INCLINE == g_hump_state) && (HUMP_INCLINE == raw_hump))
        {
            uint16_t total_mm = 0U;

            if (fpitch >= HUMP_INCLINE_DEG)
            {
                /* Two-wheel incline: accumulate step_dist_mm * sin(pitch) in micrometres
                 * BEFORE dividing by 1000 so small 20 ms steps do not truncate to 0. */
                current_hump_um = imu_accumulate_incline_um(
                    current_hump_um, step_dist_mm, fpitch);
                total_mm = (uint16_t)(current_hump_um / 1000U);
            }
            else
            {
                /* One-wheel hump (right wheel only): height = track_width * sin(|roll|) */
                total_mm = imu_estimate_hump_height_trig_mm(
                    WHEEL_TRACK_WIDTH_MM, abs_froll);
            }

            if (total_mm > 254U)
            {
                total_mm = 254U;  /* keep within a single telemetry byte */
            }
            if ((uint8_t)total_mm > g_max_hump_mm)
            {
                g_max_hump_mm = (uint8_t)total_mm;  /* track the peak */
            }
        }
        else if (HUMP_NONE == g_hump_state)
        {
            /* Back on level ground: reset the running incline accumulator. */
            current_hump_um = 0U;
        }

        /* Classify the motion event in priority order (highest first). */
        if (g_safety_stopped)
        {
            g_motion_event = IMU_EVT_LIFTED;
        }
        else if (HUMP_INCLINE == g_hump_state)
        {
            g_motion_event = IMU_EVT_CLIMBING_HUMP;
        }
        else if (HUMP_DECLINE == g_hump_state)
        {
            g_motion_event = IMU_EVT_DESCENDING_HUMP;
        }
        else if (yaw_dps >= TURN_RATE_THRESH_DPS)
        {
            /* Threshold uses the magnitude, so yaw_signed is never 0 here. */
            g_motion_event = (yaw_signed > 0) ? IMU_EVT_TURNING_LEFT
                                              : IMU_EVT_TURNING_RIGHT;
        }
        else if (motor_get_speed_cm_s() > 0U)
        {
            g_motion_event = IMU_EVT_ACCELERATING;
        }
        else
        {
            g_motion_event = IMU_EVT_STATIONARY;
        }

        /* Publish the packed state and arm the next cycle. */
        uint32_t telem = imu_pack_telemetry(g_motion_event, g_hump_state,
                                            g_safety_stopped, fpitch,
                                            g_max_hump_mm, (uint8_t)yaw_dps);
        (void)mqtt_enqueue_telemetry(TELEMETRY_ID_IMU, telem);

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(IMU_PERIOD_MS));
    }
}

/*
 * Bench self-check: initialise the IMU, confirm it answers on I2C by reading
 * WHO_AM_I, then take one accel sample and print it with the computed pitch.
 * Only 0x00 and 0xFF are rejected for WHO_AM_I so clone boards (which may not
 * return 0x68) still pass. Returns true if the sensor responded with non-zero
 * accel data.
 *
 * Also calibrates the accelerometer once (about 0.5 s, car must be level and
 * still) so the calibration finishes while the car is parked, before driving
 * starts. A rejected calibration only prints a warning and uses the defaults;
 * it never makes the self-check fail. Must run from a task (uses vTaskDelay).
 */
bool imu_self_check(void)
{
    imu_terrain_setup();

    uint8_t reg_who = REG_WHO_AM_I;
    uint8_t who_val = 0U;

    int wr = i2c_write_timeout_us(
        i2c0, MPU6050_I2C_ADDR, &reg_who, 1U, true, IMU_I2C_TIMEOUT_US);
    int rd = i2c_read_timeout_us(
        i2c0, MPU6050_I2C_ADDR, &who_val, 1U, false, IMU_I2C_TIMEOUT_US);

    if ((wr < 0) || (rd < 0) || (0x00U == who_val) || (0xFFU == who_val))
    {
        printf("  -> [ERROR] I2C0 read failed (wr=%d, rd=%d, WHO=0x%02X)\n",
               wr, rd, who_val);
        return false;
    }

    uint8_t reg_acc = REG_ACCEL_XOUT_H;
    uint8_t buf[6]  = {0};

    (void)i2c_write_timeout_us(
        i2c0, MPU6050_I2C_ADDR, &reg_acc, 1U, true, IMU_I2C_TIMEOUT_US);
    (void)i2c_read_timeout_us(
        i2c0, MPU6050_I2C_ADDR, buf, 6U, false, IMU_I2C_TIMEOUT_US);

    int16_t ax = (int16_t)((buf[0] << 8U) | buf[1]);
    int16_t ay = (int16_t)((buf[2] << 8U) | buf[3]);
    int16_t az = (int16_t)((buf[4] << 8U) | buf[5]);
    int8_t  pitch = imu_compute_pitch_deg(ax, az);

    printf("  -> MPU6050 online (WHO_AM_I=0x%02X) | Accel raw: ax=%d ay=%d az=%d | Pitch=%d deg\n",
           who_val, ax, ay, az, (int)pitch);

    bool sensor_ok = ((0 != ax) || (0 != ay) || (0 != az));

    /* Calibrate once, only after the sensor has answered with real data. */
    if (sensor_ok && !g_cal_done)
    {
        if (imu_calibrate())
        {
            printf("  -> IMU calibrated (car level): cal_ax=%d cal_ay=%d cal_mag=%ld\n",
                   (int)g_cal_ax, (int)g_cal_ay, (long)g_cal_mag);
        }
        else
        {
            printf("  -> [WARN] IMU calibration rejected (car not level/still?) - using defaults\n");
        }
    }

    return sensor_ok;
}