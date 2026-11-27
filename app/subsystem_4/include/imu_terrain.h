#ifndef IMU_TERRAIN_H
#define IMU_TERRAIN_H

/*
 * IMU Terrain Monitor (Buddy 4 / Subsystem 4) - public header.
 *
 * This subsystem owns the MPU6050 6-axis IMU on I2C0 and turns its raw
 * accelerometer/gyroscope samples into higher-level "terrain" information for
 * the rest of the car:
 *   - vehicle pitch angle (for incline/decline detection),
 *   - a hump state machine (climbing / descending / level ground),
 *   - an estimated hump height in millimetres,
 *   - a coarse motion event (stationary, turning left/right, lifted, ...),
 *   - a packed telemetry word published over MQTT.
 *
 * Only this subsystem drives I2C0 and the IMU interrupt line; every other
 * subsystem reads the results through the getter functions declared below
 * (e.g. S5 obstacle avoidance reads terrain_hump_state()).
 */

#include <stdint.h>
#include <stdbool.h>
#include "pico/stdlib.h"
#include "FreeRTOS.h"
#include "obstacle_integration.h"   /* shared hump_state_t and telemetry types */

/* ----- Pin map (owned by Subsystem 4) ----- */
#define PIN_I2C0_SDA            (0U)    /* GP0  - I2C0 SDA to MPU6050 */
#define PIN_I2C0_SCL            (1U)    /* GP1  - I2C0 SCL to MPU6050 */
#define PIN_IMU_INT_GPIO        (22U)   /* GP22 - MPU6050 INT (motion/shock) */

/* ----- MPU6050 I2C address and register map ----- */
#define MPU6050_I2C_ADDR        (0x68U) /* default 7-bit address (AD0 = low) */
#define REG_PWR_MGMT_1          (0x6BU) /* power management: write 0 to wake */
#define REG_INT_ENABLE          (0x38U) /* interrupt enable configuration */
#define REG_ACCEL_XOUT_H        (0x3BU) /* first of 14 accel/temp/gyro bytes */
#define REG_WHO_AM_I            (0x75U) /* device ID (0x68 on a genuine MPU6050) */

/* ----- Task timing and telemetry ----- */
#define IMU_PERIOD_MS           (20U)   /* sample period -> 50 Hz update rate */
#define TELEMETRY_ID_IMU        (0x04U) /* telemetry source id for IMU messages */

/*
 * ----- Pitch/roll thresholds that define a "hump" (after calibration) -----
 * The real humps are ~3 deg, so the threshold has to sit at 3 deg. Note that
 * 3 deg is only ~0.05 g of push or turn acceleration on an accel-only angle,
 * so false humps are suppressed by the low-pass filter and the debounce below
 * rather than by a higher threshold.
 */
#define HUMP_INCLINE_DEG        (3)     /* filtered pitch/|roll| >= this -> incline */
#define HUMP_DECLINE_DEG        (-3)    /* filtered pitch <= this -> decline */

/* ----- Hump-detection smoothing (the lift check still uses raw samples) ----- */
#define IMU_FILTER_DIV          (8)     /* low-pass: filt += (x - filt)/8 -> ~160 ms time constant at 50 Hz */
#define HUMP_DEBOUNCE_SAMPLES   (5U)    /* consecutive samples (5 x 20 ms) before the hump state changes */

/* ----- Lift / overturn safety-stop thresholds ----- */
#define OVERTURN_AZ_LSB         (-8192) /* az below this -> overturned (gravity up) */
#define LIFT_LOWG_PCT           (70)    /* lift if total accel < this % of calibrated 1g */
#define LIFT_TILT_DEG           (45)    /* |pitch| or |roll| >= this -> lifted/tilted */
#define LIFT_SAMPLES            (2U)    /* consecutive lift samples before latch */

/* ----- Startup calibration (accel bias + 1g reference) ----- */
#define CAL_SAMPLES             (25U)   /* ~0.5 s of samples averaged at boot */
#define CAL_AZ_MIN              (14000) /* az must be in a sane 1g window ... */
#define CAL_AZ_MAX              (18000) /* ... else calibration is rejected */
#define CAL_XY_MAX              (4000)  /* |ax|,|ay| must be small (car level) */
#define CAL_DEFAULT_MAG         (16384) /* 1g fallback if calibration rejected */

/*
 * Coarse motion classification derived from the IMU each cycle. Reported in the
 * low 3 bits [2:0] of the telemetry flags byte so the dashboard can show what
 * the car is doing without decoding raw sensor data.
 */
typedef enum {
    IMU_EVT_STATIONARY      = 0U,   /* not moving */
    IMU_EVT_ACCELERATING    = 1U,   /* moving forward on level ground */
    IMU_EVT_TURNING_LEFT    = 2U,   /* yaw rate above threshold, counter-clockwise (left) */
    IMU_EVT_CLIMBING_HUMP   = 3U,   /* pitched up onto an incline */
    IMU_EVT_DESCENDING_HUMP = 4U,   /* pitched down on a decline */
    IMU_EVT_LIFTED          = 5U,   /* robot lifted or overturned - safety stop latched */
    IMU_EVT_TURNING_RIGHT   = 6U    /* yaw rate above threshold, clockwise (right) */
} imu_motion_event_t;

/*
 * Pure computation helpers (no hardware access) - also exercised by the unit
 * tests in imu_terrain_test.c.
 */

/* Convert raw X/Z accelerometer counts to a pitch angle in whole degrees. */
int8_t   imu_compute_pitch_deg(int16_t ax_raw, int16_t az_raw);

/* Convert raw Y/Z accelerometer counts to a roll angle (one-wheel/side tilt). */
int8_t   imu_compute_roll_deg(int16_t ay_raw, int16_t az_raw);

/* Trig estimate: vertical rise (mm) from distance travelled up a slope + pitch. */
uint16_t imu_estimate_hump_height_trig_mm(uint16_t slope_dist_mm, int8_t pitch_deg);

/* Impulse estimate: hump height (mm) from a measured vertical velocity change. */
uint16_t imu_estimate_hump_height_impulse_mm(uint16_t delta_vz_mm_s);

/*
 * One step of the low-pass (exponential moving average) filter applied to the
 * raw accelerometer axes before hump angles are computed. Returns
 * filtered + (sample - filtered) / IMU_FILTER_DIV. A single noisy sample moves
 * the output by at most 1/IMU_FILTER_DIV of the jump.
 */
int32_t imu_lowpass_step(int32_t filtered, int16_t sample);

/*
 * Hump-state debouncer: the stable state only changes after HUMP_DEBOUNCE_SAMPLES
 * consecutive samples of the same different raw state. Initialise all fields
 * to HUMP_NONE / HUMP_NONE / 0U.
 */
typedef struct {
    hump_state_t stable;      /* state reported to the rest of the system */
    hump_state_t candidate;   /* state the recent raw samples are agreeing on */
    uint8_t      count;       /* consecutive samples seen for candidate */
} imu_hump_debounce_t;

/* Feed one raw hump classification; returns the (debounced) stable state. */
hump_state_t imu_hump_debounce(imu_hump_debounce_t *p_db, hump_state_t raw);

/*
 * Incline accumulator step used by the task: returns current_um plus this
 * cycle's rise (step_dist_mm * sin(pitch)) in micrometres. Pitch <= 0 adds 0.
 */
uint32_t imu_accumulate_incline_um(uint32_t current_um, uint16_t step_dist_mm,
                                   int8_t pitch_deg);

/*
 * Pure single-sample lift/overturn test. True if overturned (az), in low-g
 * (total accel below LIFT_LOWG_PCT of cal_mag), or tilted past LIFT_TILT_DEG.
 * pitch/roll are the already-computed (calibrated) angles; cal_mag is the
 * calibrated 1g magnitude (pass CAL_DEFAULT_MAG when uncalibrated).
 */
bool imu_detect_lift_overturn(int16_t ax, int16_t ay, int16_t az,
                              int8_t pitch, int8_t roll, int32_t cal_mag);

/* Pack the current terrain/motion state into one 32-bit telemetry word. */
uint32_t imu_pack_telemetry(imu_motion_event_t evt, hump_state_t hump,
                            bool safety_stop, int8_t pitch_deg,
                            uint8_t max_hump_mm, uint8_t yaw_rate_dps);

/* One-time hardware init: I2C0, MPU6050 wake-up, and the INT GPIO. */
void imu_terrain_setup(void);

/* Shock ISR handler called from Subsystem 2's master GPIO callback on GP22. */
void imu_shock_isr_handler(void);

/* --- Cross-subsystem getters (safe to call from any task) --- */
hump_state_t       terrain_hump_state(void);        /* current hump state (read by S5) */
uint8_t            imu_get_max_hump_height_mm(void); /* peak hump height seen, in mm */
int8_t             imu_get_pitch_deg(void);          /* latest filtered pitch angle, in degrees */
int8_t             imu_get_roll_deg(void);           /* latest filtered roll angle, in degrees */
imu_motion_event_t imu_get_motion_event(void);       /* latest motion classification */
bool               imu_is_safety_stopped(void);      /* true once lift/overturn latched */

/* FreeRTOS task entry point: samples the IMU every IMU_PERIOD_MS forever. */
void vImuTerrainTask(void *p_params);

/* Bench check: init, read WHO_AM_I and one accel sample, print, return ok. */
bool imu_self_check(void);

#endif