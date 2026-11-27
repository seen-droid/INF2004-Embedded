#ifndef MOTOR_PID_DRIVER_H
#define MOTOR_PID_DRIVER_H

#include <stdint.h>
#include <stdbool.h>
#include "pico/stdlib.h"
#include "FreeRTOS.h"
#include "queue.h"

#define PIN_ENC_L_A             (2U)
#define PIN_ENC_L_B             (3U)
#define PIN_ENC_R_A             (4U)
#define PIN_ENC_R_B             (5U)

#define PIN_MOT_L_M1A           (8U)
#define PIN_MOT_L_M1B           (9U)
#define PIN_MOT_R_M2A           (10U)
#define PIN_MOT_R_M2B           (11U)

#define PIN_IMU_INT             (22U)
#define PIN_IR_R_BARCODE        (27U)

#define FAULT_MOTOR_STALL_BIT   (1U << 0U)
#define FAULT_ENCODER_BIT       (1U << 1U)

/* Unified 2-bit command field [15:14] compatible with Subsystem 5 */
#define MOT_CMD_STOP            (0U)
#define MOT_CMD_UTURN           (0U)
#define MOT_CMD_FORWARD         (1U)
#define MOT_CMD_LEFT            (2U)
#define MOT_CMD_RIGHT           (3U)
#define MOT_CMD_BACKWARD        (4U)

#define PACK_MOTOR_CMD(mode, payload) \
    ((uint16_t)((((uint16_t)(mode) & 0x03U) << 14U) | ((uint16_t)(payload) & 0x3FFFU)))

#define PID_PERIOD_MS           (20U)
#define PWM_WRAP_VALUE          (20000U)
#define MAX_SAFE_SPEED_PWM      (16383U)
#define DEFAULT_CRUISE_PWM      (7000U)
#define DEFAULT_TURN_PWM        (6500U)
#define TICK_TARGET_MAX_PAYLOAD (1800U)
#define STALL_CHECK_CYCLES      (25U)

#define TICKS_PER_CM            (28U)
#define TURN_90_TICKS           (450)
#define UTURN_180_TICKS         (900)

#define TELEMETRY_ID_MOTOR      (0x02U)

/* S3 smooth steering (Buddy 3): PWM added to one wheel and taken from the
 * other at steer = +/-100 (see motor_set_steer). TUNE: bigger = sharper. */
#define MOTOR_STEER_PWM_MAX     (3000)

typedef struct {
    uint16_t pwm_wrap;
    uint16_t max_speed;
    bool     log;
} motor_config_t;

extern volatile uint8_t g_system_faults;
extern QueueHandle_t    g_motor_queue;

motor_config_t motor_setup(uint16_t pwm_wrap, uint16_t max_speed, bool log);
void motor_set_raw(uint8_t cmd_mode, uint16_t pwm_left, uint16_t pwm_right);

void moveForward(uint16_t distance_cm);
void moveBackward(uint16_t distance_cm);
void turnLeft(uint16_t angle_deg);
void turnRight(uint16_t angle_deg);
void stop(void);

int32_t  motor_get_average_ticks(void);
int32_t  motor_get_left_ticks(void);
int32_t  motor_get_right_ticks(void);
uint32_t motor_get_distance_cm(void);
uint16_t motor_get_speed_cm_s(void);
bool     motor_is_busy(void);   /* true while a turn / distance move is still running */
void     motor_reset_ticks(void);

/* S3 smooth steering (Buddy 3): -100 (curve left) .. 0 (straight) .. +100
 * (curve right). Used only while driving FORWARD with no distance target;
 * turns, stops and distance moves ignore it. Safe to call from any task. */
void     motor_set_steer(int8_t steer);

void master_gpio_callback(uint gpio, uint32_t events);
void vMotionControlTask(void *p_params);

#endif
