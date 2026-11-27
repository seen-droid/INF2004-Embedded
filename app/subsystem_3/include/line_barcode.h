#ifndef LINE_BARCODE_H
#define LINE_BARCODE_H

/* ==========================================================================
 * Buddy 3 - line sensing and barcode decoding (SENSING ONLY)
 *
 * This subsystem reads the IR sensors and REPORTS what it sees. It never
 * sends motor commands. Whoever drives the car (e.g. Buddy 2's motor task
 * or the main control loop) calls the functions at the bottom of this file
 * and decides what to do with the answers.
 *
 * Typical use by the driving code, every control cycle:
 *
 *     if (line_is_lost()) {
 *         pivot towards line_get_search_dir();          // find it again
 *     } else {
 *         steer by line_get_steer();                    // -100..+100
 *     }
 *     barcode_cmd_t bc = line_take_barcode();           // one-shot
 *     if (bc != BARCODE_CMD_NONE) { do that turn; }
 * ========================================================================== */

#include <stdint.h>
#include <stdbool.h>
#include "pico/stdlib.h"
#include "FreeRTOS.h"
#include "queue.h"

/* ------------------------------------------------------------------------
 * Sensors (as ACTUALLY wired on the robot - confirmed with ir_sensor_check;
 * the barcode and middle cables are the opposite way round to the plan)
 *   LEFT   GP26 digital  -> reads the barcode (left of the line)
 *   MIDDLE GP28 analogue -> how dark under the middle of the car (A0 output)
 *   RIGHT  GP27 analogue -> sits JUST OUTSIDE the line's right edge, on
 *                           white when the car is centred (see below)
 * ADC input number = pin - 26. Each read selects its input first, so the
 * ADC order does not matter.
 * ------------------------------------------------------------------------ */
#define IR_BARCODE_D0_PIN         (26U)   /* left, digital (barcode)       */
#define IR_MIDDLE_A0_PIN          (28U)   /* middle, analogue (was D0)     */
#define IR_MIDDLE_ADC_INPUT       (2U)    /* GP28 = ADC input 2            */
#define IR_EDGE_A0_PIN            (27U)   /* right, analogue               */
#define IR_EDGE_ADC_INPUT         (1U)    /* GP27 = ADC input 1            */

#define D0_BLACK_LEVEL            (1U)    /* digital output level on black */
#define ADC_SAMPLE_COUNT          (4U)    /* ADC reads averaged per sensor */

/* ------------------------------------------------------------------------
 * Smooth line following (middle + right analogue sensors).
 *
 * Calibration learns each sensor's whitest and blackest reading; every
 * reading is then turned into a "darkness" 0 (white) .. 1000 (black).
 * The two darkness values give the line POSITION, and the position gives
 * the line ERROR: -1000 (line far left) .. 0 (centred) .. +1000 (right).
 *
 * Our sensors read almost only "black" or "white" (hardly anything in
 * between), so the right sensor is placed JUST OUTSIDE the line's right edge:
 *   middle black, right white   -> centred          (pos about LINE_CENTRE_POS)
 *   middle fading, right white  -> line moved LEFT  (pos negative)
 *   right sees black            -> line moved RIGHT (pos positive)
 * The side the line was last seen on is remembered: if the right sensor saw
 * it -> right; if only the middle did -> left (no sensor on that side).
 *
 * Credit: the idea of calibrated analogue sensors, a weighted line position,
 * the "last side" rule and the short line-lost delay come from another
 * group's design; rewritten here for our code.
 *
 * Measured on the robot (right sensor at its real height):
 *   white 150-180, half on the edge 190-230, fully on black 2500-3000.
 * ------------------------------------------------------------------------ */
#define LINE_ERR_MAX              (1000)    /* error range is -1000..+1000      */
#define LINE_BLACK_IS_HIGH        (1)       /* 1: black reads HIGHER than white */
#define LINE_CAL_MS               (10000U)  /* start-up calibration window (ms) */
#define LINE_MIN_CAL_RANGE        (300U)    /* min (black - white) to accept    */
#define LINE_PRESENT_MIN          (300U)    /* darkness: "line seen" if >= this */
#define LINE_BLACK_ON             (600U)    /* darkness: becomes black above    */
#define LINE_BLACK_OFF            (400U)    /* darkness: back to white below    */
#define LINE_CENTRE_POS           (-110)    /* TUNE: 'pos' when car is centred  */
#define LINE_STEER_DEADBAND       (50)      /* TUNE: |error| below this -> 0    */
#define LINE_STEER_GAIN_X10       (4)       /* TUNE: steer = error/10 x gain/10;
                                               10 = 1.0, 7 = softer, negative
                                               = steer the other way           */
#define LINE_STEER_KD_X10         (10)      /* TUNE: damping ("brake"). Adds
                                               change-of-error-over-LINE_D_MS
                                               /10 x KD/10 to the steer: steers
                                               less while the line is already
                                               coming back. 0 = off            */
#define LINE_D_MS                 (20U)     /* time the error change is taken
                                               over (multiple of 5 ms)         */
#define LINE_SIDE_SEEN            (250U)    /* darkness: "this sensor saw it"
                                               for the last-side memory        */
#define LINE_LOST_MS              (40U)     /* no line this long -> LOST        */

/* Junction (cross line / T): normally only the middle is black. A cross
 * line covers the middle AND the right sensor at the same time. It counts
 * only if the car was going roughly straight just before (on a bend the
 * line slides across both sensors), and only once per junction.
 * Measured: real junction mid 941 + right 926; a normal swing with the line
 * between the sensors mid 787 + right 625 (must NOT count). */
#define LINE_JUNC_DARK            (800U)    /* TUNE: both sensors this dark     */
#define LINE_JUNC_MS              (15U)     /* ... for this long (3 readings)   */
#define LINE_JUNC_STRAIGHT_ERR    (400)     /* TUNE: |error| below this before  */
#define LINE_JUNC_STRAIGHT_MS     (80U)     /* ... for this long = "straight"   */
#define LINE_JUNC_REARM_MS        (100U)    /* not both black this long ->
                                               ready for the next junction     */
#define LINE_ADC_WHITE_DEFAULT    (150U)    /* used until a calibration passes  */
#define LINE_ADC_BLACK_DEFAULT    (1500U)   /* used until a calibration passes  */
#define LINE_LOG_MS               (200U)    /* how often [LINE] pos/err prints  */

/* Edge zone, now worked out from the steering (kept for callers that ask
 * "which side of the edge is the right sensor on?"). */
typedef enum {
    EDGE_ZONE_WHITE = -1,   /* line is to the left  -> steer left  */
    EDGE_ZONE_EDGE  =  0,   /* centred               -> straight    */
    EDGE_ZONE_BLACK =  1    /* line is to the right -> steer right */
} edge_zone_t;

/* What the line says the car should do (see line_get_steer() for how much). */
typedef enum {
    LINE_GO_STRAIGHT = 0U,
    LINE_STEER_LEFT  = 1U,
    LINE_STEER_RIGHT = 2U,
    LINE_LOST        = 3U
} line_advice_t;

typedef enum {
    BARCODE_CMD_NONE     = 0U,
    BARCODE_CMD_LEFT     = 1U,
    BARCODE_CMD_RIGHT    = 2U,
    BARCODE_CMD_STRAIGHT = 3U,
    BARCODE_CMD_UTURN    = 4U
} barcode_cmd_t;

#define TELEMETRY_ID_LINE_BARCODE (0x03U)
#define LINE_PERIOD_MS            (5U)    /* line sensors read every 5 ms     */
#define BC_PERIOD_MS              (20U)   /* barcode + telemetry step: every
                                             20 ms, as before (multiple of
                                             LINE_PERIOD_MS)                  */

/* ------------------------------------------------------------------------
 * Barcode geometry, from "Barcode & Line Specification":
 *   Code 39, three characters: '*' <data> '*'
 *   approx. 141 mm from the leading edge of the start bar to the trailing
 *   edge of the stop bar; narrow element ~3 mm, wide element ~9 mm (3:1).
 *   Each character = 9 elements (5 bars, 4 spaces), exactly 3 of them wide
 *   = 6*1 + 3*3 = 15 modules. Characters are separated by one narrow space.
 *   => 3*15 + 2 = 47 modules, 47 * 3 mm = 141 mm
 *   => 3*9  + 2 = 29 elements (15 bars + 14 spaces) = 30 edges
 * ------------------------------------------------------------------------ */
#define BC_LENGTH_MM              (141U)  /* expected start bar -> end of stop bar */
#define BC_MODULES                (47U)   /* narrow-widths in one barcode          */
#define BC_ELEMENTS               (29U)   /* bars + spaces in one barcode          */
#define BC_EDGES                  (BC_ELEMENTS + 1U)

/* Capture window: after the start bar, keep collecting until the full 29
 * elements are seen. Abort if we travel well past 141 mm without them, or if
 * any single bar/space is longer than BC_MAX_RUN_MM (a wide element is 9 mm),
 * which means we were not on a barcode after all (e.g. crossed the line). */
#define BC_WINDOW_MM              (2U * BC_LENGTH_MM)
#define BC_MAX_RUN_MM             (30U)
#define BC_LENGTH_TOL_PCT         (35U)       /* only used for the warning print   */
#define BC_IDLE_TIMEOUT_US        (1500000U)  /* abort if no edge for 1.5 s        */
#define BC_GLITCH_US              (500U)      /* edges closer than this are noise  */
#define BC_MIN_ENCODER_MM         (20U)       /* below this, encoders are not used */

/* ---- pure helpers (no hardware; used by the task and by the tests) ---- */

/* Decode one Code 39 barcode from its 29 element widths (bar, space, bar ...
 * in the order they were crossed). Any unit works (mm, encoder ticks, us):
 * only the ratios matter. Reads both directions. Returns the data character
 * between the two '*' characters, or '\0' if the widths are not a valid
 * '*' X '*' Code 39 barcode. */
char barcode_decode_code39(const uint32_t *widths, uint8_t count);

/* Barcode Navigation table: A = left, B = right, C = straight, D = U-turn. */
barcode_cmd_t barcode_char_to_cmd(char c);

uint32_t line_pack_telemetry(bool bc_black, bool mid_black, bool edge_dark,
                             bool line_lost, barcode_cmd_t cmd,
                             uint8_t edge_count, uint16_t edge_adc);

/* ---- the task and the interrupt ---------------------------------------- */

void line_barcode_setup(void);
bool line_self_check(void);
void barcode_ir_isr_handler(void);
void vLineBarcodeTask(void *p_params);

/* ---- OUTPUTS: line every 5 ms, barcode every 20 ms --------------------- */

bool          line_detected(void);          /* true = line seen (not lost)        */
bool          line_is_lost(void);           /* true = neither sensor sees it      */
line_advice_t line_get_advice(void);        /* straight / left / right / lost     */
int8_t        line_get_steer(void);         /* -100 hard left .. +100 hard right  */
int16_t       line_get_error(void);         /* -1000 (left) .. +1000 (right)      */
line_advice_t line_get_search_dir(void);    /* if lost: which way to look         */
edge_zone_t   line_get_edge_zone(void);     /* white side / on edge / black side  */
uint16_t      line_get_edge_adc(void);      /* raw right-sensor reading           */

/* Start-up calibration (see LINE_CAL_MS). Safe to call from any task.
 * false while calibrating: the car must not drive yet. */
bool          s3_line_ready(void);

/* Junctions (see LINE_JUNC_*). line_take_junction() returns true ONCE per
 * junction (then false until the next one), like line_take_barcode(). */
bool          line_take_junction(void);
uint16_t      line_get_junction_count(void);   /* junctions seen since boot */

barcode_cmd_t line_take_barcode(void);      /* NEW command once, then NONE        */
barcode_cmd_t line_get_last_barcode(void);  /* last command (does not clear)      */
char          line_get_last_barcode_char(void);

#endif