/* ==========================================================================
 * line_barcode.c - Buddy 3: line sensing and barcode decoding (SENSING ONLY)
 *
 * Reads the line sensors every 5 ms (barcode step every 20 ms) and publishes what it sees through
 * the getter functions at the bottom of this file. It NEVER sends motor
 * commands; the subsystem that drives the car reads these outputs.
 *
 *   LEFT   GP26 digital  -> barcode (own interrupt, see barcode_gpio_irq)
 *   MIDDLE GP28 analogue -> how dark, 0..1000  } together: smooth line
 *   RIGHT  GP27 analogue -> how dark, 0..1000  } error -> steering advice
 *
 * At start-up the task first spends LINE_CAL_MS learning each analogue
 * sensor's white and black readings. Until that succeeds, s3_line_ready()
 * is false and the car must not drive.
 * ========================================================================== */
#include "line_barcode.h"
#include "motor_pid_driver.h"   /* read-only: TICKS_PER_CM, motor_get_average_ticks() */
#include "hardware/adc.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "pico/time.h"
#include "task.h"
#include <stdio.h>
#include <stdlib.h>

/* Encoder history used to turn edge timestamps into distance travelled.
 * One sample per 20 ms task cycle; 256 samples = 5.1 s, enough to cover the
 * whole 141 mm barcode even at ~3 cm/s. */
#define BC_HIST_LEN             (256U)

/* Telemetry goes to the WiFi subsystem if it is linked in; otherwise this
 * stand-in does nothing, so this subsystem still builds on its own. */
__attribute__((weak)) bool mqtt_enqueue_telemetry(uint8_t source_id, uint32_t packed_data)
{
    (void)source_id;
    (void)packed_data;
    return true;
}

/* ---- one-time setup guard (prevents duplicate raw IRQ registration) ---- */
static bool                   s_line_setup_done  = false;

/* ---- barcode capture (written by the interrupt) ----------------------- */
static volatile uint32_t      g_r_edges          = 0U;

/* Edge 0 is the leading edge of the start bar; even edges are white->black,
 * odd edges are black->white. g_bc_edge_count == 0 means "idle, waiting for
 * a start bar". */
static volatile uint32_t      g_bc_edge_us[BC_EDGES];
static volatile uint8_t       g_bc_edge_count    = 0U;

/* ---- outputs (written by the task, read by other subsystems) ---------- */
static volatile bool          g_line_lost        = true;
static volatile edge_zone_t   g_edge_zone        = EDGE_ZONE_EDGE;
static volatile int8_t        g_steer            = 0;
static volatile int16_t       g_error            = 0;      /* -1000..+1000 */
static volatile bool          g_line_ready       = false;  /* calibrated   */
static volatile bool          g_junction_pending = false;  /* one-shot     */
static volatile uint16_t      g_junction_count   = 0U;
static volatile line_advice_t g_advice           = LINE_LOST;
static volatile line_advice_t g_search_dir       = LINE_STEER_LEFT;
static volatile uint16_t      g_last_edge_adc    = 0U;
static volatile barcode_cmd_t g_last_barcode_cmd = BARCODE_CMD_NONE;
static volatile char          g_last_barcode_chr = '\0';
static volatile bool          g_barcode_pending  = false;

/* ---- encoder history (task only) -------------------------------------- */
static uint32_t               s_hist_us[BC_HIST_LEN];
static int32_t                s_hist_ticks[BC_HIST_LEN];
static uint32_t               s_hist_n           = 0U;

/* ---------------------------------------------------------------------- */
/* Code 39 table. Bit 8 = first element (a bar), bit 0 = last element (a  */
/* bar); 1 = wide. Every pattern has exactly three wide elements.         */
/* ---------------------------------------------------------------------- */
typedef struct {
    char     chr;
    uint16_t pattern;
} code39_entry_t;

static const code39_entry_t k_code39[] = {
    { '0', 0x034U }, { '1', 0x121U }, { '2', 0x061U }, { '3', 0x160U },
    { '4', 0x031U }, { '5', 0x130U }, { '6', 0x070U }, { '7', 0x025U },
    { '8', 0x124U }, { '9', 0x064U }, { 'A', 0x109U }, { 'B', 0x049U },
    { 'C', 0x148U }, { 'D', 0x019U }, { 'E', 0x118U }, { 'F', 0x058U },
    { 'G', 0x00DU }, { 'H', 0x10CU }, { 'I', 0x04CU }, { 'J', 0x01CU },
    { 'K', 0x103U }, { 'L', 0x043U }, { 'M', 0x142U }, { 'N', 0x013U },
    { 'O', 0x112U }, { 'P', 0x052U }, { 'Q', 0x007U }, { 'R', 0x106U },
    { 'S', 0x046U }, { 'T', 0x016U }, { 'U', 0x181U }, { 'V', 0x0C1U },
    { 'W', 0x1C0U }, { 'X', 0x091U }, { 'Y', 0x190U }, { 'Z', 0x0D0U },
    { '-', 0x085U }, { '.', 0x184U }, { ' ', 0x0C4U }, { '*', 0x094U },
    { '$', 0x0A8U }, { '/', 0x0A2U }, { '+', 0x08AU }, { '%', 0x02AU },
};

/* Barcode Navigation table from the project brief:
 *   A = Turn Left, B = Turn Right, C = Go Straight, D = U-Turn.
 * Any other character is still decoded, printed and stored, but does not
 * move the car. */
barcode_cmd_t barcode_char_to_cmd(char c)
{
    switch (c)
    {
        case 'A': return BARCODE_CMD_LEFT;       /* Turn Left   */
        case 'B': return BARCODE_CMD_RIGHT;      /* Turn Right  */
        case 'C': return BARCODE_CMD_STRAIGHT;   /* Go Straight */
        case 'D': return BARCODE_CMD_UTURN;      /* U-Turn      */
        default:  return BARCODE_CMD_NONE;
    }
}

/* ======================================================================
 * Smooth line following: calibration -> darkness -> position -> error.
 *
 * Credit: the calibrated analogue sensors and the weighted line position
 * come from another group's design, rewritten here for our code.
 * Integer maths only; int32_t is used for the multiplications.
 * Everything in this section is used by the line task only.
 * ====================================================================== */

enum { S_MID = 0, S_RIGHT = 1, LINE_SENSORS = 2 };

/* Line task cycles in a row without a line before it counts as LOST
 * (40 ms / 5 ms = 8), and line cycles per barcode/telemetry step (4). */
#define LINE_LOST_CYCLES        (LINE_LOST_MS / LINE_PERIOD_MS)
#define LINE_CYCLES_PER_BC      (BC_PERIOD_MS / LINE_PERIOD_MS)
#define LINE_D_CYCLES           (LINE_D_MS / LINE_PERIOD_MS)   /* damping: 20 / 5 = 4 */
#define LINE_JUNC_CYCLES        (LINE_JUNC_MS / LINE_PERIOD_MS)            /* 3  */
#define LINE_JUNC_STRAIGHT_CYC  (LINE_JUNC_STRAIGHT_MS / LINE_PERIOD_MS)   /* 16 */
#define LINE_JUNC_REARM_CYCLES  (LINE_JUNC_REARM_MS / LINE_PERIOD_MS)      /* 20 */

static const char * const k_line_name[LINE_SENSORS] = { "middle", "right" };

typedef struct
{
    uint16_t raw_min[LINE_SENSORS];   /* calibration in use (12-bit ADC)  */
    uint16_t raw_max[LINE_SENSORS];
    uint16_t cal_min[LINE_SENSORS];   /* calibration being measured       */
    uint16_t cal_max[LINE_SENSORS];
    uint16_t dark[LINE_SENSORS];      /* 0 (white) .. 1000 (black)        */
    int16_t  pos;                     /* raw line position, for tuning    */
    int16_t  error;                   /* -1000 (left) .. +1000 (right)    */
    int16_t  d_err;                   /* error change over LINE_D_MS      */
    int16_t  err_hist[LINE_D_CYCLES]; /* last errors, for d_err           */
    uint8_t  hist_i;                  /* next slot in err_hist            */
    uint8_t  seen_run;                /* cycles in a row with the line    */
    uint8_t  lost_count;              /* cycles in a row with no line     */
    uint8_t  junc_count;              /* cycles in a row both very black  */
    uint8_t  straight_count;          /* cycles in a row going straight   */
    uint8_t  rearm_count;             /* cycles in a row NOT both black   */
    uint8_t  junc_armed : 1;          /* ready to report a junction       */
    uint8_t  line_left  : 1;          /* side the line was last seen on   */
    uint8_t  calibrated : 1;
    uint8_t  seen       : 1;          /* line seen by middle OR right NOW */
    uint8_t  lost       : 1;          /* no line for LINE_LOST_MS         */
    uint8_t  black      : 2;          /* bit i = sensor i sees black      */
} line_t;

static line_t s_line = {
    .raw_min   = { LINE_ADC_WHITE_DEFAULT, LINE_ADC_WHITE_DEFAULT },
    .raw_max   = { LINE_ADC_BLACK_DEFAULT, LINE_ADC_BLACK_DEFAULT },
    .line_left  = 1U,  /* search left first, as before */
    .junc_armed = 1U,
};

/* Start a new calibration window: forget the min/max seen so far. */
static void line_cal_begin(line_t *p)
{
    for (uint32_t i = 0U; i < LINE_SENSORS; i++)
    {
        p->cal_min[i] = 4095U;
        p->cal_max[i] = 0U;
    }
}

/* Remember the whitest (lowest) and blackest (highest) readings. */
static void line_cal_feed(line_t *p, const uint16_t raw[LINE_SENSORS])
{
    for (uint32_t i = 0U; i < LINE_SENSORS; i++)
    {
        if (raw[i] < p->cal_min[i])
        {
            p->cal_min[i] = raw[i];
        }
        if (raw[i] > p->cal_max[i])
        {
            p->cal_max[i] = raw[i];
        }
    }
}

/* Black minus white seen by one sensor in this window (0 if none yet). */
static uint16_t line_cal_range(const line_t *p, uint32_t i)
{
    return (p->cal_max[i] > p->cal_min[i]) ? (uint16_t)(p->cal_max[i] - p->cal_min[i]) : 0U;
}

/* End of the window. Returns a bitmask of the sensors that FAILED
 * (0 = success). Only if BOTH sensors saw enough difference is the new
 * calibration used; otherwise the one in use is kept. */
static uint8_t line_cal_end(line_t *p)
{
    uint8_t failed = 0U;

    for (uint32_t i = 0U; i < LINE_SENSORS; i++)
    {
        if (line_cal_range(p, i) < LINE_MIN_CAL_RANGE)
        {
            failed |= (uint8_t)(1U << i);
        }
    }
    if (0U == failed)
    {
        for (uint32_t i = 0U; i < LINE_SENSORS; i++)
        {
            p->raw_min[i] = p->cal_min[i];
            p->raw_max[i] = p->cal_max[i];
        }
        p->calibrated = 1U;
    }
    return failed;
}

/* Raw ADC reading -> darkness 0 (white) .. 1000 (black). */
static uint16_t line_darkness(const line_t *p, uint32_t i, uint16_t raw)
{
    int32_t lo   = p->raw_min[i];
    int32_t span = (int32_t)p->raw_max[i] - lo;
    int32_t v;

    if (span <= 0)
    {
        return 0U;
    }
    v = (((int32_t)raw - lo) * 1000) / span;
    if (v < 0)
    {
        v = 0;
    }
    if (v > 1000)
    {
        v = 1000;
    }
#if !LINE_BLACK_IS_HIGH
    v = 1000 - v;
#endif
    return (uint16_t)v;
}

/* One step: raw readings -> darkness, black flags, seen, pos and error. */
static void line_update(line_t *p, const uint16_t raw[LINE_SENSORS])
{
    int32_t a;
    int32_t b;

    for (uint32_t i = 0U; i < LINE_SENSORS; i++)
    {
        uint8_t  bit;
        uint16_t limit;

        p->dark[i] = line_darkness(p, i, raw[i]);

        /* "Is it black?" with hysteresis: black above LINE_BLACK_ON, white
         * again only below LINE_BLACK_OFF, so it does not flicker. */
        bit   = (uint8_t)(1U << i);
        limit = (0U != (p->black & bit)) ? LINE_BLACK_OFF : LINE_BLACK_ON;
        if (p->dark[i] > limit)
        {
            p->black |= bit;
        }
        else
        {
            p->black &= (uint8_t)~bit;
        }
    }

    a = p->dark[S_MID];
    b = p->dark[S_RIGHT];
    p->seen = ((a >= (int32_t)LINE_PRESENT_MIN) || (b >= (int32_t)LINE_PRESENT_MIN)) ? 1U : 0U;

    if (0U != p->seen)
    {
        int32_t pos;
        int32_t err;

        /* pos rises steadily as the line moves right:
         * about -700 (line far left) .. LINE_CENTRE_POS (centred) .. +1000
         * (+1000 = only the right sensor, fully black). The same formula is
         * used when only the right sensor sees the line, so a line that is
         * only partly under it gives a GENTLE right turn, e.g. middle dark 200
         * + right dark 382 -> pos 162, not an instant full right (pos 1000).
         * a + b > 0 here, because at least one of them is >= LINE_PRESENT_MIN. */
        pos = ((1000 * b) / (a + b)) - (((1000 - a) * (1000 - b)) / 1000);
        p->pos = (int16_t)pos;

        /* Error relative to centred, scaled so each side reaches 1000. */
        if (pos >= LINE_CENTRE_POS)
        {
            err = ((pos - LINE_CENTRE_POS) * 1000) / (1000 - LINE_CENTRE_POS);
        }
        else
        {
            err = ((pos - LINE_CENTRE_POS) * 1000) / (1000 + LINE_CENTRE_POS);
        }
        if (err < -LINE_ERR_MAX)
        {
            err = -LINE_ERR_MAX;
        }
        if (err > LINE_ERR_MAX)
        {
            err = LINE_ERR_MAX;
        }
        p->error = (int16_t)err;

        /* Damping: how much the error changed over the last LINE_D_MS.
         * Only once the line has been seen for that long, so coming back
         * from "no line" (error +/-1000) does not give a huge kick. */
        {
            int16_t old = p->err_hist[p->hist_i];
            p->err_hist[p->hist_i] = (int16_t)err;
            p->hist_i = (uint8_t)((p->hist_i + 1U) % LINE_D_CYCLES);
            if (p->seen_run < LINE_D_CYCLES)
            {
                p->seen_run++;
                p->d_err = 0;
            }
            else
            {
                p->d_err = (int16_t)(err - old);
            }
        }

        /* Last-side memory: if the right sensor saw the line, it can only
         * vanish to the right; if only the middle saw it, it vanished to the
         * LEFT (the right sensor would have caught a move to the right). */
        if (b >= (int32_t)LINE_SIDE_SEEN)
        {
            p->line_left = 0U;
        }
        else if (a >= (int32_t)LINE_SIDE_SEEN)
        {
            p->line_left = 1U;
        }
        else
        {
            /* both faint: keep the side remembered last time */
        }

        p->lost_count = 0U;
        p->lost       = 0U;
    }
    else
    {
        /* No line right now. Only after LINE_LOST_MS in a row is it LOST
         * (one white reading is not enough); until then keep the last error. */
        p->seen_run = 0U;   /* damping starts again once the line is back */
        p->d_err    = 0;
        if (p->lost_count < LINE_LOST_CYCLES)
        {
            p->lost_count++;
        }
        if (p->lost_count >= LINE_LOST_CYCLES)
        {
            p->lost  = 1U;
            /* full steering towards the side it was last seen on */
            p->error = (0U != p->line_left) ? (int16_t)(-LINE_ERR_MAX) : (int16_t)LINE_ERR_MAX;
        }
    }
}

/* One step of junction detection, after line_update(). Returns true ONCE
 * per junction:
 *   both middle and right >= LINE_JUNC_DARK for LINE_JUNC_MS,
 *   and the car was going straight (|error| < LINE_JUNC_STRAIGHT_ERR) for
 *   LINE_JUNC_STRAIGHT_MS just before (on a bend the line slides across both
 *   sensors and must not count),
 *   and the last junction is over (not both black for LINE_JUNC_REARM_MS). */
static bool line_junction_step(line_t *p)
{
    bool both_black = (p->dark[S_MID] >= LINE_JUNC_DARK) && (p->dark[S_RIGHT] >= LINE_JUNC_DARK);
    bool found      = false;

    if (both_black)
    {
        /* straight_count is NOT updated here: on the cross line itself the
         * error is large, but what matters is how the car came in. */
        p->rearm_count = 0U;
        if (p->junc_count < LINE_JUNC_CYCLES)
        {
            p->junc_count++;
        }
        if ((p->junc_count >= LINE_JUNC_CYCLES) &&
            (0U != p->junc_armed) &&
            (p->straight_count >= LINE_JUNC_STRAIGHT_CYC))
        {
            p->junc_armed = 0U;   /* one event per junction */
            found         = true;
        }
    }
    else
    {
        p->junc_count = 0U;

        if (p->rearm_count < LINE_JUNC_REARM_CYCLES)
        {
            p->rearm_count++;
        }
        if (p->rearm_count >= LINE_JUNC_REARM_CYCLES)
        {
            p->junc_armed = 1U;
        }

        if ((0U != p->seen) &&
            (p->error > -LINE_JUNC_STRAIGHT_ERR) && (p->error < LINE_JUNC_STRAIGHT_ERR))
        {
            if (p->straight_count < LINE_JUNC_STRAIGHT_CYC)
            {
                p->straight_count++;
            }
        }
        else
        {
            p->straight_count = 0U;
        }
    }
    return found;
}

/* Error (-1000..+1000) -> the steering the driving code already expects:
 * -100 (hard left) .. +100 (hard right). Inside the dead-band it is exactly
 * 0, which the driving code reads as "drive straight".
 *   steer = (error x LINE_STEER_GAIN_X10 + d_err x LINE_STEER_KD_X10) / 100
 * e.g. error 1000, gain 4 -> 40. The d_err part is the "brake": when the
 * line is coming back (error shrinking) it steers less, so the car does not
 * overshoot; when the line is drifting away it steers a bit more. The
 * dead-band only applies to the error part. */
static int8_t line_error_to_steer(int16_t err, int16_t d_err)
{
    int32_t s = 0;

    if ((err <= -LINE_STEER_DEADBAND) || (err >= LINE_STEER_DEADBAND))
    {
        s = (int32_t)err * LINE_STEER_GAIN_X10;
    }
    s = (s + ((int32_t)d_err * LINE_STEER_KD_X10)) / 100;
    if (s > 100)
    {
        s = 100;
    }
    if (s < -100)
    {
        s = -100;
    }
    return (int8_t)s;
}

static char code39_lookup(uint16_t pattern)
{
    for (uint32_t i = 0U; i < (sizeof(k_code39) / sizeof(k_code39[0])); i++)
    {
        if (k_code39[i].pattern == pattern)
        {
            return k_code39[i].chr;
        }
    }
    return '\0';
}

/* Turn 9 element widths into a 9-bit wide/narrow pattern.
 * First try the threshold derived from the 141 mm / 47-module layout
 * (wide if > 2 modules, i.e. halfway between narrow=1 and wide=3).
 * If that does not give exactly 3 wide elements (e.g. the car sped up or
 * slowed down mid-barcode), fall back to "the 3 widest are wide", provided
 * they are clearly wider than the rest. Returns 0 if neither works. */
static uint16_t code39_pattern(const uint32_t e[9], uint32_t threshold)
{
    uint16_t pattern = 0U;
    uint8_t  wide    = 0U;

    for (uint8_t j = 0U; j < 9U; j++)
    {
        if (e[j] > threshold)
        {
            pattern |= (uint16_t)(1U << (8U - j));
            wide++;
        }
    }
    if (3U == wide)
    {
        return pattern;
    }

    /* Fallback: pick the three widest. */
    pattern = 0U;
    uint32_t min_wide = UINT32_MAX;
    for (uint8_t k = 0U; k < 3U; k++)
    {
        int8_t   best   = -1;
        uint32_t best_w = 0U;
        for (uint8_t j = 0U; j < 9U; j++)
        {
            if ((0U == (pattern & (1U << (8U - j)))) && (e[j] >= best_w))
            {
                best   = (int8_t)j;
                best_w = e[j];
            }
        }
        pattern |= (uint16_t)(1U << (8U - (uint8_t)best));
        if (best_w < min_wide)
        {
            min_wide = best_w;
        }
    }

    uint32_t max_narrow = 0U;
    for (uint8_t j = 0U; j < 9U; j++)
    {
        if ((0U == (pattern & (1U << (8U - j)))) && (e[j] > max_narrow))
        {
            max_narrow = e[j];
        }
    }
    /* Ideal ratio is 3:1; demand at least 1.5:1 so noise is rejected. */
    if ((uint64_t)min_wide * 2U < (uint64_t)max_narrow * 3U)
    {
        return 0U;
    }
    return pattern;
}

static char code39_decode_dir(const uint32_t *w, bool reversed)
{
    uint64_t total = 0U;
    for (uint8_t i = 0U; i < BC_ELEMENTS; i++)
    {
        total += w[i];
    }
    if (0U == total)
    {
        return '\0';
    }

    /* 141 mm / 47 modules -> one module = total / 47; threshold = 2 modules. */
    uint32_t threshold = (uint32_t)((2U * total) / BC_MODULES);
    char     chars[3];

    for (uint8_t c = 0U; c < 3U; c++)
    {
        uint32_t e[9];
        for (uint8_t j = 0U; j < 9U; j++)
        {
            uint8_t idx = (uint8_t)((c * 10U) + j);
            e[j] = reversed ? w[(BC_ELEMENTS - 1U) - idx] : w[idx];
        }
        chars[c] = code39_lookup(code39_pattern(e, threshold));
        if ('\0' == chars[c])
        {
            return '\0';
        }
    }

    /* Inter-character gaps (elements 9 and 19, same in both directions)
     * must be narrow. */
    if ((w[9] > threshold) || (w[19] > threshold))
    {
        return '\0';
    }
    if (('*' != chars[0]) || ('*' != chars[2]) || ('*' == chars[1]))
    {
        return '\0';
    }
    return chars[1];
}

char barcode_decode_code39(const uint32_t *widths, uint8_t count)
{
    if ((NULL == widths) || (BC_ELEMENTS != count))
    {
        return '\0';
    }

    char c = code39_decode_dir(widths, false);
    if ('\0' == c)
    {
        c = code39_decode_dir(widths, true);   /* crossed it the other way */
    }
    return c;
}

uint32_t line_pack_telemetry(bool bc_black, bool mid_black, bool edge_dark,
                             bool line_lost, barcode_cmd_t cmd,
                             uint8_t edge_count, uint16_t edge_adc)
{
    uint8_t flags = (uint8_t)((bc_black ? 0x01U : 0x00U) |
                              (mid_black ? 0x02U : 0x00U) |
                              (edge_dark ? 0x04U : 0x00U) |
                              (line_lost ? 0x08U : 0x00U));
    uint8_t adc_scaled = (uint8_t)((edge_adc > 4095U ? 4095U : edge_adc) >> 4U);

    return ((uint32_t)flags << 24U) |
           (((uint32_t)cmd & 0xFFU) << 16U) |
           ((uint32_t)edge_count << 8U) |
           (uint32_t)adc_scaled;
}

/* Called on every edge of the left (barcode) IR sensor, from barcode_gpio_irq(). */
void barcode_ir_isr_handler(void)
{
    uint32_t now_us = time_us_32();
    bool     black  = (gpio_get(IR_BARCODE_D0_PIN) == D0_BLACK_LEVEL);
    uint8_t  n      = g_bc_edge_count;

    g_r_edges++;

    if (0U == n)
    {
        /* Idle: the first white->black edge is the start bar. */
        if (black)
        {
            g_bc_edge_us[0] = now_us;
            g_bc_edge_count = 1U;
        }
        return;
    }

    if (n >= BC_EDGES)
    {
        return;   /* capture full; the task will decode and reset it */
    }

    if ((now_us - g_bc_edge_us[n - 1U]) < BC_GLITCH_US)
    {
        /* Two edges almost on top of each other: the previous one was noise. */
        g_bc_edge_count = (uint8_t)(n - 1U);
        return;
    }

    /* Edge n should start a bar when n is even and a space when n is odd. */
    bool expect_black = (0U == (n & 1U));
    if (black != expect_black)
    {
        return;
    }

    g_bc_edge_us[n] = now_us;
    g_bc_edge_count = (uint8_t)(n + 1U);
}

/* GP26 has its own "raw" interrupt handler, so it does not depend on any
 * other subsystem's GPIO callback. The SDK calls this for GP26 only; it
 * must acknowledge the event itself. */
static void barcode_gpio_irq(void)
{
    uint32_t events = gpio_get_irq_event_mask(IR_BARCODE_D0_PIN) &
                      (GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL);
    if (0U != events)
    {
        gpio_acknowledge_irq(IR_BARCODE_D0_PIN, events);
        barcode_ir_isr_handler();
    }
}

/* ---- encoder history: map a timestamp to encoder ticks ---------------- */

static void bc_hist_push(uint32_t t_us, int32_t ticks)
{
    uint32_t i = s_hist_n % BC_HIST_LEN;
    s_hist_us[i]    = t_us;
    s_hist_ticks[i] = ticks;
    s_hist_n++;
}

/* Encoder position at time t_us, x100 for sub-tick precision, by linear
 * interpolation between the two 20 ms samples around it. */
static bool bc_ticks_x100_at(uint32_t t_us, int64_t *out)
{
    uint32_t avail = (s_hist_n < BC_HIST_LEN) ? s_hist_n : BC_HIST_LEN;

    for (uint32_t k = 0U; (k + 1U) < avail; k++)
    {
        uint32_t newer = (s_hist_n - 1U - k) % BC_HIST_LEN;
        uint32_t older = (s_hist_n - 2U - k) % BC_HIST_LEN;

        if ((int32_t)(t_us - s_hist_us[older]) >= 0)
        {
            int64_t dt = (int64_t)(uint32_t)(s_hist_us[newer] - s_hist_us[older]);
            int64_t ft = (int64_t)(uint32_t)(t_us - s_hist_us[older]);
            if (ft > dt)
            {
                ft = dt;
            }
            int64_t t0 = (int64_t)s_hist_ticks[older] * 100;
            int64_t dk = ((int64_t)s_hist_ticks[newer] - s_hist_ticks[older]) * 100;
            *out = (dt > 0) ? (t0 + ((dk * ft) / dt)) : t0;
            return true;
        }
    }
    return false;
}

static uint32_t bc_x100_to_mm(int64_t ticks_x100)
{
    if (ticks_x100 < 0)
    {
        ticks_x100 = -ticks_x100;
    }
    /* mm = ticks * 10 / TICKS_PER_CM, and the input is ticks * 100 */
    return (uint32_t)(ticks_x100 / ((int64_t)TICKS_PER_CM * 10));
}

static void bc_reset_capture(void)
{
    taskENTER_CRITICAL();
    g_bc_edge_count = 0U;
    taskEXIT_CRITICAL();
}

/* Run every task cycle. Returns the decoded character once a full barcode
 * has been read, otherwise '\0'. */
static char bc_poll(uint32_t now_us, int32_t now_ticks)
{
    uint8_t n = g_bc_edge_count;
    if (0U == n)
    {
        return '\0';
    }

    int64_t  start_x100 = 0;
    int64_t  last_x100  = 0;
    bool     have_enc   = bc_ticks_x100_at(g_bc_edge_us[0], &start_x100) &&
                          bc_ticks_x100_at(g_bc_edge_us[n - 1U], &last_x100);
    uint32_t travelled_mm = have_enc ? bc_x100_to_mm(((int64_t)now_ticks * 100) - start_x100) : 0U;
    uint32_t run_mm       = have_enc ? bc_x100_to_mm(((int64_t)now_ticks * 100) - last_x100) : 0U;

    if (n < BC_EDGES)
    {
        /* Still collecting. Give up if this clearly is not a barcode. */
        if ((travelled_mm > BC_WINDOW_MM) ||
            (run_mm > BC_MAX_RUN_MM) ||
            ((now_us - g_bc_edge_us[n - 1U]) > BC_IDLE_TIMEOUT_US))
        {
            bc_reset_capture();
        }
        return '\0';
    }

    /* Full capture: copy it out and re-arm the ISR straight away. */
    uint32_t edges[BC_EDGES];
    taskENTER_CRITICAL();
    for (uint8_t i = 0U; i < BC_EDGES; i++)
    {
        edges[i] = g_bc_edge_us[i];
    }
    g_bc_edge_count = 0U;
    taskEXIT_CRITICAL();

    /* Element widths by distance travelled (encoders). If the encoders were
     * not moving (car pushed by hand, wheels off the ground with no
     * encoder, ...) use time instead; the decoder only needs ratios. */
    uint32_t widths[BC_ELEMENTS];
    int64_t  pos[BC_EDGES];
    bool     use_dist = true;

    for (uint8_t i = 0U; (i < BC_EDGES) && use_dist; i++)
    {
        use_dist = bc_ticks_x100_at(edges[i], &pos[i]);
    }

    uint32_t length_mm = use_dist ? bc_x100_to_mm(pos[BC_EDGES - 1U] - pos[0]) : 0U;
    if (length_mm < BC_MIN_ENCODER_MM)
    {
        use_dist = false;
    }

    for (uint8_t i = 0U; i < BC_ELEMENTS; i++)
    {
        if (use_dist)
        {
            int64_t d = pos[i + 1U] - pos[i];
            widths[i] = (uint32_t)((d < 0) ? -d : d);
        }
        else
        {
            widths[i] = edges[i + 1U] - edges[i];
        }
    }

    char c = barcode_decode_code39(widths, BC_ELEMENTS);

    if (use_dist)
    {
        uint32_t lo = (BC_LENGTH_MM * (100U - BC_LENGTH_TOL_PCT)) / 100U;
        uint32_t hi = (BC_LENGTH_MM * (100U + BC_LENGTH_TOL_PCT)) / 100U;
        printf("[BARCODE] read '%c' over %lu mm (expected %u mm)%s\n",
               (c != '\0') ? c : '?', (unsigned long)length_mm, BC_LENGTH_MM,
               ((length_mm < lo) || (length_mm > hi)) ? " - check TICKS_PER_CM" : "");
    }
    else
    {
        printf("[BARCODE] read '%c' (timed, encoders not moving)\n",
               (c != '\0') ? c : '?');
    }
    return c;
}

/* Average ADC_SAMPLE_COUNT readings of one ADC input. Task context only
 * (never from an interrupt). The input is selected before every read. */
static uint16_t ir_adc_read_average(uint32_t adc_input)
{
    uint32_t sum = 0U;
    adc_select_input(adc_input);
    for (uint32_t i = 0U; i < ADC_SAMPLE_COUNT; i++)
    {
        sum += adc_read();
    }
    return (uint16_t)(sum / ADC_SAMPLE_COUNT);
}

/* Read the middle and right analogue sensors into raw[S_MID], raw[S_RIGHT]. */
static void line_read_raw(uint16_t raw[LINE_SENSORS])
{
    raw[S_MID]   = ir_adc_read_average(IR_MIDDLE_ADC_INPUT);
    raw[S_RIGHT] = ir_adc_read_average(IR_EDGE_ADC_INPUT);
}

void line_barcode_setup(void)
{
    if (s_line_setup_done)
    {
        return;
    }
    s_line_setup_done = true;

    gpio_init(IR_BARCODE_D0_PIN);
    gpio_set_dir(IR_BARCODE_D0_PIN, GPIO_IN);
    gpio_disable_pulls(IR_BARCODE_D0_PIN);

    adc_init();
    adc_gpio_init(IR_MIDDLE_A0_PIN);
    adc_gpio_init(IR_EDGE_A0_PIN);

    gpio_add_raw_irq_handler(IR_BARCODE_D0_PIN, &barcode_gpio_irq);
    gpio_set_irq_enabled(IR_BARCODE_D0_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);
    irq_set_enabled(IO_IRQ_BANK0, true);
}

bool line_self_check(void)
{
    line_barcode_setup();

    uint16_t raw[LINE_SENSORS];
    bool     bc_black = (gpio_get(IR_BARCODE_D0_PIN) == D0_BLACK_LEVEL);

    line_read_raw(raw);
    g_last_edge_adc = raw[S_RIGHT];

    printf("  -> IR check: BC(GP26)=%s | MID(GP28 ADC2)=%u | EDGE(GP27 ADC1)=%u\n",
           bc_black ? "BLACK" : "WHITE",
           raw[S_MID],
           raw[S_RIGHT]);

    return ((raw[S_MID] <= 4095U) && (raw[S_RIGHT] <= 4095U));
}

/* ---- OUTPUTS ----------------------------------------------------------- */

bool line_detected(void)
{
    return !g_line_lost;
}

bool line_is_lost(void)
{
    return g_line_lost;
}

line_advice_t line_get_advice(void)
{
    return g_advice;
}

int8_t line_get_steer(void)
{
    return g_steer;
}

int16_t line_get_error(void)
{
    return g_error;
}

/* true once a start-up calibration has succeeded. A single bool written by
 * the line task only, so any task may read it without a lock. */
bool s3_line_ready(void)
{
    return g_line_ready;
}

/* Returns true once per junction, then false until the next one. */
bool line_take_junction(void)
{
    bool hit = false;

    taskENTER_CRITICAL();
    if (g_junction_pending)
    {
        hit                = true;
        g_junction_pending = false;
    }
    taskEXIT_CRITICAL();

    return hit;
}

uint16_t line_get_junction_count(void)
{
    return g_junction_count;
}

line_advice_t line_get_search_dir(void)
{
    return g_search_dir;
}

edge_zone_t line_get_edge_zone(void)
{
    return g_edge_zone;
}

uint16_t line_get_edge_adc(void)
{
    return g_last_edge_adc;
}

/* Returns a newly read barcode's command exactly once, then NONE until the
 * next barcode, so the caller never repeats the same turn. */
barcode_cmd_t line_take_barcode(void)
{
    barcode_cmd_t cmd = BARCODE_CMD_NONE;

    taskENTER_CRITICAL();
    if (g_barcode_pending)
    {
        cmd               = g_last_barcode_cmd;
        g_barcode_pending = false;
    }
    taskEXIT_CRITICAL();

    return cmd;
}

barcode_cmd_t line_get_last_barcode(void)
{
    return g_last_barcode_cmd;
}

char line_get_last_barcode_char(void)
{
    return g_last_barcode_chr;
}

/* ---- the task ---------------------------------------------------------- */

/* One 5 ms step of the start-up calibration. *p_start_us is when the
 * current window started (real time, from time_us_32), *p_secs_shown the
 * last countdown second printed. Sets g_line_ready on success; on failure
 * prints why and starts a new window. */
static void line_cal_step(const uint16_t raw[LINE_SENSORS], uint32_t now_us,
                          uint32_t *p_start_us, uint32_t *p_secs_shown)
{
    uint32_t elapsed_ms = (now_us - *p_start_us) / 1000U;

    line_cal_feed(&s_line, raw);

    if (elapsed_ms < LINE_CAL_MS)
    {
        uint32_t secs_left = ((LINE_CAL_MS - elapsed_ms) + 999U) / 1000U;
        if (secs_left != *p_secs_shown)
        {
            *p_secs_shown = secs_left;
            printf("[LINE] CALIBRATING: sweep the MIDDLE and RIGHT sensors over black AND white... %lu s left\n",
                   (unsigned long)secs_left);
        }
        return;
    }

    uint8_t failed = line_cal_end(&s_line);
    if (0U == failed)
    {
        printf("[LINE] CALIBRATION OK  middle %u..%u  right %u..%u\n",
               s_line.raw_min[S_MID], s_line.raw_max[S_MID],
               s_line.raw_min[S_RIGHT], s_line.raw_max[S_RIGHT]);
        printf("[LINE] Place the car centred on the line; 'pos' is printed for tuning LINE_CENTRE_POS\n");
        g_line_ready = true;
        return;
    }

    for (uint32_t i = 0U; i < LINE_SENSORS; i++)
    {
        if (0U != (failed & (1U << i)))
        {
            printf("[LINE] CALIBRATION FAILED: %s sensor range %u < %u, sweeping again\n",
                   k_line_name[i], line_cal_range(&s_line, i), LINE_MIN_CAL_RANGE);
        }
    }
    line_cal_begin(&s_line);
    *p_start_us   = now_us;
    *p_secs_shown = 0U;
}

void vLineBarcodeTask(void *p_params)
{
    (void)p_params;

    line_barcode_setup();

    TickType_t last_wake_time = xTaskGetTickCount();
    uint32_t   cal_start_us   = time_us_32();
    uint32_t   cal_secs_shown = 0U;
    uint32_t   log_ms         = 0U;
    uint32_t   bc_cycle       = 0U;   /* counts line cycles up to the next barcode step */

    line_cal_begin(&s_line);

    for (;;)
    {
        /* 1. Read the line sensors (every LINE_PERIOD_MS = 5 ms). */
        uint32_t now_us = time_us_32();
        uint16_t raw[LINE_SENSORS];
        line_read_raw(raw);

        /* 2. Line. Calibrate first: while calibrating, the line outputs are
         *    left alone (steer 0, no line changes reported) and the car must
         *    not drive. Afterwards, work out the advice every cycle. */
        if (!g_line_ready)
        {
            line_cal_step(raw, now_us, &cal_start_us, &cal_secs_shown);
        }
        else
        {
            line_update(&s_line, raw);

            /* Junction: report it once (the driving code takes it with
             * line_take_junction()). Steering is not changed here. */
            if (line_junction_step(&s_line))
            {
                taskENTER_CRITICAL();
                g_junction_count++;
                g_junction_pending = true;
                taskEXIT_CRITICAL();
                printf("[LINE] JUNCTION #%u | mid dark %u right dark %u | barcode sensor %s\n",
                       g_junction_count, s_line.dark[S_MID], s_line.dark[S_RIGHT],
                       (gpio_get(IR_BARCODE_D0_PIN) == D0_BLACK_LEVEL) ? "BLACK (cross line on the left too)"
                                                                       : "white (no line on the left)");
            }

            /* lost = no line for LINE_LOST_MS (seen = middle OR right dark
             * enough, the same rule as the maths) */
            bool          line_lost = (0U != s_line.lost);
            int8_t        steer     = line_lost ? ((0U != s_line.line_left) ? (int8_t)-100 : (int8_t)100)
                                                : line_error_to_steer(s_line.error, s_line.d_err);
            line_advice_t advice;
            edge_zone_t   zone;

            if (line_lost)
            {
                advice = LINE_LOST;
            }
            else if (steer > 0)
            {
                advice = LINE_STEER_RIGHT;
            }
            else if (steer < 0)
            {
                advice = LINE_STEER_LEFT;
            }
            else
            {
                advice = LINE_GO_STRAIGHT;
            }

            if (steer > 0)
            {
                zone = EDGE_ZONE_BLACK;
            }
            else if (steer < 0)
            {
                zone = EDGE_ZONE_WHITE;
            }
            else
            {
                zone = EDGE_ZONE_EDGE;
            }

            if (!line_lost)
            {
                /* line was last seen this way */
                g_search_dir = (0U != s_line.line_left) ? LINE_STEER_LEFT : LINE_STEER_RIGHT;
            }

            g_error     = s_line.error;
            g_edge_zone = zone;
            g_steer     = steer;
            g_line_lost = line_lost;
            g_advice    = advice;

            /* Tuning print every LINE_LOG_MS: hold the car centred on the
             * line and copy 'pos' into LINE_CENTRE_POS. */
            log_ms += LINE_PERIOD_MS;
            if (log_ms >= LINE_LOG_MS)
            {
                log_ms = 0U;
                if (line_lost)
                {
                    printf("[LINE] NO LINE -> search %s | err=%d | mid %u (dark %u) right %u (dark %u)\n",
                           (0U != s_line.line_left) ? "LEFT" : "RIGHT", s_line.error,
                           raw[S_MID], s_line.dark[S_MID], raw[S_RIGHT], s_line.dark[S_RIGHT]);
                }
                else
                {
                    printf("[LINE] pos=%d err=%d d=%d steer=%d | mid %u (dark %u) right %u (dark %u)\n",
                           s_line.pos, s_line.error, s_line.d_err, steer,
                           raw[S_MID], s_line.dark[S_MID], raw[S_RIGHT], s_line.dark[S_RIGHT]);
                }
            }
        }

        g_last_edge_adc = raw[S_RIGHT];

        /* 3. Barcode + telemetry: every BC_PERIOD_MS (20 ms), exactly as
         *    before, so the barcode's wheel-distance history still covers
         *    5 s and the telemetry queue is not flooded. */
        bc_cycle++;
        if (bc_cycle >= LINE_CYCLES_PER_BC)
        {
            bc_cycle = 0U;

            /* Log time + wheel position (for barcode distance). */
            int32_t now_ticks = motor_get_average_ticks();
            bc_hist_push(now_us, now_ticks);
            bool    bc_black  = (gpio_get(IR_BARCODE_D0_PIN) == D0_BLACK_LEVEL);

            /* Has a full barcode just been read? */
            char bc_char = bc_poll(now_us, now_ticks);
            if ('\0' != bc_char)
            {
                barcode_cmd_t bc_cmd = barcode_char_to_cmd(bc_char);
                taskENTER_CRITICAL();
                g_last_barcode_chr = bc_char;
                g_last_barcode_cmd = bc_cmd;
                g_barcode_pending  = (BARCODE_CMD_NONE != bc_cmd);
                taskEXIT_CRITICAL();
            }

            uint32_t telem = line_pack_telemetry(bc_black,
                                                 (0U != (s_line.black & (1U << S_MID))),
                                                 (0U != (s_line.black & (1U << S_RIGHT))),
                                                 g_line_lost, g_last_barcode_cmd,
                                                 (uint8_t)(g_r_edges & 0xFFU), raw[S_RIGHT]);
            (void)mqtt_enqueue_telemetry(TELEMETRY_ID_LINE_BARCODE, telem);
        }

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(LINE_PERIOD_MS));
    }
}
