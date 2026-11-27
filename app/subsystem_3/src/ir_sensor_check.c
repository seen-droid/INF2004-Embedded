/* ir_sensor_check.c - Buddy 3 sensor check. DOES NOT DRIVE THE MOTORS.
 *
 * Prints the three IR sensors 5 times a second:
 *   BC   = left sensor, digital (GP26), reads barcodes -> BLACK / white,
 *          plus how many black<->white changes it has seen (counted by
 *          interrupt, so fast changes while sliding a barcode are counted)
 *   MID  = middle sensor, digital (GP28), "on the line?" -> BLACK / white
 *   EDGE = right sensor, analogue (GP27), sits on the line's right edge
 *          -> 0..4095 (bigger = darker), a bar graph, the lowest/highest
 *          value seen so far, the ZONE (white side / on edge / black side)
 *          and the steering advice line_get_steer() would report (same
 *          rules as line_barcode.c, including the ramp-up)
 *
 * How to use:
 *   1. Flash ir_sensor_check.uf2, open the Serial Monitor.
 *   2. MID and BC: hold over white, then black; they should flip.
 *      If not, turn the little screw (potentiometer) on that sensor board.
 *   3. EDGE: hold the right sensor on plain white, half on the edge, and
 *      fully on the line. The zone should read WHITE / EDGE / BLACK. The
 *      boundaries are EDGE_WHITE_MAX_ADC and EDGE_ON_EDGE_MAX_ADC (below
 *      and in line_barcode.h). Hold it on one side and watch steer grow.
 *   4. Slide a barcode under the left sensor: BC changes should go up by
 *      30 for one full barcode (29 bars and gaps).
 */
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/gpio.h"

/* Same pins and settings as line_barcode.h / motor_pid_driver.h */
#define IR_BARCODE_D0_PIN   (26U)   /* left, digital    */
#define IR_MIDDLE_D0_PIN    (28U)   /* middle, digital  */
#define IR_EDGE_A0_PIN      (27U)   /* right, analogue  */
#define IR_EDGE_ADC_INPUT   (1U)    /* GP27 = ADC1      */
#define D0_BLACK_LEVEL      (1U)
#define EDGE_WHITE_MAX_ADC   (185)  /* white 150-180, half 190-230 */
#define EDGE_ON_EDGE_MAX_ADC (400)  /* black 2500-3000             */
#define STEER_START_PCT      (30)
#define STEER_STEP_PCT       (5)    /* per 20 ms in the real code   */

static volatile uint32_t g_bc_changes = 0U;

static void bc_edge_irq(uint gpio, uint32_t events)
{
    (void)gpio;
    (void)events;
    g_bc_changes++;
}

int main(void)
{
    stdio_init_all();
    sleep_ms(2000U);   /* time to open the Serial Monitor */

    gpio_init(IR_MIDDLE_D0_PIN);
    gpio_set_dir(IR_MIDDLE_D0_PIN, GPIO_IN);
    gpio_disable_pulls(IR_MIDDLE_D0_PIN);

    gpio_init(IR_BARCODE_D0_PIN);
    gpio_set_dir(IR_BARCODE_D0_PIN, GPIO_IN);
    gpio_disable_pulls(IR_BARCODE_D0_PIN);
    gpio_set_irq_enabled_with_callback(IR_BARCODE_D0_PIN,
                                       GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL,
                                       true, &bc_edge_irq);

    adc_init();
    adc_gpio_init(IR_EDGE_A0_PIN);
    adc_select_input(IR_EDGE_ADC_INPUT);

    printf("\n=== IR SENSOR CHECK (motors off) ===\n");
    printf("EDGE zones: WHITE below %d, EDGE %d..%d, BLACK above %d\n\n",
           EDGE_WHITE_MAX_ADC, EDGE_WHITE_MAX_ADC, EDGE_ON_EDGE_MAX_ADC, EDGE_ON_EDGE_MAX_ADC);

    uint16_t e_min = 4095U;
    uint16_t e_max = 0U;
    int32_t  steer = 0;

    for (;;)
    {
        /* Edge sensor: average 8 readings, like the real code does. */
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < 8U; i++)
        {
            sum += adc_read();
        }
        uint16_t e = (uint16_t)(sum / 8U);
        if (e < e_min) { e_min = e; }
        if (e > e_max) { e_max = e; }

        /* Same rules as line_edge_zone() and line_steer_next(). This loop
         * runs every 200 ms, so the ramp is applied 10x per loop to match
         * the real code's 20 ms steps. */
        int32_t zone = (e < EDGE_WHITE_MAX_ADC) ? -1 : ((e > EDGE_ON_EDGE_MAX_ADC) ? 1 : 0);
        for (uint32_t k = 0U; k < 10U; k++)
        {
            if (0 == zone)
            {
                steer = 0;
            }
            else if (1 == zone)
            {
                steer = (steer > 0) ? steer + STEER_STEP_PCT : STEER_START_PCT;
                if (steer > 100) { steer = 100; }
            }
            else
            {
                steer = (steer < 0) ? steer - STEER_STEP_PCT : -STEER_START_PCT;
                if (steer < -100) { steer = -100; }
            }
        }

        bool mid_black = (gpio_get(IR_MIDDLE_D0_PIN) == D0_BLACK_LEVEL);
        bool bc_black  = (gpio_get(IR_BARCODE_D0_PIN) == D0_BLACK_LEVEL);

        /* 20-character bar graph of the edge reading. */
        char bar[21];
        uint32_t filled = ((uint32_t)e * 20U) / 4096U;
        for (uint32_t i = 0U; i < 20U; i++)
        {
            bar[i] = (i < filled) ? '#' : '.';
        }
        bar[20] = '\0';

        printf("BC:%-5s changes %4lu | MID:%-5s | EDGE:%4u [%s] min %4u max %4u zone %-5s steer %+4ld %s\n",
               bc_black ? "BLACK" : "white", (unsigned long)g_bc_changes,
               mid_black ? "BLACK" : "white",
               e, bar, e_min, e_max,
               (zone < 0) ? "WHITE" : ((zone > 0) ? "BLACK" : "EDGE"), (long)steer,
               (steer > 0) ? "(right)" : ((steer < 0) ? "(left)" : "(straight)"));

        sleep_ms(200U);
    }
}
