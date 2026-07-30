/**
 ******************************************************************************
 * @file    joystick.c
 * @brief   Joystick conditioning: filter -> calibrate -> deadband -> normalize.
 *
 * SIGNAL CHAIN (per axis, every 10 ms)
 * ------------------------------------
 * 1. MOVING AVERAGE (N=8): suppresses ADC noise/jitter without the lag of a
 *    heavy IIR filter. Implemented as a running sum over a ring of samples.
 * 2. OFFSET CALIBRATION: at boot we measure each stick's resting value and
 *    store it as 'center'. A perfect stick centers at 2048, but real modules
 *    sit anywhere from ~1900..2200; subtracting the measured center removes
 *    that DC offset so a centered stick outputs exactly 0.
 * 3. DEADBAND: within +/-DEADBAND counts of center we force 0, so a slightly
 *    off or drifting stick doesn't creep the thrusters.
 * 4. NORMALIZE: linearly scale the live (span - deadband) region to the full
 *    +/-1000 output, then saturate. The deadband is subtracted from the span so
 *    the very first count past the deadband already maps to a small non-zero
 *    output (no dead-zone-induced discontinuity).
 * 5. INVERT: optional per-axis sign flip so "push forward = +surge" regardless
 *    of how the module is physically oriented. Flip these after the bench test.
 *
 * BUTTON LOGIC
 * ------------
 * ARM (left)  : rising edge toggles the 'armed' latch.
 * ESTOP(right): rising edge latches 'estop' and force-disarms. Once latched it
 *               stays until ARM is pressed again (which clears estop and arms).
 ******************************************************************************
 */
#include "joystick.h"
#include "adc.h"
#include "gpio.h"

/* ---- Tuning constants (safe to change; wiring stays the same) ---- */
#define FILTER_LEN     8U        /* moving-average window (power of two)     */
#define DEADBAND       60        /* counts around center treated as zero     */
#define ADC_CENTER_DEF 2048      /* fallback center if calibration skipped   */
#define CAL_SAMPLES    64U       /* samples averaged to find each center     */

/* Per-axis invert flags: set to 1 to reverse a direction after bench testing.
 * Order matches the enum below. */
#define INV_LEFT_VRX   0         /* Roll  */
#define INV_LEFT_VRY   0         /* Heave */
#define INV_RIGHT_VRX  0         /* Yaw   */
#define INV_RIGHT_VRY  0         /* Surge */

enum { AX_LVRX = 0, AX_LVRY, AX_RVRX, AX_RVRY, AX_COUNT };

static const uint8_t s_channel[AX_COUNT] = {
    ADC_CH_LEFT_VRX, ADC_CH_LEFT_VRY, ADC_CH_RIGHT_VRX, ADC_CH_RIGHT_VRY
};
static const uint8_t s_invert[AX_COUNT] = {
    INV_LEFT_VRX, INV_LEFT_VRY, INV_RIGHT_VRX, INV_RIGHT_VRY
};

/* Moving-average state per axis. */
static uint16_t s_ring[AX_COUNT][FILTER_LEN];
static uint32_t s_sum[AX_COUNT];
static uint8_t  s_ring_idx[AX_COUNT];
static uint16_t s_center[AX_COUNT];
static uint16_t s_filtered[AX_COUNT];   /* latest moving-average, for diag */

/* Button edge/latch state. */
static uint8_t  s_arm_prev = 0, s_estop_prev = 0;

static control_command_t s_cmd;

/* Push a new raw sample and return the current moving average for an axis. */
static uint16_t filter_step(uint8_t ax, uint16_t raw)
{
    s_sum[ax] -= s_ring[ax][s_ring_idx[ax]];
    s_ring[ax][s_ring_idx[ax]] = raw;
    s_sum[ax] += raw;
    s_ring_idx[ax] = (uint8_t)((s_ring_idx[ax] + 1U) % FILTER_LEN);
    return (uint16_t)(s_sum[ax] / FILTER_LEN);
}

/* Map a filtered value to -1000..+1000 using calibrated center + deadband. */
static int16_t normalize(uint8_t ax, uint16_t filtered)
{
    int32_t delta = (int32_t)filtered - (int32_t)s_center[ax];

    if (delta > -DEADBAND && delta < DEADBAND) {
        return 0;                            /* inside deadband */
    }

    /* Remove the deadband so output is continuous from the deadband edge. */
    if (delta > 0) delta -= DEADBAND; else delta += DEADBAND;

    /* Usable half-span on either side of center (worst case ~2048-deadband). */
    const int32_t span = 2048 - DEADBAND;
    int32_t out = (delta * CMD_MAX) / span;

    if (out > CMD_MAX) out = CMD_MAX;
    if (out < CMD_MIN) out = CMD_MIN;

    if (s_invert[ax]) out = -out;
    return (int16_t)out;
}

void joystick_init(void)
{
    /* Measure each stick's resting center by averaging several samples. */
    for (uint8_t ax = 0; ax < AX_COUNT; ax++) {
        uint32_t acc = 0;
        for (uint16_t i = 0; i < CAL_SAMPLES; i++) {
            acc += adc_read(s_channel[ax]);
        }
        s_center[ax] = (uint16_t)(acc / CAL_SAMPLES);

        /* Pre-fill the moving-average ring with the center value. */
        for (uint8_t k = 0; k < FILTER_LEN; k++) {
            s_ring[ax][k] = s_center[ax];
        }
        s_sum[ax] = (uint32_t)s_center[ax] * FILTER_LEN;
        s_ring_idx[ax] = 0;
    }

    s_cmd.surge = s_cmd.sway = s_cmd.heave = 0;
    s_cmd.roll  = s_cmd.pitch = s_cmd.yaw  = 0;
    s_cmd.armed = 0;
    s_cmd.estop = 0;
    s_arm_prev  = 0;
    s_estop_prev = 0;
}

void joystick_update(void)
{
    int16_t axval[AX_COUNT];

    for (uint8_t ax = 0; ax < AX_COUNT; ax++) {
        uint16_t raw = adc_read(s_channel[ax]);
        uint16_t flt = filter_step(ax, raw);
        s_filtered[ax] = flt;
        axval[ax] = normalize(ax, flt);
    }

    /* Axis -> DOF mapping.
     * NOTE: Surge and Roll are intentionally SWAPPED from the control-spec
     * default. The Right VRy pot (PB0) is faulty - it rests at the top ADC rail
     * so it has no positive range and only weak negative travel. Surge is a
     * primary DOF, so it is moved to the HEALTHY Left VRx axis (full +/-).
     * Roll is the least-used DOF, so it inherits the weak PB0 axis. */
    s_cmd.surge = axval[AX_LVRX];   /* Left  VRx (PA0) - healthy, full range   */
    s_cmd.heave = axval[AX_LVRY];   /* Left  VRy (PA1)                         */
    s_cmd.yaw   = axval[AX_RVRX];   /* Right VRx (PA4)                         */
    s_cmd.roll  = axval[AX_RVRY];   /* Right VRy (PB0) - faulty, negative only */
    s_cmd.sway  = 0;                /* reserved  */
    s_cmd.pitch = 0;                /* reserved  */

    /* Buttons: debounce then edge-detect. */
    gpio_buttons_update();
    uint8_t arm_now   = gpio_button_arm();
    uint8_t estop_now = gpio_button_estop();

    if (estop_now && !s_estop_prev) {        /* rising edge: latch E-STOP */
        s_cmd.estop = 1;
        s_cmd.armed = 0;
    }
    if (arm_now && !s_arm_prev) {            /* rising edge: toggle ARM   */
        s_cmd.estop = 0;                     /* pressing ARM clears E-STOP */
        s_cmd.armed = (uint8_t)(!s_cmd.armed);
    }
    s_arm_prev   = arm_now;
    s_estop_prev = estop_now;

    /* Reflect state on the LEDs. */
    gpio_led_set(LED_ARMED, s_cmd.armed);
    gpio_led_set(LED_FAULT, s_cmd.estop);
}

control_command_t joystick_get_command(void)
{
    return s_cmd;
}

void joystick_get_diag(joystick_diag_t *d)
{
    /* Report in DOF order: Surge, Heave, Roll, Yaw. */
    d->raw[0] = s_filtered[AX_RVRY];  d->center[0] = s_center[AX_RVRY];  /* Surge */
    d->raw[1] = s_filtered[AX_LVRY];  d->center[1] = s_center[AX_LVRY];  /* Heave */
    d->raw[2] = s_filtered[AX_LVRX];  d->center[2] = s_center[AX_LVRX];  /* Roll  */
    d->raw[3] = s_filtered[AX_RVRX];  d->center[3] = s_center[AX_RVRX];  /* Yaw   */
}
