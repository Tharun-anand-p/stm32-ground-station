/**
 ******************************************************************************
 * @file    joystick.h
 * @brief   Joystick signal conditioning and control-command generation.
 *
 * PURPOSE        : turn four raw ADC axes + two buttons into a clean 6-DOF
 *                  command in engineering units (-1000..+1000 per axis).
 * EXECUTION FREQ : joystick_update() called at 100 Hz.
 * DATA FLOW      : adc_read -> moving average -> offset(center) -> deadband ->
 *                  normalize/scale -> optional invert -> control_command_t.
 * INTERRUPTS     : none.
 *
 * AXIS MAPPING (Surge<->Roll SWAPPED: Right VRy/PB0 pot is faulty)
 * ---------------------------------------------------------------
 *   Left  VRx (PA0) -> Surge (healthy, full +/-)   Left  VRy (PA1) -> Heave
 *   Right VRx (PA4) -> Yaw                         Right VRy (PB0) -> Roll (weak)
 *   Left  button    -> ARM (toggle)   Right button -> E-STOP (latch)
 *
 * The 6-DOF struct always carries all six axes so the AUV mixer stays a full
 * 8x6 problem; Sway and Pitch are simply held at 0 in this manual controller.
 ******************************************************************************
 */
#ifndef JOYSTICK_H
#define JOYSTICK_H

#include <stdint.h>

/* Normalized command range. */
#define CMD_MAX   1000
#define CMD_MIN  (-1000)

typedef struct {
    int16_t surge;    /* +forward  / -reverse  (Right VRy) */
    int16_t sway;     /* reserved, always 0 in manual mode */
    int16_t heave;    /* +up       / -down     (Left  VRy) */
    int16_t roll;     /* +right    / -left     (Left  VRx) */
    int16_t pitch;    /* reserved, always 0 in manual mode */
    int16_t yaw;      /* +right    / -left     (Right VRx) */
    uint8_t armed;    /* 1 = motors armed (toggled by Left button)  */
    uint8_t estop;    /* 1 = emergency stop latched (Right button)  */
} control_command_t;

/**
 * @brief Sample the joystick centers and clear filters. Call after adc_init(),
 *        with the sticks physically centered.
 */
void joystick_init(void);

/** @brief Read axes + buttons, run the full conditioning chain. Call @100 Hz. */
void joystick_update(void);

/** @brief Latest conditioned command (copy). */
control_command_t joystick_get_command(void);

/* Diagnostic snapshot. Ordered by PHYSICAL stick axis, not by DOF, so the
 * numbers line up with the wiring when probing a fault:
 *   [0] = Right VRy (PB0)   [1] = Left VRy (PA1)
 *   [2] = Left  VRx (PA0)   [3] = Right VRx (PA4)
 *
 * center_railed / stuck are the input-plausibility flags (see joystick.c):
 *   center_railed : the boot calibration captured a centre at an ADC rail, so
 *                   that pot was already dead or displaced at power-up.
 *   stuck         : the axis has sat pinned at a rail, far from its own
 *                   captured centre, for several seconds - the signature of a
 *                   wire that came loose AFTER a good calibration. This is the
 *                   one that matters: a boot-only check cannot see it.
 * Both are advisory. They report, they never silently alter the command - the
 * AUV's arm-centering gate is the layer that actually withholds thrust. */
typedef struct {
    uint16_t raw[4];           /* latest moving-average value, 0..4095 */
    uint16_t center[4];        /* calibration center captured at boot  */
    uint8_t  center_railed[4]; /* 1 = implausible centre at calibration */
    uint8_t  stuck[4];         /* 1 = pinned at a rail, away from centre */
} joystick_diag_t;

/** @brief Human-readable name of a diagnostic axis index (0..3). */
const char *joystick_axis_name(uint8_t idx);

void joystick_get_diag(joystick_diag_t *d);

#endif /* JOYSTICK_H */
