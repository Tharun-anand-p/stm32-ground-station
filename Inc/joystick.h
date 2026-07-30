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

/* Diagnostic snapshot: filtered raw ADC counts and captured centers, ordered
 * [0]=Surge [1]=Heave [2]=Roll [3]=Yaw. Used only for bench debugging. */
typedef struct {
    uint16_t raw[4];      /* latest moving-average value, 0..4095 */
    uint16_t center[4];   /* calibration center captured at boot  */
} joystick_diag_t;

void joystick_get_diag(joystick_diag_t *d);

#endif /* JOYSTICK_H */
