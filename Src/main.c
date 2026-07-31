/**
 ******************************************************************************
 * @file    main.c
 * @brief   Ground Station firmware - manual controller for an 8-thruster AUV.
 *
 * ROLE
 * ----
 * Reads two analog joysticks + two buttons, conditions them into a 6-DOF
 * command, and streams a CRC-protected 16-byte binary packet to the AUV over
 * USART1 at 50 Hz. A human-readable copy is printed to the ST-LINK VCP
 * (USART2) so the operator can verify the link on a serial monitor.
 *
 * SCHEDULER (cooperative, driven by the 1 kHz SysTick millis() timebase)
 * ----------------------------------------------------------------------
 *   100 Hz : joystick_update()      - ADC sample, filter, normalize, buttons
 *    50 Hz : send_control_packet()  - build + transmit the binary frame
 *    10 Hz : debug_print()          - decoded values to the VCP
 *     2 Hz : heartbeat LED toggle   - shows the loop is alive
 *
 * There is no blocking call in the loop, so the design is watchdog-friendly:
 * an IWDG refresh could be added at the top of the for(;;) without changing
 * timing. All motor/allocation logic lives on the AUV, not here.
 *
 * BOOT ORDER matters: clock -> systick -> gpio/adc/uart -> joystick calibrate.
 * Keep the sticks centered at power-up so calibration captures true centers.
 ******************************************************************************
 */
#include <stdint.h>
#include "clock.h"
#include "systick.h"
#include "gpio.h"
#include "adc.h"
#include "uart.h"
#include "joystick.h"
#include "packet.h"

static void send_control_packet(void)
{
    control_command_t cmd = joystick_get_command();
    uint8_t frame[PKT_SIZE];
    packet_build(&cmd, frame);
    uart1_write(frame, PKT_SIZE);
}

static void debug_print(void)
{
    control_command_t c = joystick_get_command();
    joystick_diag_t   d;
    joystick_get_diag(&d);

    /* ALL four raw ADC channels, labelled by PHYSICAL stick position so we can
     * map "which stick motion drives which channel" with zero ambiguity:
     *   LX = Left  stick horizontal (PA0/IN0)   LY = Left  stick vertical (PA1/IN1)
     *   RX = Right stick horizontal (PA4/IN4)   RY = Right stick vertical (PB0/IN8)
     * diag order is [0]=Surge(RY) [1]=Heave(LY) [2]=Roll(LX) [3]=Yaw(RX). */
    uart2_print("raw LX:"); uart2_print_int(d.raw[2]);
    uart2_print(" LY:");    uart2_print_int(d.raw[1]);
    uart2_print(" RX:");    uart2_print_int(d.raw[3]);
    uart2_print(" RY:");    uart2_print_int(d.raw[0]);

    /* Conditioned DOF command. */
    uart2_print("  | SURGE:"); uart2_print_int(c.surge);
    uart2_print(" HEAVE:");    uart2_print_int(c.heave);
    uart2_print(" ROLL:");     uart2_print_int(c.roll);
    uart2_print(" YAW:");      uart2_print_int(c.yaw);
    uart2_print(" | ARM:");    uart2_print_int(c.armed);
    uart2_print(" ES:");       uart2_print_int(c.estop);

    /* Name any axis that has been pinned at a rail, far from its own centre,
     * for several seconds - i.e. a wire that came loose after calibration. The
     * command itself is left untouched; this only makes the fault visible. */
    for (uint8_t i = 0; i < 4; i++) {
        if (d.stuck[i]) {
            uart2_print("  ** STUCK:");
            uart2_print(joystick_axis_name(i));
        }
    }
    uart2_print("\r\n");
}

/* One-shot calibration report. Printed once at boot so a bad centre is obvious
 * immediately, instead of silently becoming a permanent full-scale command. */
static uint8_t report_calibration(void)
{
    joystick_diag_t d;
    uint8_t bad = 0;

    joystick_get_diag(&d);
    uart2_print("[GS] Stick calibration (expect ~2048 on a healthy centred pot):\r\n");
    for (uint8_t i = 0; i < 4; i++) {
        uart2_print("      ");
        uart2_print(joystick_axis_name(i));
        uart2_print(" centre=");
        uart2_print_int((int32_t)d.center[i]);
        if (d.center_railed[i]) {
            uart2_print("   <-- RAILED: pot dead or hard over at power-up");
            bad = 1;
        }
        uart2_print("\r\n");
    }
    return bad;
}

int main(void)
{
    /* ---- Bring-up ---- */
    clock_init();          /* 84 MHz from HSI + PLL          */
    systick_init();        /* 1 kHz millisecond timebase     */
    gpio_init();           /* buttons + status LEDs          */
    adc_init();            /* ADC1, four joystick channels   */
    uart1_init();          /* binary link to the AUV         */
    uart2_init();          /* debug console over ST-LINK VCP */
    joystick_init();       /* capture stick centers (keep them centered!) */

    uart2_print("\r\n[GS] Ground Station online. Link @115200, 50 Hz.\r\n");
    if (report_calibration()) {
        /* Fault LED on: at least one axis calibrated against a rail, so its
         * zero point is meaningless. Re-seat the wiring and power-cycle with
         * the sticks untouched. */
        gpio_led_set(LED_FAULT, 1);
        uart2_print("[GS] WARNING: recalibrate with sticks centred before arming.\r\n");
    }
    gpio_led_set(LED_HEARTBEAT, 1);

    /* ---- Scheduler timestamps ---- */
    uint32_t t_joy = 0, t_tx = 0, t_dbg = 0, t_hb = 0;

    for (;;) {
        uint32_t now = millis();

        if ((now - t_joy) >= 10U) {          /* 100 Hz */
            t_joy = now;
            joystick_update();
        }
        if ((now - t_tx) >= 20U) {           /* 50 Hz */
            t_tx = now;
            send_control_packet();
        }
        if ((now - t_dbg) >= 100U) {         /* 10 Hz */
            t_dbg = now;
            debug_print();
        }
        if ((now - t_hb) >= 500U) {          /* ~1 Hz blink */
            t_hb = now;
            gpio_led_toggle(LED_HEARTBEAT);
        }
    }
}
