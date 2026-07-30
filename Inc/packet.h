/**
 ******************************************************************************
 * @file    packet.h
 * @brief   Binary control protocol (Ground Station -> AUV).
 *
 * PURPOSE  : serialize a control_command_t into a robust, self-describing,
 *            CRC-protected 16-byte frame that the AUV can resynchronize to and
 *            validate. Same header is shared by the AUV firmware for parsing.
 *
 * WIRE FORMAT (16 bytes, little-endian payload, sent at 50 Hz)
 * ------------------------------------------------------------
 *   [0]  HEADER0   0xAA
 *   [1]  HEADER1   0x55
 *   [2]  LENGTH    0x0A  (10 payload bytes: indices 4..13)
 *   [3]  TYPE      0x01  (PKT_TYPE_MANUAL)
 *   [4:5]  SURGE   int16
 *   [6:7]  HEAVE   int16
 *   [8:9]  ROLL    int16
 *   [10:11]YAW     int16
 *   [12]   BUTTONS bit0=ARM(armed latch) bit1=ESTOP
 *   [13]   SEQ     rolling 0..255 (drop/dup detection)
 *   [14:15]CRC16   CCITT over bytes [2..13]  (LENGTH..SEQ), little-endian
 *
 * Integrity is provided by the fixed length + CRC16; the header bytes act as
 * the frame delimiter the receiver hunts for after any error. No trailing
 * footer bytes are needed.
 ******************************************************************************
 */
#ifndef PACKET_H
#define PACKET_H

#include <stdint.h>
#include "joystick.h"

#define PKT_HEADER0     0xAAU
#define PKT_HEADER1     0x55U
#define PKT_TYPE_MANUAL 0x01U
#define PKT_PAYLOAD_LEN 0x0AU        /* bytes 4..13 */
#define PKT_SIZE        16U          /* total frame length */

#define PKT_BTN_ARM     (1U << 0)
#define PKT_BTN_ESTOP   (1U << 1)

/**
 * @brief Serialize a command into a 16-byte frame ready for uart1_write().
 * @param cmd  conditioned control command.
 * @param out  buffer of at least PKT_SIZE bytes.
 * @note  Uses an internal rolling sequence counter.
 */
void packet_build(const control_command_t *cmd, uint8_t out[PKT_SIZE]);

#endif /* PACKET_H */
