/**
 ******************************************************************************
 * @file    packet.c
 * @brief   Control-packet serializer for the GS -> AUV link.
 *
 * The frame is built into a caller-supplied buffer (no dynamic memory). Only
 * the four active DOFs (surge/heave/roll/yaw) travel on the wire in manual
 * mode; sway/pitch are reconstructed as 0 by the AUV. Multi-byte fields are
 * little-endian to match the ARM Cortex-M memory order on both boards.
 ******************************************************************************
 */
#include "packet.h"
#include "crc16.h"

static uint8_t s_seq = 0;                    /* rolling sequence counter */

static void put_i16(uint8_t *p, int16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);              /* low byte  */
    p[1] = (uint8_t)((v >> 8) & 0xFF);       /* high byte */
}

void packet_build(const control_command_t *cmd, uint8_t out[PKT_SIZE])
{
    out[0] = PKT_HEADER0;
    out[1] = PKT_HEADER1;
    out[2] = PKT_PAYLOAD_LEN;
    out[3] = PKT_TYPE_MANUAL;

    put_i16(&out[4],  cmd->surge);
    put_i16(&out[6],  cmd->heave);
    put_i16(&out[8],  cmd->roll);
    put_i16(&out[10], cmd->yaw);

    uint8_t buttons = 0;
    if (cmd->armed) buttons |= PKT_BTN_ARM;
    if (cmd->estop) buttons |= PKT_BTN_ESTOP;
    out[12] = buttons;

    out[13] = s_seq++;                       /* wraps naturally at 256 */

    /* CRC covers LENGTH..SEQ (bytes 2..13 = 12 bytes). */
    uint16_t crc = crc16_ccitt(&out[2], 12);
    out[14] = (uint8_t)(crc & 0xFF);
    out[15] = (uint8_t)((crc >> 8) & 0xFF);
}
