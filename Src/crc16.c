/**
 ******************************************************************************
 * @file    crc16.c
 * @brief   CRC-16/CCITT-FALSE implementation (bitwise).
 *
 * No hardware CRC unit is used: the F446 CRC peripheral is fixed to a 32-bit
 * polynomial, so a small software routine gives us the exact 16-bit CCITT
 * variant that both boards agree on. ~10 cycles/byte, negligible at 50 Hz.
 ******************************************************************************
 */
#include "crc16.h"

uint16_t crc16_ccitt(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;                  /* init value */

    for (uint16_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;       /* bring byte into the MSB */
        for (uint8_t bit = 0; bit < 8; bit++) {
            if (crc & 0x8000U) {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}
