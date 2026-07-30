/**
 ******************************************************************************
 * @file    crc16.h
 * @brief   CRC-16/CCITT-FALSE integrity check for the UART protocol.
 *
 * PURPOSE   : detect corrupted packets on the wire so the AUV never acts on a
 *             mangled command. Same routine runs on both boards.
 * ALGORITHM : CRC-16/CCITT-FALSE  (poly 0x1021, init 0xFFFF, no reflection,
 *             xorout 0x0000). Bit-by-bit, no lookup table -> tiny footprint.
 ******************************************************************************
 */
#ifndef CRC16_H
#define CRC16_H

#include <stdint.h>

/**
 * @brief Compute CRC-16/CCITT-FALSE over a byte buffer.
 * @param data pointer to the bytes to protect.
 * @param len  number of bytes.
 * @return 16-bit CRC.
 */
uint16_t crc16_ccitt(const uint8_t *data, uint16_t len);

#endif /* CRC16_H */
