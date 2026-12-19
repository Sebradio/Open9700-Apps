/*
 * Copyright (C) 2026 Junqiang Shi, VA3BPF / BG8AM
 *
 * Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
 * following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
 *    disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
 *    following disclaimer in the documentation and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote
 *    products derived from this software without specific prior written permission.
 *
 * 4. Use of this source code or binary releases for commercial purposes is strictly forbidden without the written
 *    permission of the copyright holder. This includes, without limitation, incorporation in a commercial product or
 *    incorporation into a product or project which allows commercial use.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDER AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
 * INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "crc.h"

const crc16_kind_t CRC16_DMR = {0x1021, 0x0000, 0xFFFF, false};
const crc16_kind_t CRC16_M17 = {0x5935, 0xFFFF, 0x0000, false};
const crc16_kind_t CRC16_MDC1200 = {0x1021, 0x0000, 0xFFFF, true};
const crc16_kind_t CRC16_AX25 = {0x1021, 0xFFFF, 0xFFFF, true};
const crc32_kind_t CRC32_IEEE = {0x04C11DB7, 0xFFFFFFFF, 0xFFFFFFFF, true};
const crc32_kind_t CRC32_DMR = {0x04C11DB7, 0x00000000, 0x00000000, false};

static uint32_t reverse_bits(uint32_t value, int bits)
{
    uint32_t reversed = 0;

    for (int i = 0; i < bits; i++) {
        reversed = (reversed << 1) | ((value >> i) & 1);
    }
    return reversed;
}

uint16_t crc16_add(const crc16_kind_t *kind, uint16_t crc, const uint8_t *data, uint32_t length)
{
    if (kind->reflected) {
        uint16_t polynomial = (uint16_t)reverse_bits(kind->polynomial, 16);

        for (uint32_t i = 0; i < length; i++) {
            crc ^= data[i] & 0xFF; // [IC-705] masked: a uint8_t is a whole word on the SHARC
            for (int bit = 0; bit < 8; bit++) {
                crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ polynomial) : (uint16_t)(crc >> 1);
            }
        }
    } else {
        for (uint32_t i = 0; i < length; i++) {
            crc ^= (uint16_t)((data[i] & 0xFF) << 8);
            for (int bit = 0; bit < 8; bit++) {
                // [IC-705] masked to 16 bits: on the SHARC a uint16_t is a whole word, and the cast kept bit 16
                crc = (crc & 0x8000) ? (uint16_t)(((crc << 1) ^ kind->polynomial) & 0xFFFF)
                                     : (uint16_t)((crc << 1) & 0xFFFF);
            }
        }
    }
    return crc;
}

uint16_t crc16(const crc16_kind_t *kind, const uint8_t *data, uint32_t length)
{
    return (uint16_t)((crc16_add(kind, kind->start, data, length) ^ kind->xor_out) & 0xFFFF);
}

uint32_t dv_crc32_add(const crc32_kind_t *kind, uint32_t crc, const uint8_t *data, uint32_t length)
{
    if (kind->reflected) {
        uint32_t polynomial = reverse_bits(kind->polynomial, 32);

        for (uint32_t i = 0; i < length; i++) {
            crc ^= data[i];
            for (int bit = 0; bit < 8; bit++) {
                crc = (crc >> 1) ^ (polynomial & (0 - (crc & 1)));
            }
        }
    } else {
        for (uint32_t i = 0; i < length; i++) {
            crc ^= (uint32_t)data[i] << 24;
            for (int bit = 0; bit < 8; bit++) {
                crc = (crc << 1) ^ (kind->polynomial & (0 - (crc >> 31)));
            }
        }
    }
    return crc;
}

uint32_t dv_crc32(const crc32_kind_t *kind, const uint8_t *data, uint32_t length)
{
    return dv_crc32_add(kind, kind->start, data, length) ^ kind->xor_out;
}
