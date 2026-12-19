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

#ifndef DM32_CRC_H
#define DM32_CRC_H

#include <stdbool.h>
#include <stdint.h>

// A CRC's parameters
typedef struct {
    uint16_t polynomial; // the usual form (0x1021), also when reflected
    uint16_t start;
    uint16_t xor_out;    // applied at the end
    bool reflected;      // bit 0 of each byte first (shifted right)
} crc16_kind_t;

typedef struct {
    uint32_t polynomial;
    uint32_t start;
    uint32_t xor_out;
    bool reflected;
} crc32_kind_t;

extern const crc16_kind_t CRC16_DMR;     // DMR B.3.8, also YSF
extern const crc16_kind_t CRC16_M17;
extern const crc16_kind_t CRC16_MDC1200;
extern const crc16_kind_t CRC16_AX25;    // APRS
extern const crc32_kind_t CRC32_IEEE;    // as zip and PNG: the language files, the timezone database, sector CRCs
extern const crc32_kind_t CRC32_DMR;     // DMR B.3.9 (dmr_crc32() takes the octets in its order)

// In pieces: from kind->start, each piece through crc*_add(), ^ kind->xor_out at the end
uint16_t crc16_add(const crc16_kind_t *kind, uint16_t crc, const uint8_t *data, uint32_t length);
uint16_t crc16(const crc16_kind_t *kind, const uint8_t *data, uint32_t length);
uint32_t dv_crc32_add(const crc32_kind_t *kind, uint32_t crc, const uint8_t *data, uint32_t length);
uint32_t dv_crc32(const crc32_kind_t *kind, const uint8_t *data, uint32_t length);

#endif
