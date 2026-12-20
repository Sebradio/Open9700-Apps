/*
 * P25 Phase 1 Trunking Signaling Block (TSBK) decoder.
 */
#ifndef P25_TSBK_H
#define P25_TSBK_H

#include <stdint.h>

#define P25_TSBK_BYTES 12
#define P25_TSBK_DIBITS 98
#define P25_TSDU_TSBK_COUNT 3

typedef struct {
    uint8_t bytes[P25_TSBK_BYTES];
    uint8_t lb;
    uint8_t p;
    uint8_t opcode;
    uint8_t mfid;
    uint8_t payload[8];
    int ok;
} p25_tsbk;

/* Decode one interleaved 98-dibit channel block, checking its CRC.
   Returns the Viterbi path metric, or -1 when the CRC is invalid. */
int p25_tsbk_decode(const uint8_t dibits[P25_TSBK_DIBITS], p25_tsbk *out);

#endif
