/*
 * P25 Phase 1 TSBK channel decoding (TIA-102.BAAA-A, Annex A).
 */
#include <string.h>

#include "p25_tsbk.h"

#define TRELLIS_STATES 4
#define TRELLIS_STAGES 49
#define METRIC_INF 0x3FFF
#define DIBIT_ERASED 4

static const uint8_t TRELLIS_NEXT[TRELLIS_STATES][TRELLIS_STATES] = {
    {0, 15, 12, 3}, {4, 11, 8, 7}, {13, 2, 1, 14}, {9, 6, 5, 10},
};

static const uint8_t TRELLIS_PAIRS[16][2] = {
    {0, 2}, {2, 2}, {1, 3}, {3, 3}, {3, 2}, {1, 2}, {2, 3}, {0, 3},
    {3, 1}, {1, 1}, {2, 0}, {0, 0}, {0, 1}, {2, 1}, {1, 0}, {3, 0},
};

/* Encoder permutation: transmitted[i] = coded[TSBK_INTERLEAVE[i]]. */
static const uint8_t TSBK_INTERLEAVE[P25_TSBK_DIBITS] = {
    0, 1, 8, 9, 16, 17, 24, 25, 32, 33, 40, 41, 48, 49, 56, 57, 64, 65, 72, 73, 80, 81, 88, 89, 96, 97,
    2, 3, 10, 11, 18, 19, 26, 27, 34, 35, 42, 43, 50, 51, 58, 59, 66, 67, 74, 75, 82, 83, 90, 91,
    4, 5, 12, 13, 20, 21, 28, 29, 36, 37, 44, 45, 52, 53, 60, 61, 68, 69, 76, 77, 84, 85, 92, 93,
    6, 7, 14, 15, 22, 23, 30, 31, 38, 39, 46, 47, 54, 55, 62, 63, 70, 71, 78, 79, 86, 87, 94, 95,
};

static int bit_distance(uint8_t expected, uint8_t received)
{
    if (received & DIBIT_ERASED) {
        return 0;
    }
    uint8_t diff = (uint8_t)((expected ^ received) & 3);
    return (diff & 1) + ((diff >> 1) & 1);
}

static uint16_t crc16_augmented(const uint8_t *bytes, int length)
{
    uint16_t crc = 0;
    for (int i = 0; i < length; i++) {
        crc ^= (uint16_t)bytes[i] << 8;
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    return crc ^ 0xFFFF;
}

int p25_tsbk_decode(const uint8_t dibits[P25_TSBK_DIBITS], p25_tsbk *out)
{
    uint8_t coded[P25_TSBK_DIBITS];
    uint8_t predecessor[TRELLIS_STAGES][TRELLIS_STATES];
    uint8_t decoded[48];
    uint16_t metric[TRELLIS_STATES] = {0, METRIC_INF, METRIC_INF, METRIC_INF};

    for (int i = 0; i < P25_TSBK_DIBITS; i++) {
        coded[TSBK_INTERLEAVE[i]] = dibits[i];
    }

    for (int stage = 0; stage < TRELLIS_STAGES; stage++) {
        uint16_t next_metric[TRELLIS_STATES] = {METRIC_INF, METRIC_INF, METRIC_INF, METRIC_INF};
        for (int state = 0; state < TRELLIS_STATES; state++) {
            if (metric[state] == METRIC_INF) {
                continue;
            }
            int limit = stage == 48 ? 1 : TRELLIS_STATES;
            for (int input = 0; input < limit; input++) {
                uint8_t pair = TRELLIS_NEXT[state][input];
                uint16_t candidate =
                    (uint16_t)(metric[state] + bit_distance(TRELLIS_PAIRS[pair][0], coded[stage * 2]) +
                               bit_distance(TRELLIS_PAIRS[pair][1], coded[stage * 2 + 1]));
                if (candidate < next_metric[input]) {
                    next_metric[input] = candidate;
                    predecessor[stage][input] = (uint8_t)state;
                }
            }
        }
        memcpy(metric, next_metric, sizeof(metric));
    }

    int path_metric = metric[0];
    if (path_metric == METRIC_INF) {
        return -1;
    }
    int state = 0;
    for (int stage = TRELLIS_STAGES - 1; stage >= 0; stage--) {
        if (stage < 48) {
            decoded[stage] = (uint8_t)state;
        }
        state = predecessor[stage][state];
    }

    for (int i = 0; i < P25_TSBK_BYTES; i++) {
        out->bytes[i] = (uint8_t)((decoded[i * 4] << 6) | (decoded[i * 4 + 1] << 4) |
                                  (decoded[i * 4 + 2] << 2) | decoded[i * 4 + 3]);
    }
    out->lb = (uint8_t)(out->bytes[0] >> 7);
    out->p = (uint8_t)((out->bytes[0] >> 6) & 1);
    out->opcode = (uint8_t)(out->bytes[0] & 0x3F);
    out->mfid = out->bytes[1];
    memcpy(out->payload, out->bytes + 2, sizeof(out->payload));
    /* The augmented CRC covers the ten-byte body; its complemented result is carried in the final two bytes. */
    uint16_t crc = crc16_augmented(out->bytes, 10);
    uint16_t received_crc = (uint16_t)(((uint16_t)out->bytes[10] << 8) | out->bytes[11]);
    out->ok = crc == received_crc;
    return out->ok ? path_metric : -1;
}
