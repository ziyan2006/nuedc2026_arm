#include "lift_persistence.h"

#define LIFT_PERSISTENCE_MAGIC_VERSION 0x4C01u
#define LIFT_PERSISTENCE_MIN_PULSE_US 500u
#define LIFT_PERSISTENCE_MAX_PULSE_US 2500u

static uint16_t record_checksum(uint16_t sequence, uint16_t pulse_us)
{
    return (uint16_t)(LIFT_PERSISTENCE_MAGIC_VERSION ^ sequence ^ pulse_us);
}

void lift_persistence_encode(uint16_t pulse_us, uint16_t sequence,
                             uint16_t words[LIFT_PERSISTENCE_RECORD_WORDS])
{
    if (words == NULL) {
        return;
    }

    words[0] = LIFT_PERSISTENCE_MAGIC_VERSION;
    words[1] = sequence;
    words[2] = pulse_us;
    words[3] = record_checksum(sequence, pulse_us);
}

bool lift_persistence_decode(const uint16_t words[LIFT_PERSISTENCE_RECORD_WORDS],
                             uint16_t *pulse_us, uint16_t *sequence)
{
    if (words == NULL || pulse_us == NULL || sequence == NULL ||
        words[0] != LIFT_PERSISTENCE_MAGIC_VERSION ||
        words[2] < LIFT_PERSISTENCE_MIN_PULSE_US ||
        words[2] > LIFT_PERSISTENCE_MAX_PULSE_US ||
        words[3] != record_checksum(words[1], words[2])) {
        return false;
    }

    *pulse_us = words[2];
    *sequence = words[1];
    return true;
}

bool lift_persistence_find_latest(const uint16_t *records, size_t record_count,
                                  uint16_t *pulse_us, uint16_t *sequence)
{
    size_t index;

    if (records == NULL || pulse_us == NULL || sequence == NULL) {
        return false;
    }

    for (index = record_count; index > 0u; --index) {
        const uint16_t *record =
            &records[(index - 1u) * LIFT_PERSISTENCE_RECORD_WORDS];

        if (lift_persistence_decode(record, pulse_us, sequence)) {
            return true;
        }
    }
    return false;
}
