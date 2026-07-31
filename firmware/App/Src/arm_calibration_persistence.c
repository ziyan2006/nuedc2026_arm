#include "arm_calibration_persistence.h"

#define ARM_CALIBRATION_PERSISTENCE_MAGIC_VERSION 0xA101u

static uint16_t record_checksum(uint16_t sequence, uint16_t shoulder_offset_tenths,
                                uint16_t elbow_offset_tenths)
{
    return (uint16_t)(ARM_CALIBRATION_PERSISTENCE_MAGIC_VERSION ^ sequence ^
                      shoulder_offset_tenths ^ elbow_offset_tenths ^ 0x5AA5u);
}

void arm_calibration_persistence_encode(
    int16_t shoulder_offset_tenths, int16_t elbow_offset_tenths, uint16_t sequence,
    uint16_t words[ARM_CALIBRATION_PERSISTENCE_RECORD_WORDS])
{
    const uint16_t shoulder_raw = (uint16_t)shoulder_offset_tenths;
    const uint16_t elbow_raw = (uint16_t)elbow_offset_tenths;

    words[0] = ARM_CALIBRATION_PERSISTENCE_MAGIC_VERSION;
    words[1] = sequence;
    words[2] = shoulder_raw;
    words[3] = elbow_raw;
    words[4] = record_checksum(sequence, shoulder_raw, elbow_raw);
}

bool arm_calibration_persistence_decode(
    const uint16_t words[ARM_CALIBRATION_PERSISTENCE_RECORD_WORDS],
    int16_t *shoulder_offset_tenths, int16_t *elbow_offset_tenths, uint16_t *sequence)
{
    if (words == NULL || shoulder_offset_tenths == NULL || elbow_offset_tenths == NULL ||
        sequence == NULL || words[0] != ARM_CALIBRATION_PERSISTENCE_MAGIC_VERSION ||
        words[4] != record_checksum(words[1], words[2], words[3])) {
        return false;
    }

    *sequence = words[1];
    *shoulder_offset_tenths = (int16_t)words[2];
    *elbow_offset_tenths = (int16_t)words[3];
    return true;
}

bool arm_calibration_persistence_find_latest(
    const uint16_t *records, size_t record_count, int16_t *shoulder_offset_tenths,
    int16_t *elbow_offset_tenths, uint16_t *sequence)
{
    size_t index;

    if (records == NULL || shoulder_offset_tenths == NULL || elbow_offset_tenths == NULL ||
        sequence == NULL) {
        return false;
    }

    for (index = record_count; index > 0u; --index) {
        const uint16_t *record =
            &records[(index - 1u) * ARM_CALIBRATION_PERSISTENCE_RECORD_WORDS];

        if (arm_calibration_persistence_decode(record, shoulder_offset_tenths,
                                               elbow_offset_tenths, sequence)) {
            return true;
        }
    }
    return false;
}
