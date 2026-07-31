#ifndef ARM_CALIBRATION_PERSISTENCE_H
#define ARM_CALIBRATION_PERSISTENCE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ARM_CALIBRATION_PERSISTENCE_RECORD_WORDS 5u

void arm_calibration_persistence_encode(
    int16_t shoulder_offset_tenths, int16_t elbow_offset_tenths, uint16_t sequence,
    uint16_t words[ARM_CALIBRATION_PERSISTENCE_RECORD_WORDS]);
bool arm_calibration_persistence_decode(
    const uint16_t words[ARM_CALIBRATION_PERSISTENCE_RECORD_WORDS],
    int16_t *shoulder_offset_tenths, int16_t *elbow_offset_tenths, uint16_t *sequence);
bool arm_calibration_persistence_find_latest(
    const uint16_t *records, size_t record_count, int16_t *shoulder_offset_tenths,
    int16_t *elbow_offset_tenths, uint16_t *sequence);

#endif
