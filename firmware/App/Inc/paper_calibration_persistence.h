#ifndef PAPER_CALIBRATION_PERSISTENCE_H
#define PAPER_CALIBRATION_PERSISTENCE_H

#include <stdbool.h>
#include <stdint.h>

#include "paper_calibration.h"

#define PAPER_CALIBRATION_PERSISTENCE_RECORD_WORDS 42u

typedef struct {
    uint16_t sequence;
    uint16_t geometry_signature;
    int16_t shoulder_offset_tenths;
    int16_t elbow_offset_tenths;
    paper_calibration_t calibration;
} paper_calibration_record_t;

void paper_calibration_persistence_encode(
    const paper_calibration_record_t *record,
    uint16_t words[PAPER_CALIBRATION_PERSISTENCE_RECORD_WORDS]);
bool paper_calibration_persistence_decode(
    const uint16_t words[PAPER_CALIBRATION_PERSISTENCE_RECORD_WORDS],
    paper_calibration_record_t *record);

#endif

