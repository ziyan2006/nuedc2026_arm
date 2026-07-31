#include "paper_calibration_persistence.h"

#include <stddef.h>
#include <string.h>

#define PAPER_CALIBRATION_MAGIC 0xA401u
#define PAPER_CALIBRATION_VERSION 0x0001u

static uint16_t crc16_words(const uint16_t *words, size_t count)
{
    uint16_t crc = 0xFFFFu;
    size_t index;

    for (index = 0u; index < count; ++index) {
        unsigned int bit;
        uint8_t low = (uint8_t)(words[index] & 0xFFu);
        uint8_t high = (uint8_t)(words[index] >> 8u);
        uint8_t bytes[2] = {low, high};
        unsigned int byte_index;

        for (byte_index = 0u; byte_index < 2u; ++byte_index) {
            crc ^= (uint16_t)bytes[byte_index] << 8u;
            for (bit = 0u; bit < 8u; ++bit) {
                crc = (crc & 0x8000u) != 0u
                          ? (uint16_t)((crc << 1u) ^ 0x1021u)
                          : (uint16_t)(crc << 1u);
            }
        }
    }
    return crc;
}

static void put_float(uint16_t *words, size_t *position, float value)
{
    uint32_t bits;

    memcpy(&bits, &value, sizeof(bits));
    words[(*position)++] = (uint16_t)(bits & 0xFFFFu);
    words[(*position)++] = (uint16_t)(bits >> 16u);
}

static float get_float(const uint16_t *words, size_t *position)
{
    uint32_t bits = (uint32_t)words[(*position)++];
    float value;

    bits |= (uint32_t)words[(*position)++] << 16u;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

void paper_calibration_persistence_encode(
    const paper_calibration_record_t *record,
    uint16_t words[PAPER_CALIBRATION_PERSISTENCE_RECORD_WORDS])
{
    size_t position = 0u;
    unsigned int corner;

    if (record == NULL || words == NULL) {
        return;
    }
    memset(words, 0xFF, sizeof(uint16_t) *
                         PAPER_CALIBRATION_PERSISTENCE_RECORD_WORDS);

    words[position++] = PAPER_CALIBRATION_MAGIC;
    words[position++] = PAPER_CALIBRATION_VERSION;
    words[position++] = record->sequence;
    words[position++] = record->geometry_signature;
    words[position++] = (uint16_t)record->shoulder_offset_tenths;
    words[position++] = (uint16_t)record->elbow_offset_tenths;
    words[position++] = record->calibration.captured_mask;
    words[position++] = record->calibration.fitted ? 1u : 0u;
    put_float(words, &position, record->calibration.a);
    put_float(words, &position, record->calibration.b);
    put_float(words, &position, record->calibration.tx_mm);
    put_float(words, &position, record->calibration.ty_mm);
    put_float(words, &position, record->calibration.scale);
    put_float(words, &position, record->calibration.rotation_deg);
    put_float(words, &position, record->calibration.rms_error_mm);
    put_float(words, &position, record->calibration.max_error_mm);
    for (corner = 0u; corner < PAPER_CORNER_COUNT; ++corner) {
        put_float(words, &position, record->calibration.arm_corners[corner].x_mm);
        put_float(words, &position, record->calibration.arm_corners[corner].y_mm);
    }
    words[PAPER_CALIBRATION_PERSISTENCE_RECORD_WORDS - 1u] =
        crc16_words(words, PAPER_CALIBRATION_PERSISTENCE_RECORD_WORDS - 1u);
}

bool paper_calibration_persistence_decode(
    const uint16_t words[PAPER_CALIBRATION_PERSISTENCE_RECORD_WORDS],
    paper_calibration_record_t *record)
{
    size_t position = 0u;
    unsigned int corner;

    if (words == NULL || record == NULL ||
        words[PAPER_CALIBRATION_PERSISTENCE_RECORD_WORDS - 1u] !=
            crc16_words(words, PAPER_CALIBRATION_PERSISTENCE_RECORD_WORDS - 1u) ||
        words[0] != PAPER_CALIBRATION_MAGIC ||
        words[1] != PAPER_CALIBRATION_VERSION) {
        return false;
    }

    memset(record, 0, sizeof(*record));
    position = 2u;
    record->sequence = words[position++];
    record->geometry_signature = words[position++];
    record->shoulder_offset_tenths = (int16_t)words[position++];
    record->elbow_offset_tenths = (int16_t)words[position++];
    record->calibration.captured_mask = (uint8_t)words[position++];
    record->calibration.fitted = words[position++] != 0u;
    record->calibration.a = get_float(words, &position);
    record->calibration.b = get_float(words, &position);
    record->calibration.tx_mm = get_float(words, &position);
    record->calibration.ty_mm = get_float(words, &position);
    record->calibration.scale = get_float(words, &position);
    record->calibration.rotation_deg = get_float(words, &position);
    record->calibration.rms_error_mm = get_float(words, &position);
    record->calibration.max_error_mm = get_float(words, &position);
    for (corner = 0u; corner < PAPER_CORNER_COUNT; ++corner) {
        record->calibration.arm_corners[corner].x_mm = get_float(words, &position);
        record->calibration.arm_corners[corner].y_mm = get_float(words, &position);
    }
    return true;
}


