#ifndef LIFT_PERSISTENCE_H
#define LIFT_PERSISTENCE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define LIFT_PERSISTENCE_RECORD_WORDS 4u

void lift_persistence_encode(uint16_t pulse_us, uint16_t sequence,
                             uint16_t words[LIFT_PERSISTENCE_RECORD_WORDS]);
bool lift_persistence_decode(const uint16_t words[LIFT_PERSISTENCE_RECORD_WORDS],
                             uint16_t *pulse_us, uint16_t *sequence);
bool lift_persistence_find_latest(const uint16_t *records, size_t record_count,
                                  uint16_t *pulse_us, uint16_t *sequence);

#endif
