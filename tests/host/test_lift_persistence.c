#include <stdint.h>

#include "lift_persistence.h"
#include "test_common.h"

int main(void)
{
    uint16_t records[LIFT_PERSISTENCE_RECORD_WORDS * 4u] = {0};
    uint16_t pulse_us;
    uint16_t sequence;

    lift_persistence_encode(2100u, 7u, records);
    ASSERT_TRUE(lift_persistence_decode(records, &pulse_us, &sequence));
    ASSERT_EQ_INT(2100, pulse_us);
    ASSERT_EQ_INT(7, sequence);

    records[3] ^= 1u;
    ASSERT_TRUE(!lift_persistence_decode(records, &pulse_us, &sequence));

    lift_persistence_encode(1800u, 1u,
                            &records[LIFT_PERSISTENCE_RECORD_WORDS * 0u]);
    lift_persistence_encode(1950u, 2u,
                            &records[LIFT_PERSISTENCE_RECORD_WORDS * 1u]);
    lift_persistence_encode(2200u, 3u,
                            &records[LIFT_PERSISTENCE_RECORD_WORDS * 2u]);
    records[LIFT_PERSISTENCE_RECORD_WORDS * 2u + 3u] ^= 1u;
    ASSERT_TRUE(lift_persistence_find_latest(records, 4u, &pulse_us, &sequence));
    ASSERT_EQ_INT(1950, pulse_us);
    ASSERT_EQ_INT(2, sequence);

    return 0;
}
