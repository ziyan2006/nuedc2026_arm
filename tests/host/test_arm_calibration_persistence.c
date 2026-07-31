#include <stdint.h>

#include "arm_calibration_persistence.h"
#include "test_common.h"

int main(void)
{
    uint16_t records[ARM_CALIBRATION_PERSISTENCE_RECORD_WORDS * 4u] = {0};
    int16_t shoulder_offset_tenths;
    int16_t elbow_offset_tenths;
    uint16_t sequence;

    arm_calibration_persistence_encode(1234, -567, 7u, records);
    ASSERT_TRUE(arm_calibration_persistence_decode(records, &shoulder_offset_tenths,
                                                   &elbow_offset_tenths, &sequence));
    ASSERT_EQ_INT(1234, shoulder_offset_tenths);
    ASSERT_EQ_INT(-567, elbow_offset_tenths);
    ASSERT_EQ_INT(7, sequence);

    records[4] ^= 1u;
    ASSERT_TRUE(!arm_calibration_persistence_decode(records, &shoulder_offset_tenths,
                                                    &elbow_offset_tenths, &sequence));

    arm_calibration_persistence_encode(100, -200, 1u,
        &records[ARM_CALIBRATION_PERSISTENCE_RECORD_WORDS * 0u]);
    arm_calibration_persistence_encode(300, -400, 2u,
        &records[ARM_CALIBRATION_PERSISTENCE_RECORD_WORDS * 1u]);
    arm_calibration_persistence_encode(500, -600, 3u,
        &records[ARM_CALIBRATION_PERSISTENCE_RECORD_WORDS * 2u]);
    records[ARM_CALIBRATION_PERSISTENCE_RECORD_WORDS * 2u + 4u] ^= 1u;

    ASSERT_TRUE(arm_calibration_persistence_find_latest(records, 4u,
                                                        &shoulder_offset_tenths,
                                                        &elbow_offset_tenths,
                                                        &sequence));
    ASSERT_EQ_INT(300, shoulder_offset_tenths);
    ASSERT_EQ_INT(-400, elbow_offset_tenths);
    ASSERT_EQ_INT(2, sequence);
    return 0;
}
