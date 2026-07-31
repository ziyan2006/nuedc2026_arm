#include <string.h>

#include "paper_calibration_persistence.h"
#include "test_common.h"

int main(void)
{
    paper_calibration_record_t record = {0};
    paper_calibration_record_t decoded;
    uint16_t words[PAPER_CALIBRATION_PERSISTENCE_RECORD_WORDS];

    record.sequence = 12u;
    record.geometry_signature = 0x4567u;
    record.shoulder_offset_tenths = 123;
    record.elbow_offset_tenths = -456;
    record.calibration.captured_mask = PAPER_CORNER_MASK_ALL;
    record.calibration.fitted = true;
    record.calibration.a = 0.8f;
    record.calibration.b = 0.6f;
    record.calibration.tx_mm = 12.3f;
    record.calibration.ty_mm = 45.6f;
    record.calibration.scale = 1.0f;
    record.calibration.rotation_deg = 36.8699f;
    record.calibration.rms_error_mm = 1.2f;
    record.calibration.max_error_mm = 2.3f;
    record.calibration.arm_corners[PAPER_CORNER_LB].x_mm = 10.0f;
    record.calibration.arm_corners[PAPER_CORNER_LB].y_mm = 20.0f;
    record.calibration.arm_corners[PAPER_CORNER_RB].x_mm = 247.6f;
    record.calibration.arm_corners[PAPER_CORNER_RB].y_mm = 198.2f;
    record.calibration.arm_corners[PAPER_CORNER_RT].x_mm = 121.6f;
    record.calibration.arm_corners[PAPER_CORNER_RT].y_mm = 366.2f;
    record.calibration.arm_corners[PAPER_CORNER_LT].x_mm = -116.0f;
    record.calibration.arm_corners[PAPER_CORNER_LT].y_mm = 188.0f;

    paper_calibration_persistence_encode(&record, words);
    ASSERT_TRUE(paper_calibration_persistence_decode(words, &decoded));
    ASSERT_EQ_INT(12, decoded.sequence);
    ASSERT_EQ_INT(0x4567, decoded.geometry_signature);
    ASSERT_EQ_INT(-456, decoded.elbow_offset_tenths);
    ASSERT_NEAR(0.8f, decoded.calibration.a, 0.0001f);
    ASSERT_NEAR(12.3f, decoded.calibration.tx_mm, 0.11f);
    ASSERT_NEAR(2.3f, decoded.calibration.max_error_mm, 0.11f);
    words[PAPER_CALIBRATION_PERSISTENCE_RECORD_WORDS - 1u] ^= 1u;
    ASSERT_TRUE(!paper_calibration_persistence_decode(words, &decoded));
    return 0;
}
