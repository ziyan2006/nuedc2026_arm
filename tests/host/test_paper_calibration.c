#include <math.h>

#include "paper_calibration.h"
#include "test_common.h"

static paper_point_t transform(float x, float y)
{
    const float radians = 30.0f * 3.14159265358979323846f / 180.0f;
    paper_point_t point;

    point.x_mm = cosf(radians) * x - sinf(radians) * y + 10.0f;
    point.y_mm = sinf(radians) * x + cosf(radians) * y + 20.0f;
    return point;
}

int main(void)
{
    paper_calibration_t calibration;
    paper_point_t mapped;

    paper_calibration_reset(&calibration);
    ASSERT_TRUE(paper_calibration_capture(&calibration, PAPER_CORNER_LB,
                                          transform(0.0f, 0.0f)));
    ASSERT_TRUE(paper_calibration_capture(&calibration, PAPER_CORNER_RB,
                                          transform(297.0f, 0.0f)));
    ASSERT_TRUE(paper_calibration_capture(&calibration, PAPER_CORNER_RT,
                                          transform(297.0f, 210.0f)));
    ASSERT_TRUE(paper_calibration_capture(&calibration, PAPER_CORNER_LT,
                                          transform(0.0f, 210.0f)));
    ASSERT_EQ_INT(PAPER_FIT_OK, paper_calibration_fit(&calibration));
    ASSERT_NEAR(cosf(30.0f * 3.14159265358979323846f / 180.0f),
                calibration.a, 0.0001f);
    ASSERT_NEAR(sinf(30.0f * 3.14159265358979323846f / 180.0f),
                calibration.b, 0.0001f);
    ASSERT_NEAR(1.0f, calibration.scale, 0.0001f);
    ASSERT_NEAR(30.0f, calibration.rotation_deg, 0.001f);
    ASSERT_NEAR(0.0f, calibration.rms_error_mm, 0.001f);
    ASSERT_TRUE(paper_calibration_transform(&calibration, 148.5f, 105.0f,
                                            &mapped));
    ASSERT_NEAR(transform(148.5f, 105.0f).x_mm, mapped.x_mm, 0.001f);
    ASSERT_NEAR(transform(148.5f, 105.0f).y_mm, mapped.y_mm, 0.001f);
    ASSERT_TRUE(paper_calibration_contains(0.0f, 0.0f));
    ASSERT_TRUE(paper_calibration_contains(297.0f, 210.0f));
    ASSERT_TRUE(!paper_calibration_contains(-0.1f, 10.0f));

    paper_calibration_reset(&calibration);
    ASSERT_TRUE(paper_calibration_capture(&calibration, PAPER_CORNER_LB,
                                          transform(0.0f, 0.0f)));
    ASSERT_TRUE(paper_calibration_capture(&calibration, PAPER_CORNER_RB,
                                          transform(0.0f, 210.0f)));
    ASSERT_TRUE(paper_calibration_capture(&calibration, PAPER_CORNER_RT,
                                          transform(297.0f, 210.0f)));
    ASSERT_TRUE(paper_calibration_capture(&calibration, PAPER_CORNER_LT,
                                          transform(297.0f, 0.0f)));
    ASSERT_EQ_INT(PAPER_FIT_CORNER_ORDER, paper_calibration_fit(&calibration));
    return 0;
}
