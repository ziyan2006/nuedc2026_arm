#include "paper_calibration.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define PAPER_SCALE_MIN 0.90f
#define PAPER_SCALE_MAX 1.10f
#define PAPER_RMS_ERROR_MAX_MM 3.0f
#define PAPER_POINT_ERROR_MAX_MM 5.0f
#define PAPER_PI 3.14159265358979323846f

static const paper_point_t paper_corners[PAPER_CORNER_COUNT] = {
    {0.0f, 0.0f},
    {PAPER_A4_WIDTH_MM, 0.0f},
    {PAPER_A4_WIDTH_MM, PAPER_A4_HEIGHT_MM},
    {0.0f, PAPER_A4_HEIGHT_MM}
};

static bool finite_point(paper_point_t point)
{
    return isfinite(point.x_mm) && isfinite(point.y_mm);
}

static float cross(paper_point_t origin, paper_point_t first,
                   paper_point_t second)
{
    const float first_x = first.x_mm - origin.x_mm;
    const float first_y = first.y_mm - origin.y_mm;
    const float second_x = second.x_mm - origin.x_mm;
    const float second_y = second.y_mm - origin.y_mm;

    return first_x * second_y - first_y * second_x;
}

void paper_calibration_reset(paper_calibration_t *calibration)
{
    if (calibration != NULL) {
        memset(calibration, 0, sizeof(*calibration));
    }
}

bool paper_calibration_capture(paper_calibration_t *calibration,
                               paper_corner_t corner, paper_point_t arm_point)
{
    if (calibration == NULL || corner >= PAPER_CORNER_COUNT ||
        !finite_point(arm_point)) {
        return false;
    }

    calibration->arm_corners[corner] = arm_point;
    calibration->captured_mask |= PAPER_CORNER_MASK(corner);
    calibration->fitted = false;
    return true;
}

paper_fit_result_t paper_calibration_fit(paper_calibration_t *calibration)
{
    paper_point_t paper_center = {0.0f, 0.0f};
    paper_point_t arm_center = {0.0f, 0.0f};
    float numerator_a = 0.0f;
    float numerator_b = 0.0f;
    float denominator = 0.0f;
    float squared_error_sum = 0.0f;
    float maximum_error = 0.0f;
    unsigned int index;

    if (calibration == NULL ||
        calibration->captured_mask != PAPER_CORNER_MASK_ALL) {
        return PAPER_FIT_INCOMPLETE;
    }
    calibration->fitted = false;

    if (cross(calibration->arm_corners[PAPER_CORNER_LB],
              calibration->arm_corners[PAPER_CORNER_RB],
              calibration->arm_corners[PAPER_CORNER_LT]) <= 0.0f ||
        cross(calibration->arm_corners[PAPER_CORNER_RB],
              calibration->arm_corners[PAPER_CORNER_RT],
              calibration->arm_corners[PAPER_CORNER_LB]) <= 0.0f) {
        return PAPER_FIT_CORNER_ORDER;
    }

    for (index = 0u; index < PAPER_CORNER_COUNT; ++index) {
        paper_center.x_mm += paper_corners[index].x_mm;
        paper_center.y_mm += paper_corners[index].y_mm;
        arm_center.x_mm += calibration->arm_corners[index].x_mm;
        arm_center.y_mm += calibration->arm_corners[index].y_mm;
    }
    paper_center.x_mm /= (float)PAPER_CORNER_COUNT;
    paper_center.y_mm /= (float)PAPER_CORNER_COUNT;
    arm_center.x_mm /= (float)PAPER_CORNER_COUNT;
    arm_center.y_mm /= (float)PAPER_CORNER_COUNT;

    for (index = 0u; index < PAPER_CORNER_COUNT; ++index) {
        const float paper_x = paper_corners[index].x_mm - paper_center.x_mm;
        const float paper_y = paper_corners[index].y_mm - paper_center.y_mm;
        const float arm_x = calibration->arm_corners[index].x_mm - arm_center.x_mm;
        const float arm_y = calibration->arm_corners[index].y_mm - arm_center.y_mm;

        numerator_a += paper_x * arm_x + paper_y * arm_y;
        numerator_b += paper_x * arm_y - paper_y * arm_x;
        denominator += paper_x * paper_x + paper_y * paper_y;
    }
    if (denominator <= 0.0f) {
        return PAPER_FIT_ERROR;
    }

    calibration->a = numerator_a / denominator;
    calibration->b = numerator_b / denominator;
    calibration->tx_mm = arm_center.x_mm - calibration->a * paper_center.x_mm +
                         calibration->b * paper_center.y_mm;
    calibration->ty_mm = arm_center.y_mm - calibration->b * paper_center.x_mm -
                         calibration->a * paper_center.y_mm;
    calibration->scale = sqrtf(calibration->a * calibration->a +
                               calibration->b * calibration->b);
    calibration->rotation_deg = atan2f(calibration->b, calibration->a) *
                                180.0f / PAPER_PI;

    for (index = 0u; index < PAPER_CORNER_COUNT; ++index) {
        const float predicted_x = calibration->a * paper_corners[index].x_mm -
                                  calibration->b * paper_corners[index].y_mm +
                                  calibration->tx_mm;
        const float predicted_y = calibration->b * paper_corners[index].x_mm +
                                  calibration->a * paper_corners[index].y_mm +
                                  calibration->ty_mm;
        const float error_x = predicted_x - calibration->arm_corners[index].x_mm;
        const float error_y = predicted_y - calibration->arm_corners[index].y_mm;
        const float error = sqrtf(error_x * error_x + error_y * error_y);

        squared_error_sum += error * error;
        if (error > maximum_error) {
            maximum_error = error;
        }
    }
    calibration->rms_error_mm = sqrtf(squared_error_sum /
                                      (float)PAPER_CORNER_COUNT);
    calibration->max_error_mm = maximum_error;

    if (calibration->scale < PAPER_SCALE_MIN ||
        calibration->scale > PAPER_SCALE_MAX) {
        return PAPER_FIT_SCALE;
    }
    if (calibration->rms_error_mm > PAPER_RMS_ERROR_MAX_MM ||
        calibration->max_error_mm > PAPER_POINT_ERROR_MAX_MM) {
        return PAPER_FIT_ERROR;
    }

    calibration->fitted = true;
    return PAPER_FIT_OK;
}

bool paper_calibration_transform(const paper_calibration_t *calibration,
                                 float paper_x_mm, float paper_y_mm,
                                 paper_point_t *arm_point)
{
    if (calibration == NULL || arm_point == NULL || !calibration->fitted ||
        !isfinite(paper_x_mm) || !isfinite(paper_y_mm)) {
        return false;
    }

    arm_point->x_mm = calibration->a * paper_x_mm -
                      calibration->b * paper_y_mm + calibration->tx_mm;
    arm_point->y_mm = calibration->b * paper_x_mm +
                      calibration->a * paper_y_mm + calibration->ty_mm;
    return true;
}

bool paper_calibration_contains(float paper_x_mm, float paper_y_mm)
{
    return isfinite(paper_x_mm) && isfinite(paper_y_mm) &&
           paper_x_mm >= 0.0f && paper_x_mm <= PAPER_A4_WIDTH_MM &&
           paper_y_mm >= 0.0f && paper_y_mm <= PAPER_A4_HEIGHT_MM;
}

const char *paper_corner_name(paper_corner_t corner)
{
    static const char *const names[PAPER_CORNER_COUNT] = {"LB", "RB", "RT", "LT"};

    return corner < PAPER_CORNER_COUNT ? names[corner] : "UNKNOWN";
}
